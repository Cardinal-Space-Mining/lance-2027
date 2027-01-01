"""Dust that the ladder, the tracks and offloading raise, and the LiDAR's beams that end in it."""

import unittest
from unittest import mock

import numpy as np

from lunasim.sensors import dust, lidar_errors
from lunasim.sensors.scene import KSC, KSC_FIRING, Scene, fired, scan
from lunasim.sim import treads
from lunasim.sim.arena import Arena
from lunasim.sim.belts import CONTACT_HALF_LENGTH, HALF_GAUGE
from lunasim.sim.ground import CELL
from lunasim.sim.mechanism import Tools

PLAN = dict(start=[2.0, 1.2, 0.0], features=[])
BED_M = 6.88, 5.0
TEETH = (2.6, 1.2, 0.0)
TICK_S = 0.05


def raised(seconds, seed=1, chain=dust.USUAL_MPS, heavy=False, made=None, **more):
    """Dust after digging for so long, or going on for so long from what was made."""
    made = made or dust.Dust(np.random.default_rng(seed), BED_M, heavy)
    for _ in range(round(seconds / TICK_S)):
        made.stir(TICK_S, chain, TEETH, **more)
    return made


def ahead(made):
    """The LiDAR's level where its beams of 1.0 to 1.3 m come down during a dig."""
    x, y = np.meshgrid(np.linspace(3.0, 3.4, 5), np.linspace(0.7, 1.7, 9))
    return made.level(x.ravel(), y.ravel()).mean()


class CloudTest(unittest.TestCase):
    def test_a_dig_thickens_it_and_it_goes_after(self):
        made = dust.Dust(np.random.default_rng(1), BED_M)
        made.ladder.quiet_s = 0.0  # neither a dusty dig nor a clean one
        self.assertEqual(ahead(made), 0)
        during = [ahead(raised(5, made=made)) for _ in range(8)]
        self.assertTrue((np.diff(during) > 0).all(), during)
        after = [ahead(raised(5, made=made, chain=0.0)) for _ in range(12)]
        self.assertTrue((np.diff(after) < 0).all(), after)
        self.assertLess(after[4], 0.25 * during[-1])
        self.assertLess(after[-1], 0.02)

    def test_spreads_and_drifts_as_told(self):
        settles_s = 20.0
        cloud = dust.Cloud(30.0, 30.0, settles_s)
        cloud.raise_at(15.0, 15.0, 1.0)
        for _ in range(200):
            cloud.advance(TICK_S)
        area = dust.CELL_M**2
        self.assertAlmostEqual(cloud.depth.sum() * area, np.exp(-10 / settles_s), 2)
        share = cloud.depth / cloud.depth.sum()
        for axis, places, drift in zip((0, 1), (cloud.x, cloud.y), dust.DRIFT_MPS, strict=True):
            along = share.sum(axis=axis)
            middle = along @ places
            self.assertAlmostEqual(middle, 15.0 + 10 * drift, 2)
            spread = along @ (places - middle) ** 2
            self.assertAlmostEqual(spread, dust.START_M**2 + 20 * dust.SPREADING, 2)

    def test_a_long_tick_is_stable(self):
        cloud = dust.Cloud(*BED_M, dust.LADDER_SETTLES_S)
        cloud.raise_at(3.0, 2.0, 1.0)
        for _ in range(50):
            cloud.advance(0.5)
        self.assertGreaterEqual(cloud.depth.min(), 0)
        self.assertLess(cloud.depth.max(), 1)

    def test_nothing_rises_without_soil_on_the_move(self):
        made = raised(5, chain=0.0)
        self.assertFalse(made.ladder.depth.any() or made.tracks.depth.any())

    def test_offloading_raises_it_where_the_soil_falls(self):
        cloud = raised(3, chain=0.0, offloaded=(0.2, (1.0, 1.5, 0.4))).ladder
        i, j = np.unravel_index(cloud.depth.argmax(), cloud.depth.shape)
        self.assertLess(np.hypot(cloud.x[j] - 1.0, cloud.y[i] - 1.5), 0.3)

    def test_a_track_raises_it_beyond_its_end_and_it_settles_sooner(self):
        trail = (2.0, 1.5, np.pi, 0.4)  # x, y, thrown towards -x, m/s
        made = raised(2, chain=0.0, trails=[trail])
        self.assertFalse(made.ladder.depth.any())
        i, j = np.unravel_index(made.tracks.depth.argmax(), made.tracks.depth.shape)
        place = made.tracks.x[j], made.tracks.y[i]
        self.assertLess(np.hypot(place[0] - 2.0 + dust.BEHIND_M, place[1] - 1.5), 0.15)
        twice = raised(2, chain=0.0, trails=[(*trail[:3], 0.8)])
        np.testing.assert_allclose(twice.tracks.depth, 2 * made.tracks.depth)
        both = raised(2, trails=[trail])
        thick = both.ladder.depth.sum(), both.tracks.depth.sum()
        raised(10, chain=0.0, made=both)
        left = both.ladder.depth.sum() / thick[0], both.tracks.depth.sum() / thick[1]
        self.assertGreater(left[0], 3 * left[1])

    def test_digs_differ_and_heavy_shows_more(self):
        amounts = [raised(3, seed).ladder.depth.sum() for seed in range(40)]
        self.assertTrue(1.8 < max(amounts) / min(amounts) < 3.5)
        usual, heavy = ahead(raised(0.2, 5)), ahead(raised(0.2, 5, heavy=True))
        self.assertAlmostEqual(heavy / usual, dust.HEAVY, 6)
        self.assertLessEqual(ahead(raised(60, 5, heavy=True)), 1)

    def test_a_pause_in_a_dig_does_not_make_it_another(self):
        made = raised(1)
        dusty = made.ladder.dusty
        raised(1, made=raised(4, chain=0.0, made=made))
        self.assertEqual(made.ladder.dusty, dusty)
        raised(1, made=raised(8, chain=0.0, made=made))
        self.assertNotEqual(made.ladder.dusty, dusty)


class VeilTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.arena = a = Arena.from_plan(7, PLAN)
        origins, directions = fired(KSC_FIRING, (a.R, a.base), a)
        cls.plain = Scene(a, robot=False).trace(origins, directions)[0]
        cls.sweep = lidar_errors.Sweep(origins, directions, a.ground_at)

    def veiled(self, made, spared=False):
        distance, signal = self.plain.copy(), np.full(len(self.plain), 0.66)
        ended = made.veil(distance, signal, self.sweep, np.full(len(distance), spared))
        return ended, distance, signal

    def test_clear_air_and_spared_beams_stay_as_they_are(self):
        for made, spared in ((raised(0), False), (raised(20), True)):
            ended, distance, signal = self.veiled(made, spared)
            self.assertFalse(ended.any())
            np.testing.assert_array_equal(distance, self.plain)
            self.assertTrue((signal == 0.66).all())

    def test_beams_in_dust_read_short_and_bright_in_the_band(self):
        lengths, short = [], []
        for seed in range(20):
            ended, distance, signal = self.veiled(raised(20, seed))
            np.testing.assert_array_equal(distance[~ended], self.plain[~ended])
            self.assertTrue(((signal[ended] >= 0.8) & (signal[ended] <= 1)).all())
            lengths.append(distance[ended])
            short.append((self.plain - distance)[ended])
        lengths, short = np.concatenate(lengths), np.concatenate(short)
        self.assertGreater(((lengths > 0.9) & (lengths < 1.35)).mean(), 0.7)
        self.assertLess((lengths > 1.8).mean(), 0.02)
        self.assertTrue(short.min() > -0.05 and short.max() < 0.4)
        # The farther their ground, the more: 1 to 2 cm at 1 m, 12 at 1.4.
        length = lengths + short
        near, far = (np.median(short[abs(length - at) < 0.05]) for at in (1.0, 1.4))
        self.assertTrue(-0.01 < near < 0.03 and 0.09 < far < 0.16, (near, far))

    def test_patches_keep_their_place_and_change_slowly(self):
        patches = dust.Patches(np.random.default_rng(3))
        x, y = np.random.default_rng(4).uniform(0, 5, (2, 4000))

        def agree(other, seconds):
            return np.corrcoef(patches.rank(x, y, 0.0), patches.rank(*other, seconds))[0, 1]

        same = [agree((x, y), seconds) for seconds in (0.2, 1, 4, 30)]
        self.assertTrue((np.diff(same) < 0).all(), same)
        self.assertGreater(same[0], 0.7)
        self.assertGreater(same[1], agree((x + 0.4, y), 1) + 0.2)
        ranks = patches.rank(x, y, 0.0)
        self.assertTrue(0 <= ranks.min() and ranks.max() <= 1)
        self.assertTrue(0.4 < ranks.mean() < 0.6)


class ArenaTest(unittest.TestCase):
    """The whole robot at work."""

    DIG = Tools(trencher_rps=175)

    def run_plan(self, condition, seconds, seed=7, tools=DIG, belts=(0.0, 0.0), arena=None):
        a = arena or Arena.from_plan(seed, PLAN, lidar_errors=condition)
        noise, sweeps = np.random.default_rng(2), []
        for tick in range(round(seconds / TICK_S)):
            stroke = Tools(-1.0, tools.trencher_rps, tools.belt_rps) if tick < 80 else tools
            before = a.R, a.base
            a.step(*belts, stroke if tools is self.DIG else tools)
            if tick % 20 == 19:
                sweeps.append(scan(Scene(a), before, noise))
        return a, sweeps

    def test_same_seed_same_sweeps(self):
        (one, first), (two, again) = (self.run_plan('ksc', 6) for _ in range(2))
        self.assertTrue(one.lidar_errors.dust.ladder.depth.any())
        for sweep, same in zip(first, again, strict=True):
            for name in sweep:
                np.testing.assert_array_equal(sweep[name], same[name])

    def test_none_has_no_dust_and_draws_nothing_for_it(self):
        with mock.patch.object(dust, 'Dust', side_effect=AssertionError):
            a, sweeps = self.run_plan('none', 3)
        self.assertIsNone(a.lidar_errors)
        for sweep in sweeps:
            self.assertFalse((sweep['semantic'] == lidar_errors.ERROR_CLASS).any())

    def drive(self, belts, seconds=3, **more):
        """The arena after driving so with a clean ladder, and how much of the tracks' dust is
        ahead of the robot's middle, and to its left, where it now stands."""
        a, sweeps = self.run_plan('ksc', seconds, tools=Tools(), belts=belts, **more)
        cloud = a.lidar_errors.dust.tracks
        x, y, yaw = a.pose
        away = np.meshgrid(cloud.x - x, cloud.y - y)
        ahead = np.cos(yaw) * away[0] + np.sin(yaw) * away[1]
        left = np.cos(yaw) * away[1] - np.sin(yaw) * away[0]
        total = max(cloud.depth.sum(), 1e-9)
        return a, sweeps, cloud.depth[ahead > 0].sum() / total, cloud.depth[left > 0].sum() / total

    def test_the_tracks_raise_it_behind_the_way_they_drive(self):
        forward, _, ahead, _ = self.drive((0.3, 0.3))
        self.assertGreater(forward.lidar_errors.dust.tracks.depth.max(), 0.05)
        self.assertLess(ahead, 0.05)
        _, _, ahead, _ = self.drive((-0.3, -0.3))
        self.assertGreater(ahead, 0.95)
        for a in (forward, self.drive((0.0, 0.0))[0]):  # its ladder is clean
            self.assertFalse(a.lidar_errors.dust.ladder.depth.any())
        self.assertFalse(self.drive((0.0, 0.0))[0].lidar_errors.dust.tracks.depth.any())

    def test_the_lidar_sees_it_when_backing_up_and_not_ahead(self):
        def bright(belts, seed):
            """Of the returns 1.0 to 1.3 m ahead, over some sweeps on the way to the middle."""
            facing = 0.0 if belts[0] > 0 else np.pi
            plan = dict(start=[1.4, 3.9, facing], features=[])
            a = Arena.from_plan(seed, plan, lidar_errors='ksc')
            a.lidar_errors.blending = 0.0
            sweeps = self.drive(belts, 5, arena=a)[1][2:]
            found = [(s['pts_mm'], s['semantic'] == lidar_errors.ERROR_CLASS) for s in sweeps]
            points, wrong = (np.concatenate(parts) for parts in zip(*found, strict=True))
            away = np.linalg.norm(points, axis=1) / 1000
            return wrong[(away > 1.0) & (away < 1.3) & (points[:, 0] > 200)].mean()

        # Some seeds have a gap between their patches just where the beams come down.
        self.assertGreater(np.mean([bright((-0.3, -0.3), seed) for seed in (8, 9, 10)]), 0.05)
        self.assertLess(bright((0.3, 0.3), 8), 0.01)

    def test_turning_in_place_raises_it_at_each_tracks_own_end(self):
        a = Arena.from_plan(7, PLAN)
        a.attitude()
        x, y, _ = a.pose
        left, right = treads.trails(a, (-0.3, 0.3), 0.0, 0.3 / HALF_GAUGE)
        np.testing.assert_allclose(left[:2], (x + CONTACT_HALF_LENGTH, y + HALF_GAUGE))
        np.testing.assert_allclose(right[:2], (x - CONTACT_HALF_LENGTH, y - HALF_GAUGE))
        self.assertEqual(left[2], a.pose[2])
        self.assertAlmostEqual(abs(right[2] - a.pose[2]), np.pi)
        # Its ends also slide sideways.
        self.assertGreater(min(left[3], right[3]), 0.3 + 0.25)

    def test_a_slipping_belt_raises_more_and_one_off_the_soil_none(self):
        a = Arena.from_plan(7, PLAN)
        a.attitude()
        rolling, slipping = (treads.trails(a, (0.3, 0.3), v, 0.0)[0][3] for v in (0.3, 0.1))
        self.assertAlmostEqual(rolling, 0.3)
        self.assertAlmostEqual(slipping, 0.5)
        x, y, _ = a.pose
        row, column = round((y + HALF_GAUGE) / CELL), round((x - CONTACT_HALF_LENGTH) / CELL)
        a.fixed[row, column] = True  # a rock under the left one's rear end
        self.assertEqual(len(treads.trails(a, (0.3, 0.3), 0.3, 0.0)), 1)
        self.assertEqual(len(treads.trails(a, (-0.3, -0.3), -0.3, 0.0)), 2)
        a.chassis.forces[:] = 0  # it hangs in the air
        self.assertEqual(treads.trails(a, (0.3, 0.3), 0.3, 0.0), [])

    def test_a_digs_dust_stays_in_the_arena_when_the_robot_backs_out(self):
        a, _ = self.run_plan('ksc', 10)
        cloud = a.lidar_errors.dust.ladder

        def middle():
            share = cloud.depth / cloud.depth.sum()
            return np.array([share.sum(0) @ cloud.x, share.sum(1) @ cloud.y])

        dug, start = middle(), a.pose[:2].copy()
        raised_at = start + [lidar_errors.TEETH_FRONT_M + dust.AHEAD_M, 0]
        self.assertLess(np.hypot(*(dug - raised_at)), 0.4)
        self.run_plan('ksc', 4, tools=Tools(stroke=1.0), belts=(-0.4, -0.4), arena=a)
        self.assertGreater(np.hypot(*(a.pose[:2] - start)), 0.8)
        self.assertLess(np.hypot(*(middle() - dug - 4 * dust.DRIFT_MPS)), 0.15)
        # What the tracks raise on the way lies between it and the robot.
        tracks = a.lidar_errors.dust.tracks
        lies = tracks.depth.sum(0) @ tracks.x / tracks.depth.sum()
        self.assertTrue(a.pose[0] < lies < middle()[0], lies)

    def test_boards_are_not_affected(self):
        beams = len(KSC)
        made = lidar_errors.LidarErrors(np.random.default_rng(1), 'ksc', raised(20))
        a = Arena.from_plan(7, PLAN)
        origins, directions = fired(KSC_FIRING, (a.R, a.base), a)
        sweep = lidar_errors.Sweep(origins, directions, a.ground_at)
        made.blending = 0.0
        for board in (True, False):
            distance, signal = np.full(beams, 1.2), np.ones(beams)
            wrong = made.disturb(KSC, distance, signal, sweep, np.full(beams, board))
            self.assertEqual(wrong.any(), not board)


if __name__ == '__main__':
    unittest.main()
