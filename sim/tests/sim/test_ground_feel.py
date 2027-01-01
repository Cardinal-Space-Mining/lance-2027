"""Ground as the KSC driver rated it, and ridges a turning robot pushes up."""

import unittest

import numpy as np
from scipy.ndimage import gaussian_filter1d, map_coordinates

from lunasim.sim.arena import Arena
from lunasim.sim.belts import BELT_HALF_WIDTH, HALF_GAUGE, TURN_CENTER_X
from lunasim.sim.chassis import TRACK_GAUGE
from lunasim.viewer.settings import load_scene


def flat_arena(loose_m):
    plan = dict(start=[2.0, 2.5, 0.0], roughness=0, features=[], loose_m=loose_m)
    return Arena.from_plan(11, plan)


def turn(a, belt_speed=0.3, ticks=60):
    """Turn on the spot: yaw over what the belts would give without slip."""
    start = a.pose[2]
    for _ in range(ticks):
        a.step(-belt_speed, belt_speed, 0.0, False, 0.05, motor_feedback=True)
    return (a.pose[2] - start) / (2 * belt_speed * ticks * 0.05 / TRACK_GAUGE)


def turning_center(a):
    x, y, yaw = a.pose
    return x + TURN_CENTER_X * np.cos(yaw), y + TURN_CENTER_X * np.sin(yaw)


class GroundFeelTests(unittest.TestCase):
    def test_looser_ground_turns_slower(self):
        # Turns the driver rated 1, 2 and 3 gave 0.74, 0.69 and 0.61 (docs/calibration.md,
        # Ground the driver felt), 0.79 where the ground was fresh and level, as it is here.
        # None was rated 4 (17 mm). 5 cm lies between that and 5.
        hard, medium, soft = (turn(flat_arena(loose_m)) for loose_m in (0.0, 0.015, 0.05))
        self.assertAlmostEqual(hard, 0.79, delta=0.06)
        self.assertAlmostEqual(medium, 0.77, delta=0.07)
        # A thin cover hardly matters: turning belts loosen firm ground themselves.
        self.assertLessEqual(medium, hard + 0.03)
        self.assertLess(soft, medium - 0.03)

    def test_a_tilted_robot_turns_slower(self):
        # KSC: 0.75 of belt speed up to 2 degrees of tilt, 0.55 at 9 to 13 over all kinds of turns
        # and leans (whole replays 0.72 and 0.53). The worst is on the spot and straight uphill.
        level, tilted = flat_arena(0.01), flat_arena(0.01)
        tilted.z[:] += np.tan(np.radians(11)) * (tilted.X - 2.0)
        tilted.initial = tilted.z.copy()
        tilted.attitude()
        self.assertGreater(turn(level, ticks=20), 0.70)
        self.assertAlmostEqual(turn(tilted, ticks=20), 0.5, delta=0.1)

    def test_belts_that_turn_have_little_grip_left_to_climb(self):
        # KSC: arcs kept 0.93 of the way on the level and 0.70 on climbs over 6 degrees. Turning
        # on the spot the robot slid downhill, by 40 cm a radian and unit of slope.
        def way(slope_deg, left, right):
            a = flat_arena(0.01)
            a.z[:] += np.tan(np.radians(slope_deg)) * (a.X - 2.0)
            a.initial = a.z.copy()
            a.attitude()
            for _ in range(20):
                a.step(left, right, 0.0, False, 0.05, motor_feedback=True)
            return a.pose[0] - 2.0

        belts = 20 * 0.05 * 0.25
        self.assertGreater(way(0, 0.1, 0.4) / belts, 0.80)
        self.assertLess(way(9, 0.1, 0.4) / way(0, 0.1, 0.4), 0.93)  # fresh ground: it rolls freely
        self.assertGreater(way(9, 0.25, 0.25) / belts, 0.85)  # straight up it does not slip
        slid_down = way(0, -0.3, 0.3) - way(9, -0.3, 0.3)
        self.assertAlmostEqual(slid_down, 0.4 * 0.95 * np.tan(np.radians(9)), delta=0.04)

    def test_turning_fades_as_the_robot_sinks(self):
        # Run 1 at 36 s: 0.74 on arrival, 0.2 after 2 s and 0 after 5 s.
        a = flat_arena(0.21)
        each_second, belly_n = [], 0.0
        for _ in range(6):
            each_second.append(turn(a, ticks=20))
            belly_n = max(belly_n, a.chassis.body_load)
        self.assertGreater(each_second[0], 0.12)  # loose from the first moment here
        self.assertLess(each_second[-1], 0.12)
        self.assertGreater(belly_n, 10)  # the belly has landed

        # The soil lies against the belts, not in a pile away from them.
        x, y, yaw = a.pose
        along = np.linspace(-0.3, 0.3, 13)
        for side in (1, -1):
            across = side * (HALF_GAUGE + BELT_HALF_WIDTH + 0.02)
            rows = np.rint(100 * (y + np.sin(yaw) * along + np.cos(yaw) * across)).astype(int)
            cols = np.rint(100 * (x + np.cos(yaw) * along - np.sin(yaw) * across)).astype(int)
            self.assertGreater(np.median(a.z[rows, cols]) - a.base[2], 0.06)

    def test_worked_over_fluff_drives_and_turns_again(self):
        # A robot with 43 kg on level fluff, twice as much as any had at KSC. In replays of run 1's
        # soft spot it keeps 0.4 of a turn on later visits (KSC 0.43), here less.
        a = flat_arena(0.15)
        self.assertLess(turn(a, ticks=80), 0.35)
        a.rig.bin.preload(43)
        for _ in range(4):
            for speed in (-0.3, 0.3):
                for _ in range(40):
                    a.step(speed, speed)
            again = turn(a, ticks=30)
        self.assertGreater(again, 0.04)
        # It slows to 0.78 while it climbs out of the hole it turned.
        for tick in range(60):
            a.step(0.3, 0.3)
            if tick >= 10:
                self.assertGreater(a.chassis.speed, 0.75 * 0.3)
        self.assertGreater(a.chassis.speed, 0.9 * 0.3)

    def test_belts_climb_a_pile_instead_of_planing_it_off(self):
        # They once cut a 12 cm mound down to 6 cm and rose 2 cm over it. They
        # sink into a loose one, but not all the way, and leave ruts whose walls stand.
        for loose_share, least_rise_mm, least_left_m in ((0.9, 35, 0.045), (0.0, 75, 0.07)):
            with self.subTest(loose_share=loose_share):
                a = flat_arena(0.02)
                a.pose = np.array([3.6, 3.3, 0.0])
                a.z.fill(0)
                far = np.hypot((a.X - 2.8) / 0.33, (a.Y - 3.3) / 0.6)
                mound = 0.12 * np.clip(1.2 * np.cos(np.clip(far, 0, 1) * np.pi / 2), 0, 1)
                a.z += mound
                a.loose += loose_share * mound
                a.attitude()
                before, rise = a.mass(), []
                for _ in range(120):
                    a.step(-0.3, -0.3)
                    rise.append(1000 * a.base[2])
                self.assertGreater(max(rise), least_rise_mm)
                self.assertLess(max(rise), 105)
                under_belts = abs(abs(a.Y - 3.3) - HALF_GAUGE) < 0.04
                self.assertGreater(a.z[under_belts].max(), least_left_m)
                self.assertAlmostEqual(a.mass(), before, places=7)

    def test_ksc_bed_is_hard_at_the_start_and_soft_where_others_dug(self):
        a = Arena(7, 0, [])

        def cover(x, y):
            return a.loose[round(100 * y) - 15 : round(100 * y) + 15, round(100 * x)].mean()

        self.assertLess(cover(1.3, 0.8), 0.03)
        self.assertLess(cover(5.5, 0.9), 0.03)
        self.assertGreater(cover(0.8, 3.5), 0.10)
        self.assertLess(cover(2.2, 3.5), cover(0.8, 3.5))

    def test_live_practice_scene_uses_the_rated_bed(self):
        a, _ = load_scene('KSC')
        self.assertLess(a.loose[70:90, 120:140].mean(), 0.03)
        self.assertGreater(a.loose[340:360, 70:90].mean(), 0.10)

    def test_robot_sinks_into_fluff_before_it_turns(self):
        def height_mm(loose_m, turning_ticks=0):
            a = flat_arena(loose_m)
            a.z.fill(0)
            a.attitude()
            before = a.mass()
            for _ in range(40):
                a.step(0, 0)
            standing = 1000 * a.base[2]
            turn(a, ticks=turning_ticks or 1)
            self.assertAlmostEqual(a.mass(), before, places=7)
            return standing, 1000 * a.base[2]

        # Run 1's soft spot: 38 mm below the untouched ground on arrival, where
        # the belts had slipped on the way in, and 55 to 76 mm once turning.
        # Medium ground held the robot.
        standing, turned = height_mm(0.21, 60)
        self.assertLess(standing, -24)
        self.assertGreater(standing, -90)
        self.assertLess(turned, -50)
        self.assertGreater(height_mm(0.045)[0], -10)
        self.assertGreater(height_mm(0.01)[0], -4)

    def test_turn_leaves_a_lumpy_bank(self):
        # In the KSC videos the bank around a turn is a band of crumbs and
        # lumps. Blurring the soil outward left it as smooth as a moulding:
        # 0.6 mm along the ring, and a third of the slopes at one angle.
        a = flat_arena(0.045)
        a.z.fill(0)
        a.attitude()
        turn(a, ticks=120)
        angle = np.arange(0, 2 * np.pi, 0.015)
        x, y = turning_center(a)
        rows = 100 * (y + 0.64 * np.sin(angle))
        cols = 100 * (x + 0.64 * np.cos(angle))
        crest = map_coordinates(a.z, [rows, cols], order=1)
        lumps = crest - gaussian_filter1d(crest, 5, mode='wrap')
        self.assertGreater(1000 * lumps.std(), 1.8)

        slope = np.hypot(*np.gradient(a.z, 0.01))
        near = np.hypot(a.X - x, a.Y - y) < 0.8
        steep = slope[near & (slope > 0.3)]
        self.assertLess(np.mean(abs(steep - 0.625) < 0.04), 0.2)

    def test_turn_pushes_a_ridge_outside_the_tracks(self):
        def ring_mm(a, inner, outer):
            x, y = turning_center(a)
            radius = np.hypot(a.X - x, a.Y - y)
            return 1000 * a.z[(radius > inner) & (radius < outer)].mean()

        a = flat_arena(0.045)
        a.z.fill(0)
        a.attitude()
        before = a.mass()
        turn(a, ticks=100)
        # LiDAR around run 2 turns: about -12 mm under the tracks, +6 outside.
        self.assertLess(ring_mm(a, 0.3, 0.5), -6)
        self.assertGreater(ring_mm(a, 0.5, 0.7), 1.5)
        self.assertAlmostEqual(a.mass(), before, places=7)
        firm = flat_arena(0.003)
        firm.z.fill(0)
        firm.attitude()
        turn(firm, ticks=100)
        # As high as on medium ground: LiDAR has +4 mm there around firm turns.
        self.assertAlmostEqual(ring_mm(firm, 0.5, 0.7), 4, delta=2)


if __name__ == '__main__':
    unittest.main()
