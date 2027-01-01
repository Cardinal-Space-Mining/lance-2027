"""False points: echoes blended at edges, and humps of dust ahead of the teeth."""

import unittest

import numpy as np

from lunasim.sensors import lidar_errors
from lunasim.sensors.scene import KSC, KSC_FIRING, Scene, fired, scan
from lunasim.sim.arena import Arena

PLAN = dict(start=[1.0, 1.0, 0.0], features=[])


def errors(seed=1, condition=lidar_errors.KSC):
    made = lidar_errors.LidarErrors(np.random.default_rng(seed), condition)
    made.fit(KSC)
    return made


def stepped(near, far):
    """Every beam at far, but for half of each layer at near: two edges a layer."""
    ahead = np.arctan2(KSC[:, 3], KSC[:, 2]) > 0
    return np.where(ahead, near, far).astype(float)


def blended(near, far, sweeps=40):
    """How many points a sweep over such a step gets wrong, and where they are."""
    wrong = []
    for seed in range(sweeps):
        distance = stepped(near, far)
        hit = errors(seed).blend(distance, np.zeros(len(KSC)))
        wrong.append(distance[hit])
    return np.mean([len(found) for found in wrong]), np.concatenate(wrong)


class BlendingTest(unittest.TestCase):
    def test_neighbours_share_a_layer_and_lie_a_degree_away(self):
        sides = lidar_errors.beside(KSC)
        for side in sides.T:
            np.testing.assert_array_equal(KSC[side, 1], KSC[:, 1])
            apart = np.degrees(np.arccos(np.clip((KSC[side, 2:] * KSC[:, 2:]).sum(1), -1, 1)))
            self.assertLess(apart.max(), 1.1)

    def test_points_lie_between_the_edge_and_the_background(self):
        _, found = blended(2.0, 2.4)
        self.assertGreater(len(found), 100)
        self.assertTrue(((found > 2.0) & (found < 2.4)).all())

    def test_close_echoes_blend_most_and_distant_ones_never(self):
        counts = [blended(2.0, 2.0 + gap)[0] for gap in (0.05, 0.3, 0.7, 1.0, np.inf)]
        self.assertEqual([counts[0], *counts[3:]], [0, 0, 0])
        self.assertGreater(counts[1], 1.5 * counts[2])
        self.assertGreater(counts[2], 0)

    def test_leaves_sloping_ground_alone(self):
        azimuth = np.arctan2(KSC[:, 3], KSC[:, 2])
        # Steps of up to 0.35 m from beam to beam, but as much on either side.
        distance = 5 + 20 * abs(azimuth)
        middle = abs(abs(azimuth) - np.pi / 2) < 1.4
        hit = errors().blend(distance, np.zeros(len(KSC)))
        self.assertFalse(hit[middle].any())


TEETH = (2.0, 2.5, 0.0)
DOWN, UP = 0.03, -0.03  # rad/s of the hinge


def ladder(made, seconds, chain=1.0, turning=0.0, depth=0.05, speed=0.0, laden=True, teeth=TEETH):
    """Tick the ladder on, and return the humps that rose meanwhile."""
    before = {id(hump) for hump in made.humps}
    risen = {}
    for _ in range(round(seconds * 20)):
        angle = (made.angle or 0.2) + turning * 0.05
        made.stir(0.05, chain, angle, depth, laden, speed, teeth)
        risen |= {id(hump): hump for hump in made.humps if id(hump) not in before}
    return list(risen.values())


class HumpTest(unittest.TestCase):
    def often(self, seeds=80, **move):
        """The share of seeds in which a move of the ladder raises a hump."""
        count = 0
        for seed in range(seeds):
            made = errors(seed)
            ladder(made, 0.5)  # it has dug before
            count += len(ladder(made, 4, **move)) > 0
        return count / seeds

    def test_the_running_chain_raises_them_going_into_the_soil_and_out(self):
        self.assertTrue(0.45 < self.often(turning=DOWN) < 0.75)
        self.assertGreater(self.often(turning=UP), 0.8)

    def test_nothing_else_does(self):
        self.assertEqual(self.often(), 0)  # digging on
        self.assertEqual(self.often(turning=UP, chain=0.0), 0)
        self.assertEqual(self.often(turning=DOWN, depth=0.0), 0)  # up in the air
        self.assertEqual(self.often(turning=UP, depth=0.0), 0)
        self.assertEqual(self.often(turning=UP, speed=0.2), 0)  # on the way
        self.assertEqual(len(ladder(errors(), 4, turning=DOWN, laden=False)), 0)

    def test_heavy_ones_also_rise_while_trenching(self):
        made = errors(3, lidar_errors.HEAVY)
        risen = ladder(made, 120, speed=0.03)
        self.assertTrue(8 <= len(risen) <= 26, len(risen))
        self.assertEqual(len(ladder(made, 60, speed=0.3, depth=0.0)), 0)
        self.assertEqual(len(ladder(errors(3), 120, speed=0.03)), 0)

    def test_stays_where_the_ladder_moved_and_outlasts_the_lift(self):
        lasted = []
        for seed in range(20):
            made = errors(seed)
            ladder(made, 0.5)
            risen = ladder(made, 6, turning=UP)
            if not risen:
                continue
            place = risen[0].middle.copy()
            # Off with the chain and away, with the ladder up.
            seconds = 0
            while made.humps:
                ladder(made, 0.5, chain=0.0, depth=0.0, speed=0.3, teeth=(0.5, 1.0, 2.0))
                seconds += 0.5
            np.testing.assert_array_equal(risen[0].middle, place)
            self.assertLess(np.hypot(*(place - TEETH[:2])), 0.9)
            lasted.append(seconds)
        self.assertGreater(len(lasted), 10)
        self.assertTrue(4 <= min(lasted) and max(lasted) <= 8, lasted)

    def test_are_larger_the_deeper_and_faster_the_chain_works(self):
        x, y = np.meshgrid(np.arange(0, 5, 0.02), np.arange(0, 5, 0.02))

        def litres(**digging):
            """Of the middle hump, while the ladder goes on lowering."""
            found = []
            for seed in range(30):
                made = errors(seed)
                ladder(made, 0.5, **digging)
                for hump in ladder(made, 3, turning=DOWN, **digging)[:1]:
                    hump.age, hump.lasts = 1.0, None
                    found.append(1e3 * 0.02**2 * hump.above(x, y).sum())
            return np.median(found)

        shallow, usual = litres(chain=0.83, depth=0.03), litres(chain=0.83, depth=0.11)
        self.assertLess(shallow, 0.5 * usual)
        self.assertLess(litres(chain=0.3, depth=0.11), 0.6 * usual)
        self.assertGreater(litres(chain=1.2, depth=0.11), 1.2 * usual)

    def test_grows_while_the_ladder_sinks_and_keeps_what_was_thrown(self):
        made = errors(1)
        made.raise_hump(TEETH, lift=True, strength=0.2)
        hump = made.humps[0]
        ladder(made, 3, chain=0.83, depth=0.11)
        self.assertGreater(hump.strength, 0.9)
        ladder(made, 2, chain=0.0, depth=0.0)
        self.assertGreater(hump.strength, 0.9)

    def test_stands_on_the_ground_ahead_of_the_teeth_and_bubbles(self):
        a = Arena.from_plan(7, PLAN)
        a.attitude()
        origins, directions = fired(KSC_FIRING, (a.R, a.base), a)
        plain = Scene(a, robot=False).trace(origins, directions)[0]
        sweep = lidar_errors.Sweep(origins, directions, a.ground_at)
        teeth = (a.pose[0] + lidar_errors.TEETH_FRONT_M, a.pose[1], 0.0)
        beams, change = [], {1: [], 20: []}
        for seed in range(20):
            made = errors(seed)
            made.raise_hump(teeth, lift=True)
            hump, tops = made.humps[0], []
            hump.age = 1.0
            for _ in range(21):
                distance = plain.copy()
                hit = made.cover(hump, distance, np.zeros(len(plain)), sweep)
                np.testing.assert_array_equal(distance[~hit], plain[~hit])
                self.assertTrue((distance[hit] < plain[hit]).all())
                tops.append(np.where(hit, (distance - plain) * directions[:, 2], np.nan))
                hump.age += 0.05
            beams.append(hit.sum())
            points = origins[hit] + distance[hit, None] * directions[hit]
            x = points[:, 0] - teeth[0]
            self.assertTrue(((x > -0.2) & (x < 1.0)).all())
            above = points[:, 2] - a.ground_at(points[:, 0], points[:, 1])
            self.assertTrue(((above > 0) & (above < 0.3)).all())
            for sweeps, found in change.items():
                found.append(1e3 * np.nanstd(np.array(tops[sweeps:]) - tops[:-sweeps]))
        self.assertTrue(100 < np.median(beams) < 300, np.median(beams))
        # As measured, less the ground's 5 mm: docs/calibration.md, False points.
        self.assertTrue(7 < np.median(change[1]) < 14, np.median(change[1]))
        self.assertTrue(18 < np.median(change[20]) < 35, np.median(change[20]))


class SweepTest(unittest.TestCase):
    def sweeps(self, condition, clean=False):
        a = Arena.from_plan(7, PLAN, lidar_errors=condition)
        a.ladder.buckets[:] = 1.0  # the chain carries soil
        noise = np.random.default_rng(2)
        return [scan(Scene(a), (a.R, a.base), noise, clean) for _ in range(5)]

    def test_marks_what_is_false_and_repeats_for_a_seed(self):
        first, again = self.sweeps('ksc'), self.sweeps('ksc')
        for sweep, same in zip(first, again):
            for name in sweep:
                np.testing.assert_array_equal(sweep[name], same[name])
        false = first[0]['semantic'] == lidar_errors.ERROR_CLASS
        self.assertGreater(false.sum(), 5)
        self.assertFalse(first[0]['reflective'][false].any())
        self.assertFalse(first[0]['instance'][false].any())

    def test_other_points_stay_as_they_were(self):
        plain, wrong = self.sweeps(None)[0], self.sweeps('ksc')[0]
        self.assertFalse((plain['semantic'] == lidar_errors.ERROR_CLASS).any())
        kept, i, j = np.intersect1d(plain['beam'], wrong['beam'], return_indices=True)
        true = wrong['semantic'][j] != lidar_errors.ERROR_CLASS
        np.testing.assert_array_equal(plain['truth_xyz'][i][true], wrong['truth_xyz'][j][true])

    def test_clean_sweeps_have_none(self):
        for sweep in self.sweeps('heavy', clean=True):
            self.assertFalse((sweep['semantic'] == lidar_errors.ERROR_CLASS).any())

    def test_rejects_an_unknown_condition(self):
        with self.assertRaisesRegex(ValueError, 'lidar errors'):
            Arena.from_plan(7, PLAN, lidar_errors='fog')


if __name__ == '__main__':
    unittest.main()
