"""Soil packed into the tracks, and what their motors make of it and of a load."""

import unittest

import numpy as np

from lunasim.sim.arena import Arena
from lunasim.sim.clogging import CLEAN, KSC, ONE_SLACK, Clogging
from lunasim.sim.excavation import LIMIT, Load
from lunasim.sim.power import Power

STEP_M = 0.015  # of belt in a 50 ms tick at 0.3 m/s


def run(clogging, metres):
    """The drag's share over a drive, for both tracks."""
    shares = []
    for _ in range(round(metres / STEP_M)):
        clogging.advance([STEP_M, -STEP_M])
        shares.append(clogging.share)
    return np.array(shares)


class CloggingTests(unittest.TestCase):
    def test_a_clean_track_never_packs(self):
        self.assertEqual(run(Clogging(3, CLEAN), 50).max(), 0)

    def test_spells_come_and_go_as_at_ksc(self):
        # KSC 2026, over 8 m of belt: 0.25 above the usual drag in one stretch
        # out of ten, 0.5 in the worst one of 100 to 170 m.
        drives = [run(Clogging(seed, KSC), 136)[:9061, 0].reshape(17, -1) for seed in range(8)]
        stretches = np.median(drives, axis=2)
        self.assertAlmostEqual(np.percentile(stretches, 90), 0.4, delta=0.2)
        worst = stretches.max(axis=1).mean()
        self.assertTrue(0.3 < worst < 1.2, worst)
        self.assertLess(np.median(stretches), 0.3)

    def test_a_slack_track_packs_more_than_the_other(self):
        for seed in range(4):
            clogging = Clogging(seed, ONE_SLACK)
            slack = np.argmax(clogging.looseness)
            shares = run(clogging, 140).mean(axis=0)
            self.assertGreater(shares[slack], shares[1 - slack])

    def test_the_seed_decides_and_a_standing_belt_packs_nothing(self):
        one, same, other = (run(Clogging(seed, KSC), 60) for seed in (5, 5, 6))
        np.testing.assert_array_equal(one, same)
        self.assertFalse(np.array_equal(one, other))
        still = Clogging(5, KSC)
        for _ in range(200):
            still.advance([0, 0])
        self.assertEqual(still.share.max(), 0)

    def test_an_unknown_condition_is_refused(self):
        with self.assertRaises(ValueError):
            Clogging(1, 'loose')

    def test_the_arena_takes_its_tracks_from_the_plan_or_the_option(self):
        plan = dict(start=[2.0, 2.5, 0.0], features=[])
        self.assertEqual(Arena.from_plan(4, plan).power.clogging.condition, CLEAN)
        named = Arena.from_plan(4, dict(plan, tracks=KSC))
        self.assertEqual(named.power.clogging.condition, KSC)
        self.assertEqual(Arena.from_plan(4, plan, tracks=KSC).power.clogging.condition, KSC)


class TrackCurrentTests(unittest.TestCase):
    def current(self, left, right, weight=1.0, packed=(0, 0)):
        power = Power()
        power.clogging.buildup[:] = packed
        for _ in range(40):
            power.drive(left, right, 0, LIMIT, (0, 0), Load(), 0.05, weight=weight)
        return power.left.current, power.right.current

    def test_drag_grows_with_the_load_and_in_turns(self):
        # KSC 2026: about 14 A driving straight when empty and 26 A with 55 kg. The soil
        # took 3 to 7 A of that, and what was packed in the tracks about 2.
        empty, full = self.current(0.35, 0.35), self.current(0.35, 0.35, weight=1.9)
        self.assertAlmostEqual(empty[0], 9, delta=1.5)
        self.assertAlmostEqual(full[0] / empty[0], 1.9, delta=0.02)
        self.assertGreater(self.current(-0.35, 0.35)[0], 2 * empty[0])

    def test_a_packed_track_draws_more_and_falls_behind_at_its_limit(self):
        left, right = self.current(0.35, 0.35, packed=(1.0, 0))
        self.assertAlmostEqual(left, 2 * right, delta=0.1)
        power = Power()
        power.clogging.buildup[:] = 3.0, 0
        for _ in range(60):
            belts = power.drive(0.44, -0.44, 0, LIMIT, (0, 0), Load(), 0.05, weight=1.9)
        self.assertLess(belts[0], 0.8 * abs(belts[1]))


if __name__ == '__main__':
    unittest.main()
