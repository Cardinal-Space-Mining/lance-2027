"""The LiDAR's beams swing while the drives run."""

import unittest

import numpy as np

from lunasim.sensors import shaking
from lunasim.sensors.scene import KSC, Scene, scan
from lunasim.sim.arena import Arena


class ShakingTest(unittest.TestCase):
    def test_swing_has_the_size_asked_for(self):
        rng = np.random.default_rng(1)
        at = np.linspace(0, 1, 1200, endpoint=False)
        sweeps = np.array([shaking.swing(rng, at, 0.001) for _ in range(300)])
        spells = sweeps.reshape(300, shaking.SPELLS, 100, 3).mean(axis=2)
        np.testing.assert_allclose(spells.std(axis=(0, 1)), 0.001, rtol=0.1)

    def test_grows_with_what_runs(self):
        by_drive = shaking.BEAM_SHAKING
        self.assertEqual(shaking.strength([0, 0, 0], by_drive), 0)
        for k, alone in enumerate(np.eye(3)):
            self.assertAlmostEqual(shaking.strength(alone, by_drive), by_drive[k])
        slow, both = (shaking.strength(s, by_drive) for s in ([0.25, 0, 0], [1, 1, 0]))
        self.assertTrue(0.5 * by_drive[0] < slow < by_drive[0] < both)

    def test_beams_hit_elsewhere_only_while_driving(self):
        a = Arena(7)
        pose = a.R, a.base
        steady = scan(Scene(a), pose, None, clean=True)
        for speed, moved_mm in ((0.0, 0.0), (100.0, 1.0)):
            a.power.left.velocity = speed
            shaken = scan(Scene(a), pose, np.random.default_rng(2))
            same, i, j = np.intersect1d(steady['beam'], shaken['beam'], return_indices=True)
            ground = steady['semantic'][i] == 1
            apart = steady['truth_xyz'][i][ground] - shaken['truth_xyz'][j][ground]
            self.assertGreater(ground.sum(), 0.1 * len(KSC))
            typical = 1000 * np.median(np.linalg.norm(apart, axis=1))
            self.assertGreaterEqual(typical, moved_mm)
            self.assertLess(typical, moved_mm * 30 + 1e-9)
