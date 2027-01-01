"""The LiDAR's noise against both KSC runs of 2026 (LS-15, #15): fails if the robot's sensor
values drift from what was measured there (docs/calibration.md, The multiScan136).

The numbers are those of csm-dev's notebook/2026-12-ksc-pipeline/sensors.py: 327 raw sweeps
taken every 20 s, the noise from pairs of sweeps with the robot still.
"""

import unittest

import numpy as np

from lunasim.sensors.scene import KSC, Scene, scan
from lunasim.sim.arena import Arena

# Distance (m), range noise (mm) and intensity with its scatter, in runs 1 and 2.
MEASURED = (
    ((0.8, 1.2), (4.8, 4.7), (0.668, 0.662), (0.026, 0.020)),
    ((1.2, 1.7), (5.5, 5.1), (0.648, 0.645), (0.029, 0.023)),
    ((1.7, 2.5), (5.5, 4.3), (0.637, 0.635), (0.026, 0.023)),
    ((2.5, 3.5), (6.4, 5.3), (0.639, 0.635), (0.035, 0.035)),
    ((3.5, 5.0), (6.3, 5.9), (0.633, 0.619), (0.055, 0.067)),
    ((5.0, 7.0), (7.0, 5.9), (0.613, 0.584), (0.084, 0.110)),
)
RETURNS = 0.969, 0.961  # share of the rays
NOISE_MM, STRENGTH, SHARE = 1.0, 0.03, 0.02  # allowed beyond the two runs
SCATTER = 0.7, 1.3  # and of the smaller and the larger scatter


class LidarAgainstKsc(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        arena = Arena(seed=5)
        scene, rng = Scene(arena), np.random.default_rng(1)
        ranges = np.full((40, len(KSC)), np.nan)
        strength = ranges.copy()
        for k in range(len(ranges)):
            sweep = scan(scene, (arena.R, arena.base), rng)
            plain = ~sweep['reflective'] & (sweep['semantic'] != 8)
            beam = sweep['beam'][plain]
            ranges[k, beam] = np.linalg.norm(sweep['pts_mm'][plain], axis=1)
            strength[k, beam] = sweep['intensity'][plain]
        cls.ranges, cls.strength = ranges, strength
        cls.seen = np.isfinite(ranges).sum(0) > 20

    def test_noise_and_intensity_at_each_distance(self):
        distance = np.zeros(len(KSC))
        distance[self.seen] = np.nanmedian(self.ranges[:, self.seen], axis=0) / 1000
        for (near, far), noise, strength, scatter in MEASURED:
            here = self.seen & (distance > near) & (distance < far)
            with self.subTest(metres=(near, far)):
                self.assertGreater(here.sum(), 20)
                spread = np.sqrt(np.nanmean(np.nanvar(self.ranges[:, here], axis=0)))
                self.within(spread, noise, NOISE_MM)
                read = self.strength[:, here]
                self.within(np.nanmedian(read), strength, STRENGTH)
                least, most = SCATTER[0] * min(scatter), SCATTER[1] * max(scatter)
                self.assertTrue(least < np.nanstd(read) < most, np.nanstd(read))

    def test_share_of_rays_that_return(self):
        back = np.isfinite(self.ranges[:, self.seen]).mean()
        self.within(back, RETURNS, SHARE)

    def within(self, value, runs, allowed):
        self.assertGreater(value, min(runs) - allowed)
        self.assertLess(value, max(runs) + allowed)


if __name__ == '__main__':
    unittest.main()
