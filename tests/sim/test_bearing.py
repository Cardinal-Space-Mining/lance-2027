"""How much a shoe can press on flat and on uneven ground."""

import unittest

import numpy as np

from lunasim.sim import packing
from lunasim.sim.bearing import ground_strength
from lunasim.sim.ground import CELL, LOOSE_REPOSE_SLOPE

SIZE = 41
MIDDLE = SIZE // 2
BELT_PA = 30e3  # the most a belt presses on flat ground


def strength_kpa(height_m, half_width_m=0.03, loose=False):
    """Of the ground on top of a flat ridge in the middle of a bed."""
    z, layer = np.zeros((SIZE, SIZE)), np.zeros((SIZE, SIZE))
    across = abs(np.arange(SIZE) - MIDDLE) * CELL
    z[:] = np.where(across <= half_width_m, height_m, 0)
    if loose:
        layer[:] = z + 0.2
    repose = np.full_like(z, LOOSE_REPOSE_SLOPE)
    where = np.array([MIDDLE]), np.array([MIDDLE])
    fixed = np.zeros_like(z, bool)
    return ground_strength(z, layer, 0 * z, repose, fixed, where)[0] / 1000


class BearingTests(unittest.TestCase):
    def test_flat_ground_bears_a_belt(self):
        self.assertGreater(strength_kpa(0), 5 * BELT_PA / 1000)
        # Loose ground bears a belt that stands on all of its length (5 kPa).
        self.assertGreater(strength_kpa(0, loose=True), 10)
        self.assertLess(strength_kpa(0, loose=True), BELT_PA / 1000)

    def test_a_higher_bump_bears_less(self):
        for loose in (False, True):
            with self.subTest(loose=loose):
                bears = [strength_kpa(h, loose=loose) for h in (0, 0.01, 0.02, 0.03, 0.05)]
                self.assertTrue(np.all(np.diff(bears) < 0), bears)

    def test_a_pillar_keeps_its_unconfined_strength(self):
        # 2 c tan(45 degrees + phi / 2), with phi 45 degrees for firm soil.
        self.assertAlmostEqual(
            strength_kpa(0.1), 2 * packing.COHESION * (1 + np.sqrt(2)) / 1000, places=6
        )

    def test_a_broad_mound_bears_like_flat_ground(self):
        self.assertAlmostEqual(strength_kpa(0.1, half_width_m=0.1), strength_kpa(0), places=6)


if __name__ == '__main__':
    unittest.main()
