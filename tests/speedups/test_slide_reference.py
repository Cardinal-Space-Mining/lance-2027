"""Reference results from the original exhaustive CPU soil sweeps."""

import unittest

import numpy as np

from lunasim.sim.settling import relax


class SoilSweepTests(unittest.TestCase):
    def test_cascades_reach_previously_stable_cells_in_both_directions(self):
        # Opposite corners need both scan directions. Soil also moves around
        # a fixed cell into a small hollow, including along diagonal pairs.
        z = np.zeros((5, 6))
        z[0, 0], z[-1, -1], z[2, 3] = 0.09, 0.12, -0.02
        fixed = np.zeros_like(z, bool)
        fixed[3, 3] = True
        loose = np.maximum(z, 0) * 0.8
        damage, returned = np.maximum(z, 0), loose * 0.2  # moved here, so nothing binds it
        relax(z, loose, fixed, 6, damage, returned)
        # Dense CPU reference elevations in mm, rounded to 1e-8 mm, of 30 December 2026.
        expected = [
            [21.14613177, 14.33362910, 9.95081421, 2.79124182, 0, 0],
            [14.36951694, 10.26832862, 2.84193645, 0, 0, 0],
            [6.12236092, 3.03066281, 0, -1.23175621, 5.72531053, 9.36153239],
            [0, 0, 3.45439522, 0, 12.72202278, 15.48878040],
            [0, 0, 4.47327273, 13.41913590, 18.76121658, 22.51268490],
        ]
        np.testing.assert_allclose(z * 1000, expected, atol=1e-8, rtol=0)
        np.testing.assert_allclose(
            [loose.sum(), damage.sum(), returned.sum()],
            [0.166623653517, 0.210000006862, 0.0336],
            atol=1e-12,
            rtol=0,
        )


if __name__ == '__main__':
    unittest.main()
