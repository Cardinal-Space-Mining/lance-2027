"""Compare the accelerated settling operations with their SciPy definitions."""

import unittest

import numpy as np
from scipy.ndimage import binary_dilation, distance_transform_edt
from scipy.spatial.transform import Rotation

from lunasim.sim import fields
from lunasim.sim.settling import GAP_CELLS, nearest


class SettlingNativeTest(unittest.TestCase):
    def test_repeated_deposits(self):
        rng = np.random.default_rng(37)
        patch = np.s_[2:9, 3:11]
        for heap in (True, False):
            actual = rng.random((8, 12, 14))
            expected = actual.copy()
            shape = (53, 12) if heap else (53,)
            rows = rng.integers(7, size=shape)
            cols = rng.integers(8, size=shape)
            shares = rng.random(shape)
            shares[::3] = 0
            amounts = rng.random((4, 53)) * 0.002
            for index, amount in enumerate((*amounts, amounts[0])):
                delta = (amount[:, None] if heap else amount) * shares
                np.add.at(expected[index][patch], (rows, cols), delta)
            reset = shares > 0 if heap else delta > 0.0005
            cells = rows[reset], cols[reset]
            expected[5][patch][cells] = 0
            if heap:
                expected[6][patch][cells] = expected[7][patch][cells]
            layers = [layer[patch] for layer in actual]
            reposes = layers[6:] if heap else None
            fields.scatter(layers[:6], rows, cols, shares, amounts, reposes)
            np.testing.assert_array_equal(actual, expected)

    def test_masks(self):
        rng = np.random.default_rng(29)
        shape, window = (40, 50), np.s_[3:33, 4:45]
        z, fixed = rng.uniform(-0.1, 0.1, shape), rng.random(shape) < 0.1
        plane, limit, u, v = rng.uniform(-0.1, 0.1, (4, *z[window].shape))
        limit[rng.random(limit.shape) < 0.3] = np.inf
        belt = fields.under_bands(u, v, 0.05, 0.02, -0.06, 0.07)
        bands = (abs(abs(v) - 0.05) < 0.02) & (u > -0.06) & (u < 0.07)
        np.testing.assert_array_equal(belt, bands)
        clear = plane - z[window]
        for behind in (False, True):
            hull = (clear + limit <= 0.035) & ((u < 0) | (not behind))
            expected = fixed[window] | (belt & (clear < 0.035)) | hull
            actual = fields.standing_cells(
                z[window], fixed[window], plane, limit, u, belt, 0.035, behind
            )
            np.testing.assert_array_equal(actual, expected)
        for mask in (belt, belt & False, z > 0):
            np.testing.assert_array_equal(fields.true_cells(mask), np.nonzero(mask))

    def test_plan_rotation(self):
        from lunasim.sim.ground import rotation

        for yaw in np.random.default_rng(4).uniform(-7, 7, 300):
            expected = Rotation.from_euler('ZYX', [yaw, 0, 0]).as_matrix()
            np.testing.assert_array_max_ulp(rotation(yaw), expected, 2)

    def check_targets(self, roomy, belts, points):
        roomy, belts = np.ascontiguousarray(roomy), np.ascontiguousarray(belts)
        distance, found = distance_transform_edt(~roomy, return_indices=True)
        beside = binary_dilation(belts, iterations=GAP_CELLS)
        expected = distance[points], found[0][points], found[1][points], beside[points]
        for actual, reference in zip(nearest(roomy, belts, *points), expected, strict=True):
            np.testing.assert_array_equal(actual, reference)

    def test_ties_and_edges(self):
        rng = np.random.default_rng(73)
        roomy = np.zeros((25, 31), bool)
        roomy[1::6, 2::6] = True
        belts = rng.random(roomy.shape) < 0.005
        self.check_targets(roomy.T, belts.T, np.nonzero(~roomy.T))
        for _ in range(20):
            roomy = rng.random(roomy.shape) < 0.1
            self.check_targets(roomy, belts, np.nonzero(~roomy))

    def test_deep_and_dense_gaps(self):
        roomy = np.zeros((45, 42), bool)
        roomy[0, 0] = True
        belts = np.zeros_like(roomy)
        self.check_targets(roomy, belts, np.nonzero(~roomy))
        self.check_targets(roomy, belts, (np.array([40]), np.array([40])))
