"""Skipping stable pairs must preserve cascades in both sweep directions."""

import ctypes as ct
import os
import subprocess
import tempfile
import unittest
from pathlib import Path
from unittest import mock

import numpy as np

from lunasim.sim import settling
from lunasim.sim.settling import relax

SOURCE = Path(__file__).with_name('plain_slump.cpp')


class SlideSkipTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        with tempfile.TemporaryDirectory() as folder:
            library = Path(folder) / 'plain.so'
            command = [os.environ.get('CXX', 'c++'), '-std=c++17', '-O2', '-fPIC', '-shared']
            subprocess.run([*command, str(SOURCE), '-o', str(library)], check=True)
            cls.plain = ct.CDLL(str(library))
        cls.plain.slump.argtypes = settling.LIBRARY.slump.argtypes
        cls.plain.slump.restype = None

    def check(self, fields, fixed, slope, passes):
        fast, plain = fields.copy(), fields.copy()
        z, loose, broken, returned = fast
        relax(z, loose, fixed, passes, broken, returned, slope)
        with mock.patch.object(settling, 'LIBRARY', self.plain):
            z, loose, broken, returned = plain
            relax(z, loose, fixed, passes, broken, returned, slope)
        np.testing.assert_array_equal(fast, plain)
        return not np.array_equal(plain, fields)

    def test_cascade_and_patch_edges(self):
        rng = np.random.default_rng(68)
        for shape in [(2, 3), (5, 17), (21, 31), (64, 64)]:
            fixed = rng.random(shape) < 0.05
            fields = rng.uniform(0.0, 0.001, (4, *shape))
            fields[0, :, -1] += 0.09
            fields[0, -1, 0] += 0.12
            fields[1] += 0.15
            slope = rng.uniform(0.45, 0.9, shape)
            for passes in (1, 2, 6):
                self.assertTrue(self.check(fields, fixed, slope, passes))

    def test_uneven_ground(self):
        rng = np.random.default_rng(75)
        slid = 0
        for roughness in (0.001, 0.003, 0.006, 0.02):
            for shape in [(1, 9), (9, 3), (7, 4), (33, 48)]:
                fields = np.maximum(0, rng.normal(0, 0.01, (4, *shape)))
                fields[0] = np.cumsum(rng.normal(0, roughness, shape), axis=1)
                fields[1] = np.maximum(0, rng.normal(0.02, 0.03, shape))
                fixed = rng.random(shape) < 0.1
                slope = rng.uniform(0.1, 0.9, shape)
                slid += self.check(fields, fixed, slope, 6)
        self.assertGreater(slid, 4)


if __name__ == '__main__':
    unittest.main()
