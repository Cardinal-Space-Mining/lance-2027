"""The CPU's fast loop over the grains gives the plain loop's bits."""

import ctypes as ct
import itertools
import os
import subprocess
import tempfile
import unittest
from pathlib import Path

import numpy as np

from lunasim import native
from lunasim.sim import stream

SOURCE = Path(__file__).with_name('plain_grains.cpp')


def scene(rng, count=1500):
    """Grains thrown at a slope beside a wall, some of them still gripped."""
    grains = np.zeros(count, stream.GRAIN)
    grains['position'] = rng.uniform([0.12, 0.12, 0.10], [0.36, 0.30, 0.42], (count, 3))
    grains['velocity'] = rng.normal([1.0, 0.0, -1.5], 0.6, (count, 3))
    grains['affine'] = rng.normal(0, 4, (count, 9))
    grains['bond'] = rng.random(count)
    grains['cohesion'] = rng.uniform(200, 4000, count)
    grains['mass'] = rng.uniform(5e-4, 2e-3, count)
    grains['volume'] = grains['mass'] / 1500
    a = stream.SoilStream()
    a.lip = stream.Lip(np.array([0.2, 0.2, 0.3]), np.eye(3), np.array([-0.3, 0, 0]), 0, 0.2)
    step = a.step_values((28, 24, 30), 3.7e-4, True)
    columns = np.zeros((28, 24), stream.COLUMN)
    columns['ground'] = 0.14 + 0.002 * np.arange(28)[:, None]
    columns['normal'] = np.array([-0.0995, 0, 0.995])
    columns['solid'][24:] = 1
    return grains, step, columns.ravel()


class GrainsNativeTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        with tempfile.TemporaryDirectory() as folder:
            library = Path(folder) / 'plain.so'
            command = [os.environ.get('CXX', 'c++'), '-std=c++17', '-O2', '-fPIC', '-shared']
            subprocess.run([*command, str(SOURCE), '-o', str(library)], check=True)
            cls.plain = ct.CDLL(str(library)).plainGrains

    def check(self, grains, step, columns, substeps=25):
        plain = grains.copy()
        shared = [ct.c_void_p(x.ctypes.data) for x in (step, columns)]
        self.plain(ct.c_void_p(plain.ctypes.data), len(plain), *shared, substeps)
        self.assertFalse(np.array_equal(plain['position'], grains['position']))
        for threads, any_processor in itertools.product((1, 3), (False, True)):
            fast = grains.copy()
            native.load().moveGrains(
                ct.c_void_p(fast.ctypes.data), len(fast), *shared, substeps, threads, any_processor
            )
            self.assertEqual(fast.tobytes(), plain.tobytes())

    def test_same_bits_as_the_plain_loop(self):
        for seed in range(3):
            self.check(*scene(np.random.default_rng(seed)))

    def test_momentum_too_large_for_the_short_cut(self):
        grains, step, columns = scene(np.random.default_rng(5), 200)
        grains['mass'][::3] *= 5e5
        self.check(grains, step, columns, substeps=2)


if __name__ == '__main__':
    unittest.main()
