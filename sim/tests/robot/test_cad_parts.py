"""tools/cad_parts.py: the wheels of a loop from the parts that lie on it."""

import importlib.util
import unittest

import numpy as np

from lunasim import REPO_DIR
from lunasim.robot.moving_cad import loop

SPEC = importlib.util.spec_from_file_location('cad_parts', REPO_DIR / 'tools/cad_parts.py')
cad_parts = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(cad_parts)

WHEELS = ((-0.4, 0.09, 0.07), (-0.38, 0.27, 0.05), (0.45, 0.09, 0.07))


class LoopFitTest(unittest.TestCase):
    def setUp(self):
        points, _ = loop(WHEELS, 0.0, 44, 0.0)
        self.points = points[:, [0, 2]]

    def test_rough_wheels_find_the_loop(self):
        rough = np.array(WHEELS) + [[0.02, -0.01, 0.01], [-0.01, 0.02, -0.01], [-0.02, 0.01, 0.01]]
        off, _ = cad_parts.off_loop(self.points, cad_parts.fit(self.points, rough))
        self.assertLess(np.abs(off).max(), 0.001)

    def test_parts_inside_the_loop_are_told_apart(self):
        inner, _ = loop(tuple((x, z, r - 0.003) for x, z, r in WHEELS), 0.0, 44, 0.0)
        off, _ = cad_parts.off_loop(inner[:, [0, 2]], WHEELS)
        np.testing.assert_allclose(off, -0.003, atol=2e-4)


if __name__ == '__main__':
    unittest.main()
