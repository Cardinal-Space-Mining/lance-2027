"""The soil runs on to the walls: no ray slips past the edge of the bed."""

import json
import unittest

import numpy as np

from lunasim import SCENARIO_DIR
from lunasim.sensors.scene import Scene
from lunasim.sim.arena import Arena
from lunasim.sim.geology import GROUND_ID

LOW_M = 0.12  # of the pipes along KSC's walls and the boards along UCF's


class EdgeTests(unittest.TestCase):
    def outward(self, a, count=60):
        """Rays from half a metre inside each edge that cross it at LOW_M or
        below, down to the ground there."""
        width, height = a.width_m, a.height_m
        along, low = np.meshgrid(np.linspace(0.03, 0.97, count), np.linspace(0.0, LOW_M, 5))
        along, low = along.ravel(), low.ravel()
        starts, ends = [], []
        for x0, x1 in ((0.5, 0.0), (width - 0.5, width)):
            for points, x, z in ((starts, x0, low + 0.3), (ends, x1, low)):
                points.append(np.column_stack([np.full(len(z), x), along * height, z]))
        for y0, y1 in ((0.5, 0.0), (height - 0.5, height)):
            for points, y, z in ((starts, y0, low + 0.3), (ends, y1, low)):
                points.append(np.column_stack([along * width, np.full(len(z), y), z]))
        starts, ends = np.vstack(starts), np.vstack(ends)
        rays = ends - starts
        return starts, rays / np.linalg.norm(rays, axis=1, keepdims=True)

    def test_no_ray_falls_through_beside_the_bed(self):
        plan = json.loads((SCENARIO_DIR / 'ksc27.json').read_text())
        for layout in (None, 'ucf_left', 'ucf_right'):
            with self.subTest(layout=layout):
                a = Arena.from_plan(7, plan, layout=layout)
                # Soil heaped or dug away at the edge must open no gap either.
                for change in (0.0, 0.08, -0.08):
                    a.z += change
                    distance, points, *_ = Scene(a).trace(*self.outward(a))
                    a.z -= change
                    self.assertTrue((distance > 0).all())
                    self.assertGreater(points[:, 2].min(), a.z.min() - 0.09)

    def test_the_soil_behind_the_edge_is_ground(self):
        a = Arena.from_plan(7, json.loads((SCENARIO_DIR / 'ksc27.json').read_text()))
        scene = Scene(a)
        # Under the pipe, seen from the side.
        start = np.array([[2.0, 0.6, 0.35]])
        ray = np.array([[2.0, -0.10, 0.0]]) - start
        _, points, *_ = scene.trace(start, ray / np.linalg.norm(ray))
        self.assertEqual(scene.materials[0], GROUND_ID)
        self.assertLess(points[0, 1], -0.05)

    def test_the_soil_ends_inside_the_walls(self):
        plan = json.loads((SCENARIO_DIR / 'ksc27.json').read_text())
        for layout in (None, 'ucf_left', 'ucf_right'):
            a = Arena.from_plan(7, plan, layout=layout)
            scene, edges = Scene(a, robot=False), a.env['soil']
            for side, edge in enumerate(edges):
                axis, outward = side % 2, (-1, 1)[side // 2]
                with self.subTest(layout=layout, side=side):
                    low, high = edges[1 - axis], edges[3 - axis]
                    start, ray = np.zeros((2, 200, 3))
                    start[:, 1 - axis] = np.linspace(low + 0.5, high - 0.5, 200)
                    start[:, axis], ray[:, axis] = edge + 0.1 * outward, -outward
                    start[:, 2] = 0.03
                    met = scene.trace(start, ray)[1][:, axis]
                    self.assertGreater(np.median((met - edge) * outward), 0)


if __name__ == '__main__':
    unittest.main()
