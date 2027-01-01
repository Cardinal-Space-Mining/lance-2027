"""Full physics must agree with and without ray tracing and camera marks."""

import json
import unittest

import numpy as np

from lunasim import SCENARIO_DIR
from lunasim.sensors.scene import Scene
from lunasim.sim import rocks
from lunasim.sim.arena import Arena


class HeadlessTest(unittest.TestCase):
    def test_no_rays_same_motion(self):
        plan = dict(
            start=[1.0, 3.65, 0.0],
            features=[['rock', 2.6, 3.5, 0.32, 0.30, 0.18, 'rounded']],
            battery=0.75,
            stones='ksc',
        )
        normal = Arena.from_plan(7, plan)
        lean = Arena.from_plan(7, plan, ray_geometry=False, camera_marks=False)
        self.assertFalse(hasattr(lean, 'tris'))
        self.assertIsNone(lean.color)
        self.assertIsNone(lean.finish.cells)
        self.assertEqual(lean.groundwork, normal.groundwork)
        for key in ('inside', 'outside', 'live'):
            self.assertNotIn(key, lean.env)
            self.assertIn(key, normal.env)
        for key in ('fixed', 'wall_slabs'):
            np.testing.assert_array_equal(lean.env[key], normal.env[key])
        with self.assertRaisesRegex(ValueError, 'ray_geometry'):
            Scene(lean)
        with self.assertRaisesRegex(ValueError, 'ray_geometry'):
            lean.start_competition()
        if normal.bodies:
            for a in (normal, lean):
                body = a.bodies[0]
                rocks.apply_push(a, {0: (body.x + 0.01, body.y, body.yaw)})
        for cmd in [(0.2, 0.2, 0), (0.1, -0.1, 0), (0.07, 0.07, 0.08)] * 3:
            self.assertEqual(normal.step(*cmd), lean.step(*cmd))
            for name in ('pose', 'z', 'loose', 'damage', 'returned', 'rock_top', 'travel'):
                np.testing.assert_array_equal(getattr(normal, name), getattr(lean, name))
            np.testing.assert_array_equal(normal.stones.at, lean.stones.at)
            self.assertEqual(normal.power.battery.charge, lean.power.battery.charge)

    def test_scoring_retains_surveys(self):
        plan = json.loads((SCENARIO_DIR / 'ksc27.json').read_text())
        arena = Arena.from_plan(7, plan, ray_geometry=False, camera_marks=False)
        self.assertTrue(arena.ray_geometry)
        self.assertIsNotNone(arena.match.before)
        self.assertEqual(arena.match.report(arena)['scored_l'], 0)
        rows = np.arange(100, 130)
        arena.geometry_moved(rows)
        self.assertEqual(np.flatnonzero(arena.moved_tris).tolist(), rows.tolist())
        self.assertTrue(arena.moved_nodes[0])  # around all of them
