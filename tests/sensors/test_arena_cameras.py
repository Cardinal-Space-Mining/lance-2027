"""The arena's own cameras and their wide-angle lens."""

import unittest
from unittest.mock import patch

import numpy as np

from lunasim.sensors import arena_cameras
from lunasim.sensors.scene import Lens, Scene, camera
from lunasim.sim.arena import Arena

LENS = Lens(0.526, -0.063)


class LensTest(unittest.TestCase):
    def test_tangent_inverts_the_lens(self):
        angles = np.linspace(0.05, 1.1, 30)
        np.testing.assert_allclose(LENS.tangent(LENS.radius(angles)), np.tan(angles), rtol=1e-4)

    def test_the_table_reproduces_the_plane(self):
        """The CUDA renderer's lookup table against the CPU's exact rays."""
        width, height = 192, 108
        x, y = LENS.plane(width, height)
        corner, stretch, half = LENS.table(width, height)
        u = (np.arange(width) - (width - 1) / 2) / width
        v = (np.arange(height)[:, None] - (height - 1) / 2) / width
        found = np.interp(np.hypot(u, v), np.linspace(0, corner, len(stretch)), stretch)
        np.testing.assert_allclose(u * found, x, atol=1e-3)
        np.testing.assert_allclose(v * found, y, atol=1e-3)
        self.assertLessEqual(np.abs(x).max(), half[0])
        self.assertLessEqual(np.abs(y).max(), half[1])

    def test_a_weak_lens_is_a_pinhole(self):
        a = Arena(7, 0, [])
        size, narrow = (48, 27), 100.0  # image widths per radian
        K = np.array([[narrow * 48, 0, 23.5], [0, narrow * 48, 13], [0, 0, 1]])
        view = arena_cameras.look(0.8, 0.6), np.array([0.2, 0.2, 1.2])
        images = [
            camera(Scene(a), K, *size, np.random.default_rng(0), True, view, lens)
            for lens in (None, Lens(narrow, 0.0))
        ]
        np.testing.assert_allclose(images[0]['depth'], images[1]['depth'], atol=1e-3)


class ArenaCameraTest(unittest.TestCase):
    def setUp(self):
        self.a = Arena(7, 0, [])
        self.cameras = {c.name: c for c in arena_cameras.cameras(self.a)}

    def test_look_axes(self):
        R = arena_cameras.look(0.7, 0.5, 0.2)
        np.testing.assert_allclose(R.T @ R, np.eye(3), atol=1e-12)
        self.assertAlmostEqual(np.linalg.det(R), 1.0)
        self.assertAlmostEqual(R[2, 2], -np.sin(0.5))
        level = arena_cameras.look(0.0, 0.0)
        np.testing.assert_allclose(level, [[0, 0, 1], [-1, 0, 0], [0, -1, 0]], atol=1e-12)

    def test_ksc_has_four_corners_and_two_ptz(self):
        followers = [c.follows for c in self.cameras.values()]
        self.assertEqual((followers.count(False), followers.count(True)), (4, 2))
        for c in self.cameras.values():
            # Each looks into the bed from its edge.
            aim = c.eye[:2] + arena_cameras.look(c.yaw, c.pitch)[:2, 2]
            middle = np.array([self.a.width_m, self.a.height_m]) / 2
            self.assertLess(np.linalg.norm(aim - middle), np.linalg.norm(c.eye[:2] - middle))

    def test_ucf_has_none(self):
        with patch.object(self.a, 'venue', 'ucf'):
            self.assertEqual(arena_cameras.cameras(self.a), [])

    def test_ptz_waits_then_catches_up(self):
        a, ptz = self.a, self.cameras['far_ptz']
        a.pose[:2] = [1.5, 2.0]
        self.assertTrue(ptz.track(a, 0.05))
        yaw = ptz.yaw
        a.pose[0] += arena_cameras.PTZ_DEAD_ZONE_M * 0.9
        self.assertFalse(ptz.track(a, 0.05))
        self.assertEqual(ptz.yaw, yaw)
        a.pose[0] += 1.0
        for _ in range(200):
            ptz.track(a, 0.05)
        off = np.linalg.norm(ptz.target[:2] - a.pose[:2])
        self.assertAlmostEqual(off, arena_cameras.PTZ_DEAD_ZONE_M, places=2)

    def test_steering_holds_until_told_to_follow(self):
        a, ptz = self.a, self.cameras['near_ptz']
        ptz.track(a, 0.05)
        yaw, pitch = ptz.yaw, ptz.pitch
        ptz.steer(0.1, 5.0)
        self.assertAlmostEqual(ptz.yaw, yaw - 0.1)
        self.assertAlmostEqual(ptz.pitch, arena_cameras.STEEPEST)
        self.assertFalse(ptz.track(a, 0.05))
        ptz.zoom(0.01)
        self.assertEqual(ptz.fov, arena_cameras.PTZ_ZOOM_DEG[0])
        ptz.follow()
        self.assertTrue(ptz.track(a, 0.05))
        self.assertAlmostEqual(ptz.pitch, pitch)

    def test_fixed_cameras_do_not_move(self):
        fixed = self.cameras['start_corner']
        before = fixed.yaw, fixed.pitch
        fixed.steer(0.5, 0.5)
        fixed.zoom(0.5)
        self.assertFalse(fixed.track(self.a, 1.0))
        self.assertEqual((fixed.yaw, fixed.pitch), before)

    def test_a_corner_camera_sees_the_bed(self):
        shot = self.cameras['start_corner'].capture(self.a, 96, 54)
        self.assertEqual(shot['rgb'].shape, (54, 96, 3))
        self.assertGreater((shot['semantic'] == 1).mean(), 0.2)


if __name__ == '__main__':
    unittest.main()
