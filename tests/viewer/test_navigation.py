"""Headless regression tests for manual controls and orbit views."""

import unittest

import numpy as np

from lunasim.sensors.observer import observe, preset
from lunasim.sensors.scene import Scene
from lunasim.sim import contacts
from lunasim.sim.arena import Arena
from lunasim.viewer.controls import KeyProbe, ManualInput
from lunasim.viewer.navigation import Orbit, pick


class DrivingTests(unittest.TestCase):
    def setUp(self):
        self.a = Arena(4, 0, [])
        self.pad = ManualInput()

    def tick(self):
        return self.a.step(*self.pad.sample(self.a.chassis))

    def test_tap_hold_and_brake(self):
        first = self.a.pose.copy()
        self.pad.press('w')
        self.pad.release('w')
        self.tick()
        np.testing.assert_array_equal(self.a.pose, first)
        for _ in range(9):
            self.pad.press('w')
            self.tick()
        self.assertGreater(self.a.pose[0], first[0])
        self.pad.release('w')
        stop = self.a.pose.copy()
        self.tick()
        np.testing.assert_array_equal(stop, self.a.pose)
        self.pad.press('a')
        self.tick()
        self.assertGreater(self.a.pose[2], stop[2])
        self.pad.clear()
        stop = self.a.pose.copy()
        self.tick()
        np.testing.assert_array_equal(stop, self.a.pose)

    def test_slow_frame_catches_up_and_stops_on_missing_release(self):
        from types import SimpleNamespace
        from unittest.mock import Mock, patch

        from lunasim.viewer.live import Simulator
        from lunasim.viewer.pacing import SimRate, StepClock

        sim = Simulator.__new__(Simulator)
        sim.a = self.a
        sim.controls, sim.keys = self.pad, self.pad.held
        sim.win, sim.render = Mock(), Mock()
        sim.probe = Mock()
        sim.probe.down.side_effect = lambda keys, fallback: keys & physical
        sim.manual, sim.paused, sim.dirty = True, False, False
        sim.frame = sim.camera_time = sim.refine = 0
        sim.clock, sim.sim_rate = StepClock(0.0), SimRate()
        sim.releases, sim.mode = {}, 'Overhead'
        physical = {'w'}
        with patch('lunasim.viewer.live.time.monotonic', side_effect=[0.3, 0.45, 0.6]):
            # A 300 ms frame owes six steps; the clock runs at most four.
            sim.tick()
            self.assertEqual(sim.frame, 4)
            self.assertGreater(sim.a.chassis.speed, 0)
            stop = sim.a.pose.copy()
            physical.clear()
            sim.keydown(SimpleNamespace(keysym='w'))  # stale repeat
            sim.tick()
            self.assertEqual(sim.frame, 7)
            np.testing.assert_array_equal(sim.a.pose, stop)
            self.assertEqual(sim.a.chassis.speed, 0.0)
            physical.add('s')  # new press still waiting in the Tk queue
            sim.tick()
            self.assertLess(sim.a.pose[0], stop[0])
            self.assertEqual(sim.frame, 10)

    def test_block_and_retreat(self):
        a = self.a
        a.pose[:] = [6.2, 3.4, 0]
        a.attitude()
        self.assertFalse(a.blocked(a.pose))
        self.pad.press('w')
        # Driven head-on into the east wall, it stops there.
        for _ in range(20):
            x = a.pose[0]
            self.tick()
        self.assertEqual(a.contact, 'wall')
        self.assertAlmostEqual(a.pose[0], x, places=3)
        self.pad.release('w')
        self.pad.press('s')
        self.assertFalse(self.tick())
        self.assertLess(a.pose[0], x)
        self.assertFalse(a.blocked(a.pose))

    def test_corner_allows_retreat_when_turn_is_blocked(self):
        # The rear corner against the west wall: a forward turn still gets
        # the robot away from it, and never into it.
        a = self.a
        a.pose[:] = [0.6601, 3.1, 0]
        a.attitude()
        self.pad.press('a')
        self.pad.press('w')
        before = a.pose.copy()
        blocked = self.tick()
        if not contacts.walls_by_height():
            self.assertTrue(blocked)  # the turn alone is blocked at the bed's edge
        self.assertGreater(a.pose[0], before[0])
        self.assertFalse(a.blocked(a.pose))


class ProbeTests(unittest.TestCase):
    def test_backlog_and_missed_direction_change(self):
        class Probe:
            def down(self, keys, fallback):
                return keys & {'s'}

        pad = ManualInput()
        for _ in range(50):
            pad.press('w')
            pad.release('w')
        pad.press('w')
        pad.press('e')
        pad.sync(Probe())
        self.assertEqual(pad.held, {'s'})
        from types import SimpleNamespace

        chassis = SimpleNamespace(speed=0.25, turn=0.3)
        self.assertEqual(pad.sample(chassis), (-0.29, -0.29, 0, False))
        self.assertEqual((chassis.speed, chassis.turn), (0, 0))

    def test_event_fallback_cancels_unsampled_commands(self):
        probe = KeyProbe.__new__(KeyProbe)
        probe.display = None
        pad = ManualInput()
        for key in ('w', 'q', 'e', 'left'):
            pad.press(key)
            pad.release(key)
        pad.press('right')
        pad.sync(probe)
        self.assertEqual(pad.held, {'right'})
        pad.clear()
        pad.sync(probe)
        self.assertFalse(pad.held)


class CameraTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.a = Arena(1, 0, [])

    def test_adopt_and_rotate(self):
        cam = Orbit()
        for chase in (False, True):
            view = preset(self.a, chase)
            cam.adopt(self.a, view)
            for x, y in zip(cam.view(self.a), view):
                np.testing.assert_allclose(x, y, atol=1e-9)
            cam.rotate(self.a, 125, 53)
            R, eye, _ = cam.view(self.a)
            np.testing.assert_allclose(R.T @ R, np.eye(3), atol=1e-9)
            np.testing.assert_allclose(eye + cam.distance * R[:, 2], cam.center(self.a))
            # Orbiting keeps the pivot fixed and its distance from the eye.
            pivot = cam.pivot_world(self.a)
            span = np.linalg.norm(pivot - eye)
            cam.rotate(self.a, -40, -30)
            np.testing.assert_allclose(cam.pivot_world(self.a), pivot, atol=1e-9)
            self.assertAlmostEqual(np.linalg.norm(pivot - cam.view(self.a)[1]), span)

    def test_double_click_pivot_keeps_view(self):
        cam = Orbit()
        cam.arena(321, 201)
        R, eye, _ = cam.view(self.a)
        cam.focus(self.a, [1.0, 1.0, 0.0])
        R2, eye2, _ = cam.view(self.a)
        np.testing.assert_allclose(R, R2)
        np.testing.assert_allclose(eye, eye2)
        cam.rotate(self.a, 30, -20)
        np.testing.assert_allclose(cam.pivot_world(self.a), [1.0, 1.0, 0.0])
        self.assertTrue(cam.top_down(self.a))
        self.assertAlmostEqual(cam.elevation, np.pi / 2)
        self.assertFalse(cam.top_down(self.a))

    def test_follow_rides_with_robot(self):
        cam = Orbit()
        cam.adopt(self.a, preset(self.a, True))
        before = cam.view(self.a)[1] - self.a.base
        self.a.base = self.a.base + [0.3, 0.1, 0.0]
        np.testing.assert_allclose(cam.view(self.a)[1] - self.a.base, before, atol=1e-9)
        self.a.base = self.a.base - [0.3, 0.1, 0.0]

    def test_pick_and_zoom(self):
        cam = Orbit()
        cam.arena(321, 201)
        frame = observe(self.a, 321, 201, view=cam.view(self.a), preview=True)
        point = pick(frame, 80, 100, 321, 201)
        self.assertAlmostEqual(point[2], 0, places=5)
        before = point - cam.view(self.a)[1]
        cam.zoom(self.a, 0.7, point)
        np.testing.assert_allclose(point - cam.view(self.a)[1], 0.7 * before, atol=1e-10)
        cam.pan(self.a, 55, 10, 321)
        self.assertFalse(cam.following)
        old = cam.target.copy()
        cam.move(self.a, {'i', 'l', 'u'}, 0.05)
        self.assertTrue((cam.target > old).all())
        cam.zoom(self.a, 1e-6)
        self.assertGreater(cam.distance, 0.0)

    def test_ray_enters_arena_at_low_angle(self):
        # Without the arena walls, a ray at z=0.001 is still outside the grid,
        # then enters at x=0.
        scene = Scene(self.a, False)
        scene.structure = np.zeros((1, 8)), np.empty((0, 19))
        d = np.array([[1.0, 0.0, -0.01]])
        d /= np.linalg.norm(d)
        hit = scene.trace([-0.5, 3.1, 0.0055], d)
        self.assertEqual(hit[3][0], 1)
        np.testing.assert_allclose(hit[1][0], [0.05, 3.1, 0], atol=1e-7)


if __name__ == '__main__':
    unittest.main()
