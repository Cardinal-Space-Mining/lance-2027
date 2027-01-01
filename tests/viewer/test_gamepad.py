"""Controller driving, fed with fake Linux joystick events through a pipe."""

import os
import time
import unittest

import numpy as np

from lunasim.sim.arena import Arena
from lunasim.viewer import gamepad
from lunasim.viewer.gamepad import AXIS, BUTTON, EVENT, INIT, Gamepad


class FakePad(Gamepad):
    def __init__(self):
        self.read_fd, self.write_fd = os.pipe()
        self.opened = False
        super().__init__('/nonexistent/js*')

    def _open(self):
        if self.opened:
            time.sleep(10)
            return None, None
        self.opened = True
        return self.read_fd, 'Fake Xbox pad'

    def send(self, kind, number, value):
        os.write(self.write_fd, EVENT.pack(0, value, kind, number))
        time.sleep(0.05)


class GamepadTests(unittest.TestCase):
    def setUp(self):
        self.pad = FakePad()
        for _ in range(40):
            if self.pad.connected:
                break
            time.sleep(0.01)
        # The kernel reports the resting state first, flagged INIT.
        for axis in range(8):
            rest = -32767 if axis in (gamepad.LT, gamepad.RT) else 0
            self.pad.send(AXIS | INIT, axis, rest)
        self.a = Arena(4, 0, [])

    def tick(self):
        return self.a.step(*self.pad.sample(self.a.chassis))

    def test_drive_turn_and_brake(self):
        pad = self.pad
        self.assertTrue(pad.connected)
        self.assertFalse(pad.touched())
        pad.send(AXIS, gamepad.LY, -32767)  # stick fully up
        left, right, cut, dump = pad.sample(self.a.chassis)
        self.assertAlmostEqual(left, right)
        self.assertAlmostEqual(left, 0.7 * 125 * gamepad.METRES_PER_MOTOR_REV)
        x = self.a.pose[0]
        for _ in range(10):
            self.tick()
        self.assertGreater(self.a.pose[0], x)
        pad.send(AXIS, gamepad.LY, 0)
        pad.send(AXIS, gamepad.LX, 32767)  # stick right: turn right
        left, right, _, _ = pad.sample(self.a.chassis)
        self.assertGreater(left, 0)
        self.assertLess(right, 0)
        pad.send(AXIS, gamepad.LX, 0)  # released: brakes
        self.tick()
        stop = self.a.pose.copy()
        self.tick()
        np.testing.assert_array_equal(stop, self.a.pose)

    def test_speed_buttons_dig_dump_disable(self):
        pad = self.pad
        pad.send(BUTTON, gamepad.B, 1)
        pad.send(BUTTON, gamepad.B, 0)
        pad.send(AXIS, gamepad.LY, -32767)
        left, _, _, _ = pad.sample(self.a.chassis)
        self.assertAlmostEqual(left, 0.3 * 125 * gamepad.METRES_PER_MOTOR_REV)
        pad.send(AXIS, gamepad.RT, 0)
        self.assertEqual(pad.sample(self.a.chassis)[2].trencher_rps, 87.5)
        pad.send(AXIS, gamepad.RT, 32767)  # right trigger fully in
        left, _, cut, _ = pad.sample(self.a.chassis)
        self.assertEqual(cut.trencher_rps, 175)
        self.assertAlmostEqual(left, 0.3 * 125 * gamepad.METRES_PER_MOTOR_REV)
        pad.send(AXIS, gamepad.LT, 32767)
        pad.send(AXIS, gamepad.RY, -32767)
        pad.send(BUTTON, gamepad.LB, 1)
        pad.send(BUTTON, gamepad.RB, 1)
        self.assertEqual(pad.sample(self.a.chassis)[2], gamepad.Tools(1, -175, -135))
        pad.send(BUTTON, gamepad.A, 1)  # disable wins over everything
        self.assertEqual(pad.sample(self.a.chassis), (0.0, 0.0, gamepad.Tools(), False))

    def test_unplug_stops(self):
        self.pad.send(AXIS, gamepad.LY, -32767)
        os.close(self.pad.write_fd)  # end of stream = unplugged
        time.sleep(0.1)
        self.assertFalse(self.pad.connected)
        self.assertFalse(self.pad.touched())


if __name__ == '__main__':
    unittest.main()
