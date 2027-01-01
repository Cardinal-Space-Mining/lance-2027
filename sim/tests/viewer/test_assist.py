"""Encoder-driven assisted teleop, with the same controls as the live window."""

import unittest
from types import SimpleNamespace
from unittest.mock import Mock

from lunasim.sim.arena import Arena
from lunasim.sim.chassis import METRES_PER_MOTOR_REV
from lunasim.sim.mechanism import Tools
from lunasim.viewer import gamepad
from lunasim.viewer.assist import CAPACITY_L, UNLOAD, Assist
from lunasim.viewer.controls import ManualInput


class AssistTests(unittest.TestCase):
    def setUp(self):
        self.control = Assist()
        self.a = SimpleNamespace(
            rig=SimpleNamespace(position=0.5, belt=0.0, chain_speed=0.829),
            ladder=SimpleNamespace(load=SimpleNamespace(stalled=False)),
            cut_depth=0.07683,
        )

    def sample(self, **adjust):
        return self.control.sample(self.a, 0.05, **adjust)

    def test_adjust_mining_and_soft_cancel(self):
        c = self.control
        c.toggle(True)
        self.assertEqual(self.sample()[2], Tools(-1, 175, 0))
        self.a.rig.position = 0.3
        self.assertEqual(self.sample()[2], Tools(-0.7, 175, 0))
        self.a.rig.position = 0.1
        self.assertEqual(self.sample()[2], Tools(0, 175, 0))
        left, right, tools, _ = self.sample(forward=-0.5, height=-1, right=0.25, left=1)
        self.assertEqual(left, right)
        self.assertAlmostEqual(left, 10 * METRES_PER_MOTOR_REV)
        self.assertEqual(tools, Tools(-0.7, 131.25, 0))
        c.limit_fill = False
        self.a.rig.chain_speed = 0.1
        self.assertLess(self.sample()[0], 10 * METRES_PER_MOTOR_REV)
        self.assertEqual(self.sample(height=1, forward=1, left=0.5)[2], Tools(1, 175, 5))
        self.assertAlmostEqual(self.sample(forward=1)[0], 20 * METRES_PER_MOTOR_REV)
        c.toggle(True)
        self.assertEqual(self.sample()[2], Tools(0.8, 175, 0))
        self.a.rig.position = 0.47
        self.assertEqual(self.sample()[2], Tools())
        self.assertFalse(c.phase)

    def test_long_strip_increments_before_extraction(self):
        self.a.rig.position = 0.1
        c = self.control
        c.toggle(True)
        c.collection.low = -0.6
        c.collection.liters = 39.0
        self.assertEqual(self.sample()[2].belt_rps, 0.0)
        c.collection.liters = 45.0
        self.assertGreater(self.sample()[2].belt_rps, 0.0)
        self.a.rig.belt = 0.076
        self.assertEqual(self.sample()[2].belt_rps, 0.0)
        c.collection.liters = 47.0
        self.assertEqual(self.sample()[2].belt_rps, 0.0)
        for _ in range(20):
            last = self.sample()
        self.assertGreater(last[2].belt_rps, 0.0)

    def test_full_and_stall_extract(self):
        self.a.rig.position = 0.1
        self.control.toggle(True)
        self.control.collection.liters = CAPACITY_L
        self.sample()
        self.assertEqual(self.control.phase, 'Extracting')
        self.control = Assist()
        self.control.toggle(True)
        self.a.ladder.load.stalled = True
        for _ in range(9):
            self.sample()
        self.assertEqual(self.control.phase, 'Mining')
        self.sample()
        self.assertEqual(self.control.phase, 'Extracting')

    def test_offload_travel_and_return(self):
        c = self.control
        c.toggle(False)
        c.collection.liters = 20
        left, right, tools, _ = self.sample(forward=-0.5)
        self.assertAlmostEqual(left, -15 * METRES_PER_MOTOR_REV)
        self.assertEqual(left, right)
        self.assertEqual(tools, Tools(1))
        self.a.rig.position = 0.90
        self.assertEqual(self.sample()[2], Tools(0, 0, 135))
        self.a.rig.belt = UNLOAD
        self.assertEqual(self.sample()[2], Tools(-1))
        self.a.rig.position = 0.47
        self.sample()
        self.assertFalse(c.phase)

    def test_real_cycle_and_encoder_feedback(self):
        a = Arena(11, 0, [])
        control = self.control
        control.toggle(True)
        for _ in range(110):
            a.step(*control.sample(a, 0.05))
            control.collection.observe(a)
        self.assertGreater(a.hopper, 0)
        self.assertGreater(control.collection.liters, 0)
        control.toggle(True)
        for mine in (True, False):
            if not mine:
                control.toggle(False)
            for _ in range(220):
                a.step(*control.sample(a, 0.05))
                control.collection.observe(a)
                if not control.phase:
                    break
            self.assertFalse(control.phase)
        self.assertAlmostEqual(a.rig.position, 0.47, delta=0.01)
        self.assertAlmostEqual(a.hopper, 0)
        self.assertAlmostEqual(a.mass(), a.original_mass, places=7)

    def test_pausing_while_adjusting(self):
        pad = Mock(connected=True, axes=[0.0] * 8, buttons=[0] * 11, was_active=True)
        sim = Mock(controls=ManualInput(), manual=True, paused=True)
        pad.take.side_effect = lambda key: key == gamepad.LSTICK
        pad.touched.return_value = True
        gamepad.apply(sim, pad, 0.05)
        sim.pause.assert_called_once()
        pad.take.side_effect = lambda key: False
        gamepad.apply(sim, pad, 0.05)
        sim.drive.assert_not_called()
        pad.touched.return_value = False
        gamepad.apply(sim, pad, 0.05)
        pad.touched.return_value = True
        gamepad.apply(sim, pad, 0.05)
        sim.drive.assert_called_once()

    def test_dpad_and_assist_buttons(self):
        pad = Mock(connected=True, axes=[0.0] * 8, buttons=[0] * 11, fill_combo=False)
        pad.touched.return_value = False
        sim = Mock(controls=ManualInput())
        pad.take.side_effect = lambda key: key == gamepad.BACK
        pad.axes[gamepad.RX] = 1.0
        gamepad.apply(sim, pad, 0.05)
        self.assertEqual(sim.controls.assist.phase, 'Plunging')
        sim.turn_view.assert_not_called()
        pad.take.side_effect = lambda key: False
        pad.axes[gamepad.DPAD_X] = -1
        gamepad.apply(sim, pad, 0.05)
        sim.turn_view.assert_called_once()
        pad.buttons[gamepad.LB] = 1
        for _ in range(2):
            gamepad.apply(sim, pad, 0.05)
        self.assertFalse(sim.controls.assist.limit_fill)
        sim.turn_view.assert_called_once()
        pad.buttons[gamepad.A] = 1
        gamepad.apply(sim, pad, 0.05)
        self.assertFalse(sim.controls.assist.phase)
        pad.buttons[gamepad.A] = 0
        pad.take.side_effect = lambda key: key == gamepad.START
        gamepad.apply(sim, pad, 0.05)
        self.assertEqual(sim.controls.assist.phase, 'Lifting')
        sim.pause.assert_not_called()
