"""Small synthetic regressions. No archive or ROS installation required."""

import io
import struct
import unittest
from types import SimpleNamespace

import numpy as np

from lunasim.sim.ground import X, Y
from lunasim.sim.motors import MotorBank
from sim.tools.calibration.ksc_2024 import tracks
from sim.tools.calibration.ksc_eval import simulated_profile


class MotorTests(unittest.TestCase):
    def test_independent_limits_and_stall(self):
        command = (100, 100, -1, 175, 135)
        low = MotorBank('r1', 0.5)
        high = MotorBank('r2', 0.5)
        load = (60, 0, 0, 0, 20)
        slow = low.step(command, 0.05, extra_load_a=load)
        fast = high.step(command, 0.05, extra_load_a=load)
        self.assertEqual(slow[0].velocity, 0)
        self.assertEqual(slow[0].current_a, 70)
        self.assertEqual(slow[4].current_a, 50)
        self.assertGreater(fast[0].velocity, 0)
        self.assertGreater(fast[4].velocity, 0)
        self.assertLess(fast[2].position, slow[2].position)
        self.assertEqual(slow[1].position, slow[1].velocity * 0.05)
        for sample, limit in zip(fast, high.limits):
            self.assertLessEqual(sample.current_a, limit)

    def test_fault_freezes_only_affected_encoder(self):
        bank = MotorBank('r1', 0.001)
        command = (-20, 20, -1, 0, 0)
        first = bank.step(command, 0.05)
        second = bank.step(command, 0.05, disabled=(True, False, False, False, False))
        self.assertLess(first[0].position, 0)
        self.assertEqual(first[2].position, 0)
        self.assertEqual(first[0].position, second[0].position)
        self.assertEqual(second[0].current_a, 0)
        self.assertGreater(second[1].position, first[1].position)
        self.assertEqual(second[2].velocity, 0)
        with self.assertRaises(ValueError):
            bank.step(command, 0)

    def test_legacy_log_timestamps_and_truncation(self):
        name = b'NT:/SmartDashboard/robot/TrackLeft/velocity'
        header = b'WPILOG' + struct.pack('<HI', 0x100, 0)
        start = (
            struct.pack('<BII', 0, 2, len(name))
            + name
            + struct.pack('<I', 6)
            + b'double'
            + bytes(4)
        )
        log = (
            header
            + bytes([0, 0, len(start), 1])
            + start
            + bytes([16, 2, 8, 0, 1])
            + struct.pack('<d', -15.0)
        )
        np.testing.assert_allclose(
            tracks(io.BytesIO(log))['TrackLeft/velocity'], [[0.000256, -15.0]]
        )
        with self.assertRaises(ValueError):
            tracks(io.BytesIO(log[:-1]))


class SurveyTests(unittest.TestCase):
    def test_rotated_trench_uses_initial_surface_and_actual_center(self):
        initial = X * 0.01
        delta = np.zeros_like(X)
        delta[(abs(X - 3) < 0.125) & (Y > 1.5) & (Y < 3.5)] = -0.022
        delta[(abs(abs(X - 3) - 0.325) < 0.05) & (Y > 1.5) & (Y < 3.5)] = -0.006
        arena = SimpleNamespace(
            z=initial + delta,
            initial=initial,
            pose=np.array([3.0, 3.0, 0]),
            hopper=0,
            rig=SimpleNamespace(load_l=0.0, airborne_m3=0.0),
            ladder=SimpleNamespace(volumes=np.zeros(2)),
        )
        stats = simulated_profile(arena, [3.0, 1.0])
        self.assertAlmostEqual(stats['sim_center_mm'], -22)
        self.assertAlmostEqual(stats['sim_tracks_mm'], -6)
        self.assertAlmostEqual(stats['sim_outer_mm'], 0)
        self.assertAlmostEqual(stats['raised_l'], 0)
        self.assertAlmostEqual(stats['lowered_l'], -stats['net_bulk_l'])
