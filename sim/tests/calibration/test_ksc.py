"""Small deterministic regressions independent of the competition recordings."""

import sys
import unittest
from pathlib import Path

import numpy as np

from lunasim.sim.chassis import shear_state

# The calibration scripts run as scripts and import each other by name.
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'tools' / 'calibration'))
from ksc_replay import actuate, thermal_faults  # noqa: E402
from ksc_score import odometry  # noqa: E402


class ReplayTest(unittest.TestCase):
    def test_loose_cover_under_each_belt(self):
        loads = np.array([[300.0, 0.0], [0.0, 300.0]])
        loose = np.array([[0.0, 1.0], [0.0, 1.0]])
        # Belts that packed the loose cover down stand on firm ground.
        surface, deep = shear_state(loose, loads)
        np.testing.assert_allclose(surface, [0, 1], atol=1e-6)
        np.testing.assert_allclose(deep, [0, 1], atol=1e-6)

    def test_temperature_shutdown_and_recovery(self):
        left = '/lance/track_left/faults'
        right = '/lance/track_right/faults'
        hot = 'faults=4, device_temp_fault=True, sticky_device_temp_fault=True'
        ok = 'faults=0, device_temp_fault=False, sticky_device_temp_fault=True'
        events = [(1.0, left, hot), (2.0, right, hot), (3.0, left, ok)]
        np.testing.assert_array_equal(
            thermal_faults(events, np.arange(4)), [[0, 0], [1, 0], [1, 1], [0, 1]]
        )

    def test_signed_drive_and_neutral(self):
        commands = np.zeros((2, 5))
        commands[0, :2] = [-20, 20]
        drive = actuate(commands, 0.1, 'r2', True)
        self.assertLess(drive[0, 0], 0)
        self.assertEqual(drive[0, 0], -drive[0, 1])
        np.testing.assert_array_equal(drive[1, :2], 0)

    def test_wrap_and_end_of_tick(self):
        ref = np.array([[0.0, 0.0, 0.0], [3.0, 4.0, np.pi - 0.01]])
        xy, yaw = odometry(ref, np.array([[3.0, 4.0, 0.01 - np.pi]]))
        np.testing.assert_allclose(xy, 0)
        np.testing.assert_allclose(yaw, np.degrees(0.02))

    def test_repeated_lidar_coverage(self):
        from pathlib import Path
        from tempfile import TemporaryDirectory

        from ksc_score import map_change

        with TemporaryDirectory() as folder:
            # Four samples in a square. A second square is observed only once.
            for t in [0, 60]:
                cells = np.array([0, 1, 8, 9] if t else [0, 1, 8, 9, 4, 5, 12, 13])
                np.savez(
                    Path(folder) / f'{t}.npz',
                    cell=cells,
                    size=8,
                    origin_xy=[0.1, 0.1],
                    cell_m=0.025,
                    z_mm=np.full(len(cells), 10 - t),
                    count=np.full(len(cells), 3),
                )
            frames = np.zeros((13, 20, 20))
            frames[-1] = -0.04
            result, first, last = map_change(
                Path(folder),
                dict(initial=np.zeros((40, 40)), delta=frames, R=np.eye(3), origin=np.zeros(3)),
            )
            np.testing.assert_allclose(result[:, 1, 1], [-60.0, -20.0])
            self.assertEqual(last[1, 1] - first[1, 1], 12)
            self.assertTrue(np.isnan(result[:, 1, 2]).all())
            self.assertEqual(np.isfinite(result).sum(), 2)
