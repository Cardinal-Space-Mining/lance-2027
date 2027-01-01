"""The IMU against what the KSC 2026 recordings showed of it."""

import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from lunasim.ros.imu import GRAVITY_MPS2, RATE_HZ, TURN_SHAKING, VIBRATION, ImuModel

DT = 0.05


def readings(seconds, speeds, **options):
    imu = ImuModel(np.eye(3), np.zeros(3), np.random.default_rng(4), **options)
    samples = []
    for _ in range(round(seconds / DT)):
        samples += imu.update(np.eye(3), np.zeros(3), DT, speeds)
    return samples


class ImuTest(unittest.TestCase):
    def test_a_hundred_evenly_spaced_readings_a_second(self):
        samples = readings(1, (0, 0, 0))
        self.assertEqual(len(samples), RATE_HZ)
        np.testing.assert_allclose(np.diff([s.time_s for s in samples]), 1 / RATE_HZ)

    def test_shaking_grows_with_what_runs(self):
        still = np.array([s.linear_acceleration_mps2 for s in readings(20, (0, 0, 0))])
        self.assertLess(still.std(0).max(), 0.03)
        for k, speeds in enumerate(np.eye(3)):
            moving = np.array([s.linear_acceleration_mps2 for s in readings(60, speeds)])
            np.testing.assert_allclose(moving.std(0), VIBRATION[k], rtol=0.15)
        # It swings sideways at 10 Hz: half a swing is five readings.
        side = moving[:, 1] - moving[:, 1].mean()
        self.assertLess((side[:-5] * side[5:]).mean() / side.var(), -0.4)

    def test_heading_starts_anywhere_and_turns_are_right(self):
        turn = Rotation.from_euler('z', 30, degrees=True).as_matrix()
        imu = ImuModel(np.eye(3), np.zeros(3), np.random.default_rng(4))
        first = Rotation.from_quat(imu.update(np.eye(3), np.zeros(3), DT)[-1].orientation_xyzw)
        second = Rotation.from_quat(imu.update(turn, np.zeros(3), DT)[-1].orientation_xyzw)
        self.assertGreater(first.magnitude(), 0.05)
        self.assertAlmostEqual(np.degrees((first.inv() * second).magnitude()), 30, delta=0.2)

    def test_turn_rate_is_the_chassis_plus_shaking(self):
        turn = Rotation.from_euler('z', 0.05).as_matrix()
        imu = ImuModel(np.eye(3), np.zeros(3), np.random.default_rng(1), noisy=False)
        imu.update(np.eye(3), np.zeros(3), DT)
        np.testing.assert_allclose(
            imu.update(turn, np.zeros(3), DT)[-1].angular_velocity_radps, [0, 0, 1], atol=1e-9
        )
        still = np.array([s.angular_velocity_radps for s in readings(20, (0, 0, 0))])
        self.assertLess(still.std(0).max(), 0.0025)
        for k, speeds in enumerate(np.eye(3)):
            moving = np.array([s.angular_velocity_radps for s in readings(60, speeds)])
            np.testing.assert_allclose(moving.std(0), TURN_SHAKING[k], rtol=0.1)

    def test_clean_readings_are_exact(self):
        sample = readings(0.2, (1, 1, 1), noisy=False)[-1]
        np.testing.assert_allclose(sample.linear_acceleration_mps2, [0, 0, GRAVITY_MPS2])
        np.testing.assert_allclose(np.abs(sample.orientation_xyzw), [0, 0, 0, 1])


if __name__ == '__main__':
    unittest.main()
