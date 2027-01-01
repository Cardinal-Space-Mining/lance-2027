"""The multiScan136's IMU, from the simulated chassis motion (LS-06, #6).

It sits in the LiDAR's housing, so it reads the motion of `lidar_link`, a
hundred times a second:

- specific force: the motion of the mount, which the 50 ms steps resolve, and
  the shaking they do not, by how fast the tracks, chain and belt run. Across
  the robot the sensor swings on its mount at about 10 Hz;
- attitude: the sensor's own estimate, whose heading starts anywhere and
  drifts slowly;
- turn rate: the chassis', with the sensor's shaking on top.

The figures are fitted to the KSC 2026 recordings (docs/calibration.md, The
multiScan136).
"""

from dataclasses import dataclass

import numpy as np
from scipy.spatial.transform import Rotation

from ..parameters import value
from ..sensors.shaking import strength

GRAVITY_MPS2 = 9.81
RATE_HZ = value('sensors', 'imu_rate_hz')
ACCEL_NOISE, ACCEL_BIAS = value('sensors', 'imu_at_rest')
TILT_WANDER, HEADING_DRIFT = value('sensors', 'imu_attitude')
VIBRATION = np.array(value('sensors', 'imu_vibration'))
SWAY_HZ, SWAY_KEPT = value('sensors', 'imu_sway')
TURN_NOISE, TURN_BIAS = value('sensors', 'imu_turn_at_rest')
TURN_SHAKING = np.array(value('sensors', 'imu_turn_shaking'))
WANDER_S = 60.0  # over which the tilt's error changes
JOLT_FREEDOM = 5  # Student's t: rare jolts of 5 standard deviations, as recorded
SWAY_SHARE = 0.9  # of the sideways shaking; the rest is unordered


@dataclass
class ImuReading:
    time_s: float
    angular_velocity_radps: np.ndarray  # lidar_link frame
    linear_acceleration_mps2: np.ndarray  # lidar_link frame, specific force
    orientation_xyzw: np.ndarray  # lidar_link in a level frame of its own


class Shaking:
    """What the drives do to the sensor between steps, in its own axes."""

    def __init__(self, rng):
        self.rng = rng
        self.swing = np.zeros(2)  # the last two of a unit resonance
        turn = np.cos(2 * np.pi * SWAY_HZ / RATE_HZ)
        self.memory = np.array([2 * SWAY_KEPT * turn, -(SWAY_KEPT**2)])
        a, b = self.memory
        self.drive = np.sqrt((1 + b) * ((1 - b) ** 2 - a**2) / (1 - b))

    def sample(self, speeds):
        """One reading's worth. speeds are the tracks', chain's and belt's, as
        shares of full speed."""
        size = strength(speeds, VIBRATION)
        jolts = self.rng.standard_t(JOLT_FREEDOM, 4) * np.sqrt(1 - 2 / JOLT_FREEDOM)
        self.swing = np.array([self.memory @ self.swing + self.drive * jolts[3], self.swing[0]])
        sideways = np.sqrt(SWAY_SHARE) * self.swing[0] + np.sqrt(1 - SWAY_SHARE) * jolts[1]
        return size * [jolts[0], sideways, jolts[2]]


class ImuModel:
    def __init__(self, mount_rotation, mount_position_m, rng, noisy=True):
        self.mount_rotation = np.asarray(mount_rotation)
        self.mount_position_m = np.asarray(mount_position_m)
        self.rng = rng
        self.noisy = noisy
        self.accel_bias = rng.normal(0, ACCEL_BIAS, 3)
        self.turn_bias = rng.normal(0, TURN_BIAS, 3)
        self.shaking = Shaking(rng)
        self.heading_error = rng.uniform(-np.pi, np.pi) if noisy else 0.0
        self.heading_drift = rng.normal(0, HEADING_DRIFT) / 60
        self.tilt_error = rng.normal(0, TILT_WANDER, 2)
        self.positions_m = []
        self.rotation = None  # the sensor's at the end of the last step
        self.acceleration = np.zeros(3)
        self.time_s = 0.0

    def update(self, body_rotation, body_position_m, dt, speeds=(0.0, 0.0, 0.0)):
        """The readings of a physics step of length dt, oldest first."""
        rotation = body_rotation @ self.mount_rotation
        previous = rotation if self.rotation is None else self.rotation
        before, after = self.acceleration, self.accelerate(body_rotation, body_position_m, dt)
        turned = Rotation.from_matrix(previous.T @ rotation).as_rotvec()
        count = max(1, round(RATE_HZ * dt))
        parts = np.arange(1, count + 1) / count
        sensors = previous @ Rotation.from_rotvec(parts[:, None] * turned).as_matrix()
        forces, errors, rates = [], [], []
        for part, sensor in zip(parts, sensors, strict=True):
            force = sensor.T @ (before + part * (after - before) + [0.0, 0.0, GRAVITY_MPS2])
            if self.noisy:
                force = force + self.accel_bias + self.rng.normal(0, ACCEL_NOISE, 3)
                force = force + self.shaking.sample(np.asarray(speeds, float))
                errors.append(self.attitude_error())
            forces.append(force)
            rates.append(turned / dt + (self.turn_error(speeds) if self.noisy else 0.0))
        if self.noisy:
            sensors = self.estimated(sensors, np.array(errors))
        attitudes = Rotation.from_matrix(sensors).as_quat()
        times = self.time_s + parts * dt
        self.rotation = rotation
        self.time_s += dt
        return [
            ImuReading(float(time_s), rate, force, attitude)
            for time_s, rate, force, attitude in zip(times, rates, forces, attitudes, strict=True)
        ]

    def accelerate(self, body_rotation, body_position_m, dt):
        """The mount's acceleration, from its position at the last three steps."""
        position = body_position_m + body_rotation @ self.mount_position_m
        self.positions_m = (self.positions_m + [position])[-3:]
        if len(self.positions_m) == 3:
            oldest, middle, newest = self.positions_m
            self.acceleration = (newest - 2 * middle + oldest) / dt**2
        return self.acceleration

    def turn_error(self, speeds):
        """Of the turn rate about the sensor's axes at the next reading (rad/s)."""
        shaking = strength(np.asarray(speeds, float), TURN_SHAKING)
        return self.turn_bias + self.rng.normal(0, np.hypot(TURN_NOISE, shaking))

    def attitude_error(self):
        """Of the sensor's own estimate at the next reading: tilt about x and y,
        and heading (rad)."""
        step_s = 1 / RATE_HZ
        fade = np.exp(-step_s / WANDER_S)
        self.tilt_error = fade * self.tilt_error + self.rng.normal(
            0, TILT_WANDER * np.sqrt(1 - fade**2), 2
        )
        self.heading_error += self.heading_drift * step_s
        return *self.tilt_error, self.heading_error

    @staticmethod
    def estimated(sensors, errors):
        """The attitudes with the errors of the sensor's own estimate."""
        tilt = Rotation.from_rotvec(errors * [1, 1, 0]).as_matrix()
        return Rotation.from_rotvec(errors * [0, 0, 1]).as_matrix() @ tilt @ sensors
