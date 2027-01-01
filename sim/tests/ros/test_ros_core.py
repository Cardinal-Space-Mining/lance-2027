"""The ROS bridge's model, without ROS: actuation, LiDAR layout, IMU, determinism."""

import unittest

import numpy as np

from lunasim.ros import lidar_layout, robot_interface
from lunasim.ros.actuation import Commands, LanceActuation
from lunasim.ros.session import CAMERA_ON_LIDAR, TICK_S, SimSession
from lunasim.sensors.scene import KSC
from lunasim.sim.arena import REFLECTOR_ID
from lunasim.sim.hopper import BELT_DRIVE, LENGTH, PITCH, Hopper

# multiscan_spec.hpp ELEVATION_LUT, by dense layer.
ELEVATION_LUT_RAD = (
    -0.390975,
    -0.303366,
    -0.218469,
    -0.132131,
    -0.048453,
    0.034470,
    0.117062,
    0.219243,
    0.294787,
    0.375273,
    0.458180,
    0.544040,
    0.634508,
    0.731123,
)


def drive_fixed_commands(seed=11, num_ticks=30):
    """Drive a session with fixed commands (LS-03, #4): the poses, as position
    and rotation matrix per tick, and the raw LiDAR clouds. tests/gpu_test.py
    runs it on CUDA too."""
    session = SimSession(seed=seed, clean=False)
    poses, clouds = [], []
    for i in range(num_ticks):
        session.commands.linear_mps = 0.15 if i < 20 else 0.0
        session.commands.angular_radps = 0.3 if i % 10 < 5 else -0.2
        tick = session.step()
        poses.append(np.r_[tick.base_position_m, tick.base_rotation.ravel()])
        clouds.append(tick.lidar_points.tobytes())
    return np.array(poses), clouds


def codec_projection(points):
    """What net_adapter's MS136 codec rebuilds from layer, index and range
    (ms136::redux::projectPoint), in metres, after its mm quantization."""
    dense_layer = np.array(lidar_layout.DENSE_LAYER_IDX_LUT)[points['layer']]
    phi = np.array(ELEVATION_LUT_RAD)[dense_layer]
    theta = np.array(lidar_layout.AZIMUTH_OFFSET_LUT_RAD)[dense_layer] + points['index'] * (
        2 * np.pi / lidar_layout.POINTS_PER_LR_LAYER
    )
    range_m = np.floor(points['range'] * 1000 + 0.5) / 1000
    return (
        np.c_[np.cos(phi) * np.cos(theta), np.cos(phi) * np.sin(theta), np.sin(phi)]
        * range_m[:, None]
    )


class ActuationTest(unittest.TestCase):
    def test_twist_to_belts(self):
        inputs = LanceActuation().prepare(Commands(linear_mps=0.2, angular_radps=0.5), TICK_S)
        self.assertAlmostEqual(inputs.left_mps, 0.2 - 0.5 * 0.316)
        self.assertAlmostEqual(inputs.right_mps, 0.2 + 0.5 * 0.316)

    def test_cutter_depth_follows_joint_and_trencher(self):
        actuation = LanceActuation()
        # motor_sim's start position (0.75) holds the cutter above the soil.
        self.assertEqual(actuation.cut_depth(trencher_rps=20.0), 0.0)
        for _ in range(200):  # drive the joint to its lowest angle
            actuation.prepare(Commands(hopper_joint_radps=0.5), TICK_S)
        self.assertAlmostEqual(actuation.hopper_joint_rad, robot_interface.MAX_JOINT_ANGLE_RAD)
        self.assertEqual(actuation.hopper_joint_radps, 0.0)
        self.assertAlmostEqual(
            actuation.cut_depth(trencher_rps=20.0), robot_interface.MINING_MAX_DEPTH_M
        )
        self.assertEqual(actuation.cut_depth(trencher_rps=0.5), 0.0)  # inside the dead zone

    def test_conveyor_discharges_after_one_belt_length(self):
        h = Hopper()
        h.kg[0] = 1.0
        h.volume[0] = 1 / 1450
        travel = 30 * BELT_DRIVE * TICK_S
        for _ in range(int((LENGTH - PITCH) / travel)):
            self.assertEqual(h.drive(30, TICK_S)[0], 0.0)
        self.assertGreater(h.drive(30, TICK_S)[0], 0.0)
        for _ in range(50):
            h.drive(30, TICK_S)
        self.assertAlmostEqual(h.discharged_kg, 1.0)

    def test_assisted_cut_follows_lances_depth_fit(self):
        # lance dynamics.hpp: 0.1108 m - 0.3397 m per unit position.
        actuation = LanceActuation()
        angle = robot_interface.actuator_to_joint_angle(0.10)
        steps = 60
        commands = Commands(
            hopper_joint_radps=(angle - actuation.hopper_joint_rad) / (steps * TICK_S),
            trencher_rps=175.0,
        )
        for _ in range(steps):
            inputs = actuation.prepare(commands, TICK_S)
        self.assertAlmostEqual(inputs.cut_depth_m, 0.0768, delta=0.001)
        self.assertEqual(robot_interface.actuator_to_mining_depth(0.33), 0.0)

    def test_ksc_run_two_full_load(self):
        # Each of the five complete offload commands ran for 3.35 s at 135 rps.
        h = Hopper()
        h.preload(37.7)
        for _ in range(round(3.35 / TICK_S)):
            h.drive(135, TICK_S)
        self.assertAlmostEqual(h.discharged_kg, 37.7)
        held = h.kg.sum()
        self.assertAlmostEqual(held + h.discharged_kg, 37.7)
        for speed in [0.0] + [-135.0] * 100:
            self.assertEqual(h.drive(speed, TICK_S)[0], 0)
        self.assertAlmostEqual(h.kg.sum(), held)


class LidarLayoutTest(unittest.TestCase):
    def test_ksc_beams_fill_the_dense_grid(self):
        indices = lidar_layout.beam_indices(KSC)
        cells = KSC[:, 1].astype(int) * 1000 + indices
        self.assertEqual(len(np.unique(cells)), len(KSC))
        self.assertTrue(np.all(indices < lidar_layout.POINTS_PER_LR_LAYER))

    def test_point_layout_matches_driver(self):
        self.assertEqual(lidar_layout.POINT_DTYPE.itemsize, 52)
        self.assertEqual(
            [lidar_layout.POINT_DTYPE.fields[name][1] for name in lidar_layout.FIELD_NAMES],
            list(range(0, 52, 4)),
        )

    def test_bridge_has_one_pair_of_boards_with_or_without_scoring(self):
        for scenario in ('crossing.json', 'ksc27.json'):
            with self.subTest(scenario=scenario):
                session = SimSession(scenario=scenario)
                boards = [solid for solid in session.arena.geom.solids if solid[-1] == REFLECTOR_ID]
                self.assertEqual(len(boards), 2)

    def test_reflectivity_comes_from_material(self):
        # The same coordinates can belong to a wall or a board.
        sweep = dict(
            beam=np.array([0, 1]),
            pts_mm=np.array([[1000, 0, 0], [1000, 0, 0]]),
            intensity=np.array([0.5, 0.5]),
            reflective=np.array([False, True]),
        )
        points = lidar_layout.pack_sweep(sweep, KSC, lidar_layout.beam_indices(KSC), 0)
        np.testing.assert_array_equal(points['reflective'], [0, 1])
        # In the sensor's own counts.
        np.testing.assert_array_equal(points['intensity'], [32767, 65535])

    def test_codec_round_trip_and_fiducials(self):
        session = SimSession(seed=3, start=(1.0, 1.0, np.pi * 1.25), clean=True)
        points = session.step().lidar_points
        self.assertGreater(len(points), 3000)
        xyz = np.c_[points['x'], points['y'], points['z']]
        error_m = np.linalg.norm(codec_projection(points) - xyz, axis=1)
        self.assertLess(error_m.max(), 0.003)
        # LANCE's detector requires at least 300 samples before plane fitting.
        self.assertGreaterEqual(points['reflective'].sum(), 300)
        times_us = lidar_layout.point_times_us(points)
        self.assertTrue(np.all(times_us <= lidar_layout.SWEEP_DURATION_US))


class SessionTest(unittest.TestCase):
    def test_imu_at_rest_reads_gravity(self):
        session = SimSession(seed=7, lidar=False, clean=True)
        for _ in range(120):  # the belts settle into the soil for ~5 s after spawn
            reading = session.step().imu[-1]
        self.assertAlmostEqual(np.linalg.norm(reading.linear_acceleration_mps2), 9.81, delta=0.05)
        self.assertLess(np.abs(reading.angular_velocity_radps).max(), 0.01)
        # The mount pitches the sensor 20 degrees and flips it, so gravity is
        # not along its z axis.
        self.assertLess(abs(reading.linear_acceleration_mps2[2]), 9.5)

    def test_a_sweep_starts_at_its_stamp_and_the_imu_covers_it(self):
        """As the driver has it: the scan goes by its first beam, and perception asks the IMU
        for the turning from there to the last one (#77)."""
        session = SimSession(seed=7)
        imu_s = []
        for _ in range(4):
            before_s, tick = session.time_s, session.step()
            imu_s += [reading.time_s for reading in tick.imu]
            times_us = lidar_layout.point_times_us(tick.lidar_points)
            start_us = round(tick.sweep_start_s * 1e6)
            self.assertEqual(tick.sweep_start_s, before_s)
            # The first beams may have no return.
            self.assertLessEqual(start_us, times_us.min())
            self.assertLess(times_us.min() - start_us, 1000)
            self.assertLessEqual(times_us.max(), round(tick.time_s * 1e6))
            self.assertGreaterEqual(round(imu_s[-1] * 1e6), times_us.max())
        # The first sweep has no sample at its start, every other the last of the tick before.
        np.testing.assert_allclose(imu_s, 0.01 * np.arange(1, len(imu_s) + 1))

    def test_mining_and_offload(self):
        session = SimSession(seed=7, lidar=False, clean=True)
        commands = session.commands
        commands.hopper_joint_radps = 0.5  # lower the cutter
        commands.trencher_rps = 175.0
        commands.linear_mps = 0.05
        for _ in range(240):
            tick = session.step()
        self.assertGreater(tick.hopper_kg, 5.0)
        self.assertGreater(tick.intake_liters, tick.hopper_kg / 1.8)
        commands.trencher_rps = commands.linear_mps = 0.0
        commands.hopper_joint_radps = -0.5
        commands.hopper_belt_rps = 60.0
        held_kg = tick.hopper_kg
        for _ in range(200):
            tick = session.step()
        self.assertLess(tick.hopper_kg, 0.01)
        self.assertAlmostEqual(tick.dumped_kg, held_kg, delta=0.01)

    def test_same_seed_and_commands_repeat_exactly(self):
        poses_a, clouds_a = drive_fixed_commands()
        poses_b, clouds_b = drive_fixed_commands()
        np.testing.assert_array_equal(poses_a, poses_b)
        self.assertEqual(clouds_a, clouds_b)


class CameraTest(unittest.TestCase):
    def test_pictures_match_the_lidar(self):
        """A LiDAR return, moved to the camera and projected, lies as deep as the
        picture has it there."""
        session = SimSession(seed=7, clean=True, camera_hz=10, camera_size=(160, 90))
        ticks = [session.step() for _ in range(4)]
        self.assertEqual([tick.picture is not None for tick in ticks], [False, True, False, True])
        tick = ticks[-1]
        points = np.stack([tick.lidar_points[axis] for axis in 'xyz'], axis=1)
        position, rotation = CAMERA_ON_LIDAR
        seen = (points - position) @ rotation
        seen = seen[seen[:, 2] > 0.3]
        pixels = seen @ tick.picture['K'].T
        col, row = np.rint(pixels[:, :2] / pixels[:, 2:]).astype(int).T
        inside = (col >= 0) & (col < 160) & (row >= 0) & (row < 90)
        self.assertGreater(inside.sum(), 300)
        depth = tick.picture['depth'][row[inside], col[inside]]
        self.assertLess(np.median(abs(depth - seen[inside, 2]) / seen[inside, 2]), 0.02)


if __name__ == '__main__':
    unittest.main()
