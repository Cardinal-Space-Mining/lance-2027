"""The ROS bridge's model, without ROS: LiDAR, IMU, digging, determinism."""

import unittest

import numpy as np

from lunasim.ros import scans, talon
from lunasim.ros.session import CAMERA_ON_LIDAR, TICK_S, SimSession
from lunasim.sensors.scene import KSC
from lunasim.sim.arena import REFLECTOR_ID
from lunasim.sim.chassis import METRES_PER_MOTOR_REV
from lunasim.sim.hopper import BELT_DRIVE, LENGTH, PITCH, Hopper


def command(session, left_mps=0.0, right_mps=0.0, chain_rps=0.0, belt_rps=0.0, lift_v=0.0):
    receive = session.talons.receive
    receive(talon.TRACK_LEFT, talon.VELOCITY, left_mps / METRES_PER_MOTOR_REV)
    receive(talon.TRACK_RIGHT, talon.VELOCITY, right_mps / METRES_PER_MOTOR_REV)
    receive(talon.TRENCHER, talon.VELOCITY, chain_rps)
    receive(talon.HOPPER_BELT, talon.VELOCITY, belt_rps)
    receive(talon.HOPPER_ACT, talon.VOLTAGE, lift_v)
    session.talons.enabled = True


def drive_fixed_commands(seed=11, num_ticks=30):
    """Drive a session with fixed commands (LS-03, #4): the poses, as position
    and rotation matrix per tick, and the scans' distances. tests/gpu_test.py
    runs it on CUDA too."""
    session = SimSession(seed=seed, clean=False)
    poses, distances = [], []
    for i in range(num_ticks):
        ahead = 0.15 if i < 20 else 0.0
        aside = 0.1 if i % 10 < 5 else -0.06
        command(session, ahead - aside, ahead + aside)
        tick = session.step()
        poses.append(np.r_[tick.base_position_m, tick.base_rotation.ravel()])
        distances.append(tick.scan.range_mm.tobytes())
    return np.array(poses), distances


def points_of(scan):
    """In metres, of the beams that came back, in the sensor's frame."""
    directions = np.empty((scans.NUM_BEAMS, 3))
    directions[scans.CELLS] = KSC[:, 2:]
    hit = scan.range_mm > 0
    return directions[hit] * scan.range_mm[hit, None] / 1000


class HopperTest(unittest.TestCase):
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


class ScanTest(unittest.TestCase):
    def test_beams_fill_the_image_in_the_order_of_their_time(self):
        self.assertEqual(sorted(scans.CELLS), list(range(scans.NUM_BEAMS)))
        columns_late = KSC[:, 0] * scans.NUM_COLUMNS - scans.CELLS % scans.NUM_COLUMNS
        self.assertGreaterEqual(columns_late.min(), 0)
        self.assertLess(columns_late.max(), 1)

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
        scan = scans.as_image(sweep)
        cells = scans.CELLS[:2]
        np.testing.assert_array_equal(scan.flags[cells], [0, scans.REFLECTOR])
        # In the sensor's own counts.
        np.testing.assert_array_equal(scan.intensity[cells], [32767, 65535])
        np.testing.assert_array_equal(scan.range_mm[cells], [1000, 1000])
        self.assertEqual(np.count_nonzero(scan.range_mm), 2)

    def test_boards_are_seen_from_the_start(self):
        session = SimSession(seed=3, start=(1.0, 1.0, np.pi * 1.25), clean=True)
        scan = session.step().scan
        self.assertGreater(np.count_nonzero(scan.range_mm), 3000)
        self.assertGreaterEqual(np.count_nonzero(scan.flags & scans.REFLECTOR), 300)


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

    def test_the_imu_covers_the_sweep(self):
        """Perception asks the IMU for the turning from the first beam to the last (#77)."""
        session = SimSession(seed=7)
        imu_s = []
        for _ in range(4):
            before_s, tick = session.time_s, session.step()
            imu_s += [reading.time_s for reading in tick.imu]
            self.assertEqual(tick.sweep_start_s, before_s)
            self.assertAlmostEqual(imu_s[-1], tick.time_s)
        # The first sweep has no sample at its start, every other the last of the tick before.
        np.testing.assert_allclose(imu_s, 0.01 * np.arange(1, len(imu_s) + 1))

    def test_mining_and_offload(self):
        session = SimSession(seed=7, lidar=False, clean=True)
        command(session, 0.05, 0.05, chain_rps=175, lift_v=-16)
        for _ in range(240):
            tick = session.step()
        self.assertGreater(tick.hopper_kg, 5.0)
        self.assertGreater(tick.intake_liters, tick.hopper_kg / 1.8)
        held_kg = tick.hopper_kg
        command(session, lift_v=16)
        for _ in range(160):
            session.step()
        command(session, belt_rps=60)
        for _ in range(120):
            tick = session.step()
        self.assertLess(tick.hopper_kg, 0.01)
        self.assertAlmostEqual(tick.dumped_kg, held_kg, delta=0.01)

    def test_same_seed_and_commands_repeat_exactly(self):
        poses_a, scans_a = drive_fixed_commands()
        poses_b, scans_b = drive_fixed_commands()
        np.testing.assert_array_equal(poses_a, poses_b)
        self.assertEqual(scans_a, scans_b)


class CameraTest(unittest.TestCase):
    def test_pictures_match_the_lidar(self):
        """A LiDAR return, moved to the camera and projected, lies as deep as the
        picture has it there."""
        session = SimSession(seed=7, clean=True, camera_hz=10, camera_size=(160, 90))
        ticks = [session.step() for _ in range(4)]
        self.assertEqual([tick.picture is not None for tick in ticks], [False, True, False, True])
        tick = ticks[-1]
        position, rotation = CAMERA_ON_LIDAR
        seen = (points_of(tick.scan) - position) @ rotation
        seen = seen[seen[:, 2] > 0.3]
        pixels = seen @ tick.picture['K'].T
        col, row = np.rint(pixels[:, :2] / pixels[:, 2:]).astype(int).T
        inside = (col >= 0) & (col < 160) & (row >= 0) & (row < 90)
        self.assertGreater(inside.sum(), 300)
        depth = tick.picture['depth'][row[inside], col[inside]]
        self.assertLess(np.median(abs(depth - seen[inside, 2]) / seen[inside, 2]), 0.02)


if __name__ == '__main__':
    unittest.main()
