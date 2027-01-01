"""ROS 2 bridge: LunaSIM behind csm-sim's topic contract (LS-01, #2; LS-03, #4).

With --motors talon the bridge also stands in for phoenix-driver and lance's
`motor_sim`: lance commands the five motors and reads their status and faults
on the robot's own topics (talon.py):

    subscribes  /lance/<motor>/ctrl, /lance/watchdog_status
    publishes   /lance/<motor>/info (20 Hz), /lance/<motor>/faults (4 Hz)

With --motors gazebo, the default, lance's `motor_sim` (preset
`lance2_gz_sim`) runs its own unloaded motors and drives LunaSIM through the
topics the Gazebo stack used:

    publishes   /clock, /multiscan/lidar_scan, /multiscan/imu,
                /left_track_odom, /right_track_odom, /gz_joint_states,
                /tf (gz_map -> gz_base_link, ground truth), /tf_static (gz_map -> map),
                /gz_trencher_load_nm, /gz_trencher_current_a, /gz_trencher_stalled,
                /gz_trencher_dug_volume, /gz_hopper_mass, /gz_hopper_dumped_mass,
                with --camera also /camera/image_raw and /camera/camera_info,
                /sim/truth/... (1 Hz): what the run scored and hit, for judging it
    subscribes  /cmd_vel, /trencher_vel, /hopper_belt_vel, /dump_cmd_vel

Differences from Gazebo, on purpose:

- /multiscan/lidar_scan is the driver's 52-byte layout (lidar_layout.py), not
  Gazebo's x, y, z, reflective, so net_adapter must use its normal MS136 scan
  adapter rather than the sim one (LS-04, lance-2026#94);
- /gz_joint_states is published under that name directly, so no remapping.

Pacing (--mode), one tick being 50 ms of physics and one LiDAR sweep:

- realtime: sim time follows the wall clock (--rate scales it);
- max: as fast as the host allows;
- lockstep: after each tick, wait for one message on --lockstep-topic (for
  example perception's output) so a run does not depend on host load.

/clock advances in --clock-substeps steps within each tick, so sim-time timers
in lance run evenly. Commands that arrive during a tick apply to the next one.

Run with ROS sourced: `lunasim bridge --help`.
"""

import argparse
import array
import json
import math
import sys
import time
from pathlib import Path

import numpy as np
import rclpy
from builtin_interfaces.msg import Time
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image, Imu, JointState, PointCloud2, PointField
from std_msgs.msg import Bool, Float64, Int32, String
from tf2_msgs.msg import TFMessage

from ..gpu import cuda_backend
from ..output.run_folder import SNAPSHOT_S, RunFolder
from ..sensors import lidar_errors
from ..sim import battery, boards, clogging, stones
from ..terrain import layout
from . import lidar_layout, robot_interface, talon
from .session import CAMERA_ON_LIDAR, TICK_S, SimSession

GZ_MAP_FRAME = 'gz_map'
GZ_BASE_FRAME = 'gz_base_link'
MAP_FRAME = 'map'
LIDAR_FRAME = 'lidar_link'
CAMERA_FRAME = 'camera_optical_frame'  # x right, y down, z forward
ROBOT_NAMESPACE = '/lance'
TRUTH_TICKS = round(1 / TICK_S)  # between messages on /sim/truth, 1 Hz
FAULT_TICKS = 5  # between fault messages, 4 Hz as phoenix-driver's

POINT_FIELDS = [
    PointField(
        name=name,
        offset=lidar_layout.POINT_DTYPE.fields[name][1],
        datatype=PointField.UINT32
        if lidar_layout.POINT_DTYPE.fields[name][0].kind == 'u'
        else PointField.FLOAT32,
        count=1,
    )
    for name in lidar_layout.FIELD_NAMES
]


def stamp(time_s):
    nanoseconds = round(time_s * 1e9)
    return Time(sec=nanoseconds // 1_000_000_000, nanosec=nanoseconds % 1_000_000_000)


def float64(value):
    return Float64(data=float(value))


def set_transform(message, position, matrix):
    x, y, z, w = map(float, Rotation.from_matrix(matrix).as_quat())
    message.translation.x, message.translation.y, message.translation.z = map(float, position)
    message.rotation.x, message.rotation.y, message.rotation.z = x, y, z
    message.rotation.w = w


class TalonTopics:
    """The motors' topics as phoenix-driver has them, for a talon.TalonBank."""

    def __init__(self, node, bank):
        # From the workspace: only --motors talon needs it.
        from phoenix_ros_driver.msg import TalonCtrl, TalonFaults, TalonInfo

        self.Info, self.Faults = TalonInfo, TalonFaults
        self.bank = bank
        self.fed_until = 0.0  # on the wall clock, as the watchdog is
        self.num_ticks = 0
        newest = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.info_pubs, self.fault_pubs = {}, {}
        for name in talon.MOTORS:
            topic = f'{ROBOT_NAMESPACE}/{name}'
            node.create_subscription(TalonCtrl, topic + '/ctrl', self.receiver(name), newest)
            self.info_pubs[name] = node.create_publisher(
                TalonInfo, topic + '/info', qos_profile_sensor_data
            )
            self.fault_pubs[name] = node.create_publisher(
                TalonFaults, topic + '/faults', qos_profile_sensor_data
            )
        node.create_subscription(
            Int32, ROBOT_NAMESPACE + '/watchdog_status', self.on_watchdog, qos_profile_sensor_data
        )

    def receiver(self, name):
        return lambda message: self.bank.receive(name, message.mode, message.value)

    def on_watchdog(self, message):
        """The robot may move for this long: thousandths of a millisecond,
        negative when autonomous; under a millisecond disables it."""
        feed_ms = abs(math.trunc(message.data / 1000))
        self.fed_until = time.monotonic() + feed_ms / 1000 if feed_ms else 0.0

    def check_enabled(self):
        self.bank.enabled = time.monotonic() < self.fed_until

    def publish(self, reports, header_stamp):
        for name, report in reports.items():
            self.info_pubs[name].publish(self.info(report, header_stamp))
            if self.num_ticks % FAULT_TICKS == 0:
                self.fault_pubs[name].publish(self.faults(report, header_stamp))
        self.num_ticks += 1

    def info(self, report, header_stamp):
        message = self.Info()
        message.header.stamp = header_stamp
        for field in message.get_fields_and_field_types():
            if field != 'header':
                setattr(message, field, type(getattr(message, field))(getattr(report, field)))
        return message

    def faults(self, report, header_stamp):
        message = self.Faults()
        message.header.stamp = header_stamp
        for prefix, bits in (('', report.faults), ('sticky_', report.sticky_faults)):
            setattr(message, prefix + 'faults', bits)
            setattr(message, prefix + 'device_temp_fault', bool(bits & talon.DEVICE_TEMP))
            setattr(message, prefix + 'stator_current_limit_fault', bool(bits & talon.STATOR_LIMIT))
        return message


class LunaSimBridge(Node):
    def __init__(self, session, options):
        super().__init__('lunasim_bridge')
        self.session = session
        self.options = options
        self.lockstep_count = 0
        self.create_publishers()
        self.create_subscriptions()
        self.talons = TalonTopics(self, session.talons) if session.talons else None
        self.publish_static_map()
        self.folder = None
        if options.record:
            self.folder = RunFolder(
                options.record,
                session.arena,
                session.truth,
                options.seed,
                options.snapshot_every,
                {name: str(value) for name, value in vars(options).items()},
            )

    # --- Setup ---------------------------------------------------------------

    def create_publishers(self):
        reliable = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE)
        self.clock_pub = self.create_publisher(Clock, '/clock', reliable)
        self.scan_pub = self.create_publisher(PointCloud2, '/multiscan/lidar_scan', reliable)
        self.imu_pub = self.create_publisher(Imu, '/multiscan/imu', reliable)
        self.left_odom_pub = self.create_publisher(Odometry, '/left_track_odom', reliable)
        self.right_odom_pub = self.create_publisher(Odometry, '/right_track_odom', reliable)
        self.joint_pub = self.create_publisher(
            JointState, self.options.joint_states_topic, reliable
        )
        self.tf_pub = self.create_publisher(TFMessage, '/tf', reliable)
        self.dug_pub = self.create_publisher(Float64, '/gz_trencher_dug_volume', reliable)
        self.torque_pub = self.create_publisher(Float64, '/gz_trencher_load_nm', reliable)
        self.current_pub = self.create_publisher(Float64, '/gz_trencher_current_a', reliable)
        self.power_pubs = {
            field: self.create_publisher(Float64, '/gz_' + field, reliable)
            for field in (
                'bus_voltage_v',
                'trencher_temperature_c',
                'trencher_speed_rps',
                'left_current_a',
                'right_current_a',
                'left_temperature_c',
                'right_temperature_c',
            )
        }
        self.stall_pub = self.create_publisher(Bool, '/gz_trencher_stalled', reliable)
        self.hopper_mass_pub = self.create_publisher(Float64, '/gz_hopper_mass', reliable)
        self.dumped_pub = self.create_publisher(Float64, '/gz_hopper_dumped_mass', reliable)
        self.truth_volume_pub = self.create_publisher(Float64, '/sim/truth/berm_volume_l', reliable)
        self.truth_count_pubs = {
            name: self.create_publisher(Int32, '/sim/truth/' + name, reliable)
            for name in ('rock_contacts', 'crater_crossings', 'cycles_completed')
        }
        self.truth_pub = self.create_publisher(String, '/sim/truth/report', reliable)
        if self.options.camera:
            self.image_pub = self.create_publisher(Image, '/camera/image_raw', reliable)
            self.camera_info_pub = self.create_publisher(
                CameraInfo, '/camera/camera_info', reliable
            )
        static = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.tf_static_pub = self.create_publisher(TFMessage, '/tf_static', static)

    def create_subscriptions(self):
        commands = self.session.commands

        def on_twist(message):
            commands.linear_mps = message.linear.x
            commands.angular_radps = message.angular.z

        def setter(name):
            return lambda message: setattr(commands, name, message.data)

        if not self.session.talons:
            self.create_subscription(Twist, '/cmd_vel', on_twist, 10)
            self.create_subscription(Float64, '/trencher_vel', setter('trencher_rps'), 10)
            self.create_subscription(Float64, '/hopper_belt_vel', setter('hopper_belt_rps'), 10)
            self.create_subscription(Float64, '/dump_cmd_vel', setter('hopper_joint_radps'), 10)
        if self.options.mode == 'lockstep':
            from rosidl_runtime_py.utilities import get_message

            # Best effort matches both kinds of publisher; a reliable
            # subscription never hears a best-effort one (perception's outputs).
            self.create_subscription(
                get_message(self.options.lockstep_type),
                self.options.lockstep_topic,
                self.on_lockstep,
                QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT),
                raw=True,
            )

    def on_lockstep(self, _message):
        self.lockstep_count += 1

    def publish_static_map(self):
        """KSC's arena frame is lance's map frame (csm-sim layout `ksc`, frame 0, 0, 0)."""
        transform = TransformStamped()
        transform.header.frame_id = GZ_MAP_FRAME
        transform.child_frame_id = MAP_FRAME
        transform.transform.rotation.w = 1.0
        transforms = [transform]
        if self.options.camera:
            transforms.append(self.camera_mount())
        self.tf_static_pub.publish(TFMessage(transforms=transforms))

    @staticmethod
    def camera_mount():
        """Where the camera sits on the robot, from the LiDAR, which lance's own
        frames have."""
        transform = TransformStamped()
        transform.header.frame_id = LIDAR_FRAME
        transform.child_frame_id = CAMERA_FRAME
        set_transform(transform.transform, *CAMERA_ON_LIDAR)
        return transform

    # --- Publishing ----------------------------------------------------------

    def publish_clock(self, time_s):
        self.clock_pub.publish(Clock(clock=stamp(time_s)))

    def publish_tick(self, tick):
        header_stamp = stamp(tick.time_s)
        # The sweep's motion first, as it comes from the sensor.
        for reading in tick.imu:
            self.imu_pub.publish(self.imu_message(reading))
        if tick.lidar_points is not None and self.can_stamp_sweep(tick):
            # By its first beam, as the driver stamps it: the pose of 50 ms ago.
            sweep_stamp = stamp(tick.sweep_start_s)
            self.scan_pub.publish(self.point_cloud(tick.lidar_points, sweep_stamp))
        if tick.picture is not None:
            self.publish_picture(tick.picture, header_stamp)
        if self.talons:
            self.talons.publish(tick.talons, header_stamp)
        self.left_odom_pub.publish(
            self.track_odometry(tick.left_travel_m, tick.left_speed_mps, header_stamp)
        )
        self.right_odom_pub.publish(
            self.track_odometry(tick.right_travel_m, tick.right_speed_mps, header_stamp)
        )
        joints = JointState(
            name=[robot_interface.HOPPER_JOINT_NAME],
            position=[tick.hopper_joint_rad],
            velocity=[tick.hopper_joint_radps],
            effort=[0.0],
        )
        joints.header.stamp = header_stamp
        self.joint_pub.publish(joints)
        if self.options.ground_truth_tf:
            self.tf_pub.publish(TFMessage(transforms=[self.ground_truth(tick, header_stamp)]))
        self.dug_pub.publish(float64(tick.intake_liters))
        self.torque_pub.publish(float64(tick.trencher_torque_nm))
        self.current_pub.publish(float64(tick.trencher_current_a))
        for field, publisher in self.power_pubs.items():
            publisher.publish(float64(getattr(tick, field)))
        self.stall_pub.publish(Bool(data=tick.trencher_stalled))
        self.hopper_mass_pub.publish(float64(tick.hopper_kg))
        self.dumped_pub.publish(float64(tick.dumped_kg))

    @staticmethod
    def can_stamp_sweep(tick):
        """Not the first one, which starts at 0: ROS takes that for no time at all (perception
        drops the scan), and the IMU has no sample from its start."""
        return tick.sweep_start_s > 0

    def point_cloud(self, points, header_stamp):
        message = PointCloud2(
            height=1,
            width=len(points),
            fields=POINT_FIELDS,
            is_bigendian=False,
            point_step=lidar_layout.POINT_DTYPE.itemsize,
            row_step=lidar_layout.POINT_DTYPE.itemsize * len(points),
            data=points.tobytes(),
            is_dense=True,
        )
        message.header.stamp = header_stamp
        message.header.frame_id = LIDAR_FRAME
        return message

    def publish_picture(self, picture, header_stamp):
        rgb = picture['rgb']
        height, width, _ = rgb.shape
        image = Image(height=height, width=width, encoding='rgb8', step=3 * width)
        image.data = array.array('B', rgb.tobytes())
        info = CameraInfo(height=height, width=width, distortion_model='plumb_bob')
        info.d = [0.0] * 5
        info.k = picture['K'].ravel().tolist()
        info.r = np.eye(3).ravel().tolist()
        info.p = np.column_stack([picture['K'], np.zeros(3)]).ravel().tolist()
        for message in (image, info):
            message.header.stamp = header_stamp
            message.header.frame_id = CAMERA_FRAME
        self.image_pub.publish(image)
        self.camera_info_pub.publish(info)

    def imu_message(self, reading):
        message = Imu()
        message.header.stamp = stamp(reading.time_s)
        message.header.frame_id = LIDAR_FRAME
        x, y, z, w = reading.orientation_xyzw
        message.orientation.x, message.orientation.y = x, y
        message.orientation.z, message.orientation.w = z, w
        (message.angular_velocity.x, message.angular_velocity.y, message.angular_velocity.z) = map(
            float, reading.angular_velocity_radps
        )
        (
            message.linear_acceleration.x,
            message.linear_acceleration.y,
            message.linear_acceleration.z,
        ) = map(float, reading.linear_acceleration_mps2)
        return message

    @staticmethod
    def track_odometry(travel_m, speed_mps, header_stamp):
        """motor_sim reads pose.position.x as track travel and twist.linear.x as speed."""
        message = Odometry()
        message.header.stamp = header_stamp
        message.header.frame_id = GZ_MAP_FRAME
        message.pose.pose.position.x = float(travel_m)
        message.pose.pose.orientation.w = 1.0
        message.twist.twist.linear.x = float(speed_mps)
        return message

    @staticmethod
    def ground_truth(tick, header_stamp):
        transform = TransformStamped()
        transform.header.stamp = header_stamp
        transform.header.frame_id = GZ_MAP_FRAME
        transform.child_frame_id = GZ_BASE_FRAME
        set_transform(transform.transform, tick.base_position_m, tick.base_rotation)
        return transform

    def follow_truth(self):
        """Once a second, what the run has scored and hit so far."""
        if self.folder:
            self.folder.update()
        if self.session.num_ticks % TRUTH_TICKS:
            return
        counts = self.session.truth.counts()
        self.truth_volume_pub.publish(float64(counts['berm_volume_l']))
        for name, publisher in self.truth_count_pubs.items():
            publisher.publish(Int32(data=counts[name]))
        self.truth_pub.publish(String(data=json.dumps(self.session.truth.report())))

    # --- Main loop -----------------------------------------------------------

    def run(self, executor):
        options = self.options
        wall_start = time.monotonic()
        report_wall, report_sim = wall_start, 0.0
        self.publish_clock(0.0)
        self.wait_for_lockstep_peer(executor)
        while rclpy.ok():
            if options.duration and self.session.time_s >= options.duration - 1e-9:
                break
            self.advance_clock(executor, wall_start)
            if self.talons:
                self.talons.check_enabled()
            tick = self.session.step()
            self.publish_tick(tick)
            self.follow_truth()
            self.wait_for_lockstep(executor, tick)
            if tick.time_s - report_sim >= 10.0:
                now = time.monotonic()
                self.get_logger().info(
                    f'sim {tick.time_s:.0f} s, real-time factor '
                    f'{(tick.time_s - report_sim) / (now - report_wall):.2f}, '
                    f'hopper {tick.hopper_kg:.1f} kg'
                )
                report_wall, report_sim = now, tick.time_s

    def advance_clock(self, executor, wall_start):
        """Publish /clock up to the end of the next tick, paced by the mode."""
        substeps = self.options.clock_substeps
        start_s = self.session.time_s
        for step in range(1, substeps + 1):
            time_s = start_s + TICK_S * step / substeps
            if self.options.mode == 'realtime':
                self.spin_until(executor, wall_start + time_s / self.options.rate)
            else:
                executor.spin_once(timeout_sec=0)
            self.publish_clock(time_s)

    def spin_until(self, executor, wall_deadline):
        while rclpy.ok():
            remaining = wall_deadline - time.monotonic()
            if remaining <= 0:
                return
            executor.spin_once(timeout_sec=min(remaining, 0.01))

    def wait_for_lockstep_peer(self, executor):
        """Hold the first tick until the node that acks is there, so its first
        message is not lost to discovery: until it publishes the ack topic,
        or subscribes to the LiDAR scan. The second matters because some
        nodes (cardinal perception) create a publisher only when they first
        publish, which they do only after a scan."""
        if self.options.mode != 'lockstep':
            return
        topic = self.options.lockstep_topic
        self.get_logger().info(f'waiting for a publisher on {topic} or a LiDAR subscriber')
        while (
            rclpy.ok()
            and self.count_publishers(topic) == 0
            and self.scan_pub.get_subscription_count() == 0
        ):
            executor.spin_once(timeout_sec=0.1)
        self.spin_until(executor, time.monotonic() + 1.0)

    def wait_for_lockstep(self, executor, tick):
        if self.options.mode != 'lockstep' or not self.can_stamp_sweep(tick):
            executor.spin_once(timeout_sec=0)
            return
        target = self.lockstep_count + 1
        deadline = time.monotonic() + self.options.lockstep_timeout
        while rclpy.ok() and self.lockstep_count < target:
            if time.monotonic() > deadline:
                self.get_logger().warning(
                    f'no message on {self.options.lockstep_topic} within '
                    f'{self.options.lockstep_timeout} s; continuing'
                )
                return
            executor.spin_once(timeout_sec=0.01)
        # Several acks may queue while waiting: one tick consumes one.
        self.lockstep_count = target


def parse_arguments(argv):
    parser = argparse.ArgumentParser(
        prog='lunasim bridge',
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    parser.add_argument('--seed', type=int, default=7)
    parser.add_argument(
        '--scenario',
        default='crossing.json',
        help='plan whose terrain features and start pose are used',
    )
    parser.add_argument(
        '--start',
        type=float,
        nargs=3,
        metavar=('X', 'Y', 'YAW'),
        help='start pose in the arena frame (m, m, rad)',
    )
    parser.add_argument('--mode', choices=('realtime', 'max', 'lockstep'), default='realtime')
    parser.add_argument('--rate', type=float, default=1.0, help='real-time factor in realtime mode')
    parser.add_argument('--lockstep-topic')
    parser.add_argument('--lockstep-type', default='sensor_msgs/msg/PointCloud2')
    parser.add_argument('--lockstep-timeout', type=float, default=5.0, help='seconds (wall)')
    parser.add_argument('--clock-substeps', type=int, default=10)
    parser.add_argument('--duration', type=float, default=0.0, help='sim seconds, 0 to run forever')
    parser.add_argument('--joint-states-topic', default='/gz_joint_states')
    parser.add_argument('--no-ground-truth-tf', dest='ground_truth_tf', action='store_false')
    parser.add_argument('--no-lidar', dest='lidar', action='store_false')
    parser.add_argument(
        '--camera',
        type=float,
        default=0.0,
        metavar='HZ',
        help='take pictures with a front camera this often, at most 20 Hz. LANCE-2 has none yet: '
        'it is the one planned above the LiDAR',
    )
    parser.add_argument(
        '--camera-size', type=int, nargs=2, default=(640, 360), metavar=('WIDTH', 'HEIGHT')
    )
    parser.add_argument('--clean', action='store_true', help='no sensor noise or dropout')
    parser.add_argument(
        '--motors',
        choices=('gazebo', 'talon'),
        default='gazebo',
        help="take motor commands from lance's motor_sim, or straight from lance as "
        'phoenix-driver does, with the real loads, limits and faults',
    )
    parser.add_argument(
        '--record',
        type=Path,
        metavar='DIR',
        help='write the arena, the bed every few seconds and what the run scored, hit and dug '
        '(truth.json) to a new folder',
    )
    parser.add_argument(
        '--snapshot-every',
        type=float,
        default=SNAPSHOT_S,
        metavar='S',
        help='how often --record keeps the bed, in simulated seconds',
    )
    parser.add_argument('--cpu', action='store_true')
    layout.add_arguments(parser, start=False)
    layout.add_lidar_errors(parser)
    # A robot, a bed, a crew and a LiDAR as they were at KSC, unless asked otherwise.
    parser.set_defaults(tracks=clogging.KSC, stones=stones.KSC, battery=battery.FULL,
                        boards=boards.KSC, lidar_errors=lidar_errors.KSC)  # fmt: skip
    options, ros_arguments = parser.parse_known_args(argv)
    options.scene_options = layout.start_options(options, parser)
    if options.mode == 'lockstep' and not options.lockstep_topic:
        parser.error('--mode lockstep needs --lockstep-topic')
    if options.rate <= 0 or options.clock_substeps < 1:
        parser.error('--rate and --clock-substeps must be positive')
    if options.record and options.record.exists():
        parser.error('--record needs a new folder')
    if options.snapshot_every <= 0:
        parser.error('--snapshot-every must be positive')
    if not 0 <= options.camera <= 1 / TICK_S:
        parser.error('--camera takes 0 to 20 Hz')
    if min(options.camera_size) < 1:
        parser.error('--camera-size must be positive')
    return options, ros_arguments


def main(argv=None):
    options, ros_arguments = parse_arguments(sys.argv[1:] if argv is None else argv)
    cuda_backend.configure(options.cpu)
    session = SimSession(
        seed=options.seed,
        scenario=options.scenario,
        start=options.start,
        scene_options=options.scene_options,
        lidar=options.lidar,
        clean=options.clean,
        talons=options.motors == 'talon',
        camera_hz=options.camera,
        camera_size=options.camera_size,
    )
    rclpy.init(args=['lunasim_bridge', *ros_arguments])
    node = LunaSimBridge(session, options)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        node.run(executor)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass  # Ctrl-C, or the launch it belongs to stops
    except RuntimeError:
        if rclpy.ok():
            raise
        # It stopped while a message was going out (rclpy's RCLError).
    finally:
        if node.folder:
            node.folder.close()
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
