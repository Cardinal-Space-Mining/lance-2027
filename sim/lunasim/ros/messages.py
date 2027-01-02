"""LunaSIM's values as the robot's messages (msgs/msg), and its commands back."""

import numpy as np
from builtin_interfaces.msg import Time
from lance_msgs.msg import LidarScan, MotorCommands, MotorState, MotorStates, PoseEstimate
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import Imu

from . import talon

LIDAR_FRAME = 'lidar_link'
MODES = {
    MotorCommands.MODE_OFF: talon.DISABLED,
    MotorCommands.MODE_VELOCITY: talon.VELOCITY,
    MotorCommands.MODE_VOLTAGE: talon.VOLTAGE,
}
FAULTS = {
    talon.DEVICE_TEMP: MotorState.FAULT_TOO_HOT,
    talon.STATOR_LIMIT: MotorState.FAULT_STATOR_LIMIT,
}


def stamp(time_s):
    nanoseconds = round(time_s * 1e9)
    return Time(sec=nanoseconds // 1_000_000_000, nanosec=nanoseconds % 1_000_000_000)


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def set_vector(message, vector):
    message.x, message.y, message.z = map(float, vector)


def set_quaternion(message, xyzw):
    message.x, message.y, message.z, message.w = map(float, xyzw)


def lidar_scan(scan, sweep_start_s):
    """By its first beam, as the driver stamps it."""
    message = LidarScan(range_mm=scan.range_mm, intensity=scan.intensity, flags=scan.flags)
    message.header.stamp = stamp(sweep_start_s)
    message.header.frame_id = LIDAR_FRAME
    return message


def imu(reading):
    message = Imu()
    message.header.stamp = stamp(reading.time_s)
    message.header.frame_id = LIDAR_FRAME
    set_quaternion(message.orientation, reading.orientation_xyzw)
    set_vector(message.angular_velocity, reading.angular_velocity_radps)
    set_vector(message.linear_acceleration, reading.linear_acceleration_mps2)
    return message


def fault_bits(bits):
    return sum(ours for theirs, ours in FAULTS.items() if bits & theirs)


def motor_state(report):
    """A talon.Status. Without a connection only the last position is known."""
    if not report.status & talon.CONNECTED:
        return MotorState(position_turns=float(report.position))

    return MotorState(
        position_turns=float(report.position),
        velocity_rps=float(report.velocity),
        supply_current_a=float(report.supply_current),
        stator_current_a=float(report.output_current),
        temperature_c=float(report.device_temp),
        faults=fault_bits(report.faults),
        past_faults=fault_bits(report.sticky_faults),
        is_connected=True,
    )


def motor_states(tick):
    message = MotorStates(
        bus_voltage_v=float(tick.talons[talon.TRACK_LEFT].bus_voltage),
        motors=[motor_state(tick.talons[name]) for name in talon.MOTORS],
    )
    message.header.stamp = stamp(tick.time_s)
    return message


def true_pose(tick):
    """Where the robot really is, as perception would say it if it knew."""
    message = PoseEstimate(is_tracking=True, is_aligned=True)
    message.header.stamp = stamp(tick.time_s)
    message.header.frame_id = 'map'
    set_vector(message.odom_from_base.position, tick.base_position_m)
    turn = Rotation.from_matrix(np.asarray(tick.base_rotation)).as_quat()
    set_quaternion(message.odom_from_base.orientation, turn)
    return message


def obey(bank, commands):
    """Gives the controllers of a talon.TalonBank what a MotorCommands says."""
    for name, mode, value in zip(talon.MOTORS, commands.mode, commands.value, strict=True):
        bank.receive(name, MODES.get(int(mode), talon.DISABLED), float(value))
