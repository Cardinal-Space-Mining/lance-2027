"""Turns a raw recording of lance-2026 into one that this code can replay.

    python tools/convert_2026_bag.py RECORDING OUT.mcap \\
        [--start 600] [--seconds 900]

Keeps the inputs: LiDAR scans, IMU, motors. A scan goes from 262 kB to 25 kB
before compression, and nothing is lost: every beam's direction is fixed
(src/lidar/scan.hpp), distances are whole millimetres.
"""
import argparse
import shutil
import sys
import tempfile
from pathlib import Path

import numpy as np
import rosbag2_py
from lance_msgs.msg import LidarScan, MotorState, MotorStates
from rclpy.serialization import deserialize_message, serialize_message
from rosidl_runtime_py.utilities import get_message
from sensor_msgs.msg import Imu, PointCloud2

# The sensor numbers its layers 0 to 15; 5 and 13 are the two fine ones, off
LAYER_ROW = np.array([0, 1, 2, 3, 4, -1, 5, 6, 7, 8, 9, 10, 11, -1, 12, 13])
MOTORS = ['track_left', 'track_right', 'trencher', 'hopper_belt', 'hopper_act']
# TalonFaults' fields: our bits (MotorState.msg)
FAULTS = {
    'hardware_fault': MotorState.FAULT_HARDWARE,
    'device_temp_fault': MotorState.FAULT_TOO_HOT,
    'proc_temp_fault': MotorState.FAULT_TOO_HOT,
    'undervoltage_fault': MotorState.FAULT_UNDERVOLTAGE,
    'stator_current_limit_fault': MotorState.FAULT_STATOR_LIMIT,
    'supply_current_limit_fault': MotorState.FAULT_SUPPLY_LIMIT
}
TYPES = {
    '/lidar/scan': 'lance_msgs/msg/LidarScan',
    '/lidar/imu': 'sensor_msgs/msg/Imu',
    '/motors/states': 'lance_msgs/msg/MotorStates'
}


# PointField's numbers for float, unsigned and signed
KINDS = {7: '<f4', 6: '<u4', 5: '<i4'}


def points_of(cloud):
    """The points of a cloud, with their fields by name."""
    layout = np.dtype({
        'names': [field.name for field in cloud.fields],
        'formats': [KINDS[field.datatype] for field in cloud.fields],
        'offsets': [field.offset for field in cloud.fields],
        'itemsize': cloud.point_step
    })
    return np.frombuffer(bytes(cloud.data), layout)

def convert_scan(cloud):
    points = points_of(cloud)
    row = LAYER_ROW[points['layer'] & 15]
    is_kept = (row >= 0) & (points['index'] < 360) & (points['range'] > 0)
    points = points[is_kept]
    beam = row[is_kept] * 360 + points['index']

    distance = np.zeros(5040, np.uint16)
    distance[beam] = np.round(points['range'] * 1000).clip(0, 65535)

    intensity = np.zeros(5040, np.uint16)
    intensity[beam] = points['intensity'].clip(0, 65535)

    flags = np.zeros(5040, np.uint8)
    flags[beam] = (points['reflective'] > 0) * LidarScan.FLAG_REFLECTOR

    if 'artifact' in points.dtype.names:
        flags[beam[points['artifact'] < 0]] |= LidarScan.FLAG_GHOST

    scan = LidarScan()
    scan.header.stamp = cloud.header.stamp
    scan.header.frame_id = 'lidar_link'
    scan.range_mm = distance
    scan.intensity = intensity
    scan.flags = flags
    return scan


def fault_bits(faults, prefix=''):
    """TalonFaults' fields as the bits of MotorState."""
    bits = 0

    for field, bit in FAULTS.items():
        if getattr(faults, prefix + field):
            bits |= bit

    return bits

def convert_motors(infos, faults, stamp):
    states = MotorStates()
    states.header.stamp = stamp

    for state, name in zip(states.motors, MOTORS):
        info = infos.get(name)
        if info is None:
            continue

        states.bus_voltage_v = max(states.bus_voltage_v, info.bus_voltage)
        state.position_turns = float(info.position)
        state.velocity_rps = float(info.velocity)
        state.supply_current_a = info.supply_current
        state.stator_current_a = info.output_current
        state.temperature_c = info.device_temp
        state.is_connected = bool(info.status & 2)

        if name in faults:
            state.faults = fault_bits(faults[name])
            state.past_faults = fault_bits(faults[name], 'sticky_')

    return states


def convert(source, target, start_s, seconds):
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(source), storage_id='mcap'),
        rosbag2_py.ConverterOptions('', '')
    )
    topics = {
        topic.name: topic.type for topic in reader.get_all_topics_and_types()}
    wanted = ['/multiscan/lidar_scan', '/multiscan/imu'] + [
        f'/lance/{name}/{kind}'
        for name in MOTORS
        for kind in ('info', 'faults')
    ]
    missing = [topic for topic in wanted if topic not in topics]
    if missing:
        sys.exit(f'not a raw recording of lance-2026: no {", ".join(missing)}')

    reader.set_filter(rosbag2_py.StorageFilter(topics=wanted))
    began_ns = reader.get_metadata().starting_time.nanoseconds + int(
        start_s * 1e9)
    reader.seek(began_ns)

    # rosbag2 writes a folder; what we want out of it is the one file
    with tempfile.TemporaryDirectory(dir=target.parent) as folder:
        writer = rosbag2_py.SequentialWriter()
        writer.open(
            rosbag2_py.StorageOptions(
                uri=f'{folder}/bag',
                storage_id='mcap',
                storage_preset_profile='zstd_small'
            ),
            rosbag2_py.ConverterOptions('', '')
        )

        for number, (name, kind) in enumerate(TYPES.items()):
            writer.create_topic(
                rosbag2_py.TopicMetadata(
                    id=number, name=name, type=kind, serialization_format='cdr')
            )

        infos, faults, counts = {}, {}, dict.fromkeys(TYPES, 0)

        def write(topic, message, time_ns):
            writer.write(topic, serialize_message(message), time_ns)
            counts[topic] += 1

        while reader.has_next():
            topic, data, time_ns = reader.read_next()
            if time_ns > began_ns + seconds * 1e9:
                break
            if topic == '/multiscan/lidar_scan':
                write(
                    '/lidar/scan',
                    convert_scan(deserialize_message(data, PointCloud2)),
                    time_ns
                )
            elif topic == '/multiscan/imu':
                imu = deserialize_message(data, Imu)
                imu.header.frame_id = 'lidar_link'
                write('/lidar/imu', imu, time_ns)
            else:
                _, _, name, kind = topic.split('/')
                message = deserialize_message(data, get_message(topics[topic]))
                (infos if kind == 'info' else faults)[name] = message

                if topic == '/lance/track_right/info':  # once per round of five
                    write(
                        '/motors/states',
                        convert_motors(infos, faults, message.header.stamp),
                        time_ns
                    )

        writer.close()
        shutil.move(next(Path(folder).glob('bag/*.mcap')), target)

    return counts


def main():
    parser = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument('recording', type=Path)
    parser.add_argument('out', type=Path)
    parser.add_argument('--start', type=float, default=0.0)
    parser.add_argument('--seconds', type=float, default=900.0)
    arguments = parser.parse_args()
    arguments.out.parent.mkdir(parents=True, exist_ok=True)
    counts = convert(
        arguments.recording, arguments.out, arguments.start, arguments.seconds)
    print(
        f'{arguments.out}: {arguments.out.stat().st_size / 1e6:.0f} MB, '
        + ', '.join(f'{n} {topic}' for topic, n in counts.items())
    )


if __name__ == '__main__':
    main()
