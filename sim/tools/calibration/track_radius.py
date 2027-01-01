"""The tracks' effective radius: how far the robot really goes per turn of the motors.

    source <lance-ws>/install/setup.bash
    python3 tools/calibration/track_radius.py BAG... [--gearing 64]

Compares lance's LiDAR odometry with the motors' turns over every second in which the
robot drives straight, forwards and backwards. It should come out at the drive
sprocket's teeth x chain pitch / 2 pi (docs/new-robot.md, The drive radius). Slip makes
it smaller, so a bag on firm ground tells more. Reads any bag of the robot or the
driver station with /tf and /lance/track_*/info. Needs ROS and a built lance-ws.
"""

import argparse
from pathlib import Path

import numpy as np

TRACKS = '/lance/track_left/info', '/lance/track_right/info'
STEP_S, PIECE = 0.05, 20  # the motors report 20 times a second; pieces of 1 s
SLOWEST_TURNS = 25  # of a motor, in a piece
UNEVEN = 0.12  # share by which the tracks may differ
TURNED_RAD = 0.05  # in a piece
FEWEST = 5  # pieces for a result


def read(bag):
    """Rows of [seconds, x, y, heading] and per track of [seconds, turns]."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag)), rosbag2_py.ConverterOptions('', ''))
    kinds = {
        t.name: get_message(t.type)
        for t in reader.get_all_topics_and_types()
        if t.name in (*TRACKS, '/tf')
    }
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(kinds)))
    poses, turns = [], {track: [] for track in TRACKS}
    while reader.has_next():
        topic, data, *stamps = reader.read_next()
        seconds, message = stamps[-1] * 1e-9, deserialize_message(data, kinds[topic])
        if topic in turns:
            turns[topic].append((seconds, message.position))
            continue
        for link in message.transforms:
            if (link.header.frame_id.strip('/'), link.child_frame_id.strip('/')) == (
                'odom',
                'base_link',
            ):
                p, q = link.transform.translation, link.transform.rotation
                heading = np.arctan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
                poses.append((seconds, p.x, p.y, heading))
    return np.array(poses), [np.array(turns[track]) for track in TRACKS]


def radii(poses, tracks, gearing):
    """The radius (m) in each second of straight driving, and which were backwards."""
    start = max(rows[0, 0] for rows in (poses, *tracks))
    end = min(rows[-1, 0] for rows in (poses, *tracks))
    times = np.arange(start, end, STEP_S)[::PIECE]
    x, y = (np.interp(times, poses[:, 0], poses[:, k]) for k in (1, 2))
    heading = np.interp(times, poses[:, 0], np.unwrap(poses[:, 3]))
    left, right = (np.diff(np.interp(times, rows[:, 0], rows[:, 1])) for rows in tracks)
    ahead = np.diff(x) * np.cos(heading[:-1]) + np.diff(y) * np.sin(heading[:-1])
    mean = (left + right) / 2
    straight = (
        (np.minimum(abs(left), abs(right)) > SLOWEST_TURNS)
        & (left * right > 0)
        & (abs(left - right) < UNEVEN * abs(mean))
        & (abs(np.diff(heading)) < TURNED_RAD)
    )
    return ahead[straight] / mean[straight] * gearing / (2 * np.pi), mean[straight] < 0


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument('bags', nargs='+', type=Path)
    parser.add_argument('--gearing', type=float, default=64, help='motor turns to one of the drive')
    options = parser.parse_args()
    for bag in options.bags:
        poses, tracks = read(bag)
        if not len(poses) or not all(map(len, tracks)):
            print(f'{bag.name}: no odometry or no tracks in it')
            continue
        found, backwards = radii(poses, tracks, options.gearing)
        for name, some in (('forwards', found[~backwards]), ('backwards', found[backwards])):
            if len(some) < FEWEST:
                print(f'{bag.name}, {name}: {len(some)} s of straight driving, too little')
                continue
            low, middle, high = np.percentile(some, [25, 50, 75]) * 1000
            print(f'{bag.name}, {name}: {middle:.1f} mm ({low:.1f} to {high:.1f}), {len(some)} s')


if __name__ == '__main__':
    main()
