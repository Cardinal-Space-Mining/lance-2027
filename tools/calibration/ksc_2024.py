"""Read 2024 SmartDashboard drive telemetry without assuming encoder units."""

import argparse
import struct
from pathlib import Path

import numpy as np

PREFIX = 'NT:/SmartDashboard/robot/'


def records(stream):
    """WPILOG 1.0, little endian. Reject partial headers and payloads."""

    def read(size):
        data = stream.read(size)
        if len(data) != size:
            raise ValueError('Truncated WPILOG')
        return data

    def integer(size):
        return int.from_bytes(read(size), 'little')

    if read(6) != b'WPILOG' or integer(2) != 0x100:
        raise ValueError('Expected WPILOG 1.0')
    read(integer(4))
    while flag := stream.read(1):
        bits = flag[0]
        entry = integer(1 + (bits & 3))
        size = integer(1 + ((bits >> 2) & 3))
        timestamp = integer(1 + ((bits >> 4) & 7))
        yield entry, timestamp * 1e-6, read(size)


def tracks(stream):
    names = {}
    samples = {}
    for entry, time, data in records(stream):
        if entry == 0:
            if data[0] == 0:
                key, length = struct.unpack_from('<II', data, 1)
                name = data[9 : 9 + length].decode()
                kind = 9 + length
                names.pop(key, None)
                if name == 'systemTime':
                    names[key] = name
                elif (
                    name.startswith(PREFIX + 'Track')
                    and data[kind : kind + 10] == b'\x06\x00\x00\x00double'
                ):
                    names[key] = name.removeprefix(PREFIX)
            elif data[0] == 1:
                names.pop(struct.unpack_from('<I', data, 1)[0], None)
        elif entry in names:
            name = names[entry]
            value = (
                struct.unpack('<q', data)[0] * 1e-6
                if name == 'systemTime'
                else struct.unpack('<d', data)[0]
            )
            samples.setdefault(name, []).append((time, value))
    return {name: np.array(rows) for name, rows in samples.items()}


def lidar_motion(path):
    """Median beam range change for adjacent complete 2024 converted scans."""
    from mcap.reader import make_reader

    prior = None
    previous_time = 0.0
    rows = []
    with path.open('rb') as stream:
        for _, _, msg in make_reader(stream).iter_messages(topics=['/multiscan/lidar_scan']):
            data = msg.data
            count = struct.unpack_from('<I', data, 32)[0]
            if (
                len(data) != 289 + count * 31
                or data[16:27] != b'lidar_link\0'
                or struct.unpack_from('<III', data, 276) != (31, count * 31, count * 31)
            ):
                raise ValueError('Expected the 2024 converted PointCloud2')
            xyz = np.ndarray((count, 3), '<f4', buffer=data, offset=288, strides=(31, 4))
            sec, ns = struct.unpack_from('<II', data, 4)
            stamp = sec + ns * 1e-9
            ranges = np.linalg.norm(xyz, axis=1)
            if prior is not None and 0.03 < stamp - previous_time < 0.08 and len(prior) == count:
                use = (ranges > 1) & (ranges < 8) & (prior > 1) & (prior < 8)
                if use.sum() > 300:
                    rows.append((stamp, np.median(abs(ranges[use] - prior[use]))))
            prior, previous_time = ranges, stamp
    if not rows:
        raise ValueError('No adjacent scan pairs')
    return np.array(rows)


def alignment(samples, motion):
    """Diagnostic only. A varying lag rules out a single fixed time correction."""
    t, change = motion.T
    clock, utc = samples['systemTime'].T
    offsets = np.arange(-30, 30.01, 0.05)
    for lo in range(0, 1020, 340):
        use = (t >= t.min() + lo) & (t < t.min() + lo + 340)
        if use.sum() < 30:
            continue
        scores = []
        for lag in offsets:
            local = np.interp(t[use] + lag, utc, clock, left=np.nan, right=np.nan)
            speeds = []
            for side in ('Left', 'Right'):
                stamp, speed = samples['Track' + side + '/velocity'].T
                speeds.append(np.interp(local, stamp, abs(speed), left=np.nan, right=np.nan))
            scores.append(np.corrcoef(np.mean(speeds, axis=0), np.minimum(change[use], 0.05))[0, 1])
        if np.isfinite(scores).any():
            best = np.nanargmax(scores)
            print(
                'window s, pairs, offset s, correlation',
                lo,
                use.sum(),
                round(offsets[best], 2),
                round(scores[best], 3),
            )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('logs', nargs='+', type=Path)
    parser.add_argument('--lidar', type=Path, help='Converted KSC 2024 run 1 MCAP')
    args = parser.parse_args()
    if args.lidar and len(args.logs) != 1:
        parser.error('Pass the matching run 1 WPILOG alone with --lidar')
    for path in args.logs:
        with path.open('rb') as stream:
            data = tracks(stream)
        print(path.name)
        if args.lidar:
            alignment(data, lidar_motion(args.lidar))
        for name, rows in sorted(data.items()):
            print(
                name,
                len(rows),
                round(np.ptp(rows[:, 0]), 1),
                np.round(np.percentile(rows[:, 1], [5, 50, 95]), 3),
            )


if __name__ == '__main__':
    main()
