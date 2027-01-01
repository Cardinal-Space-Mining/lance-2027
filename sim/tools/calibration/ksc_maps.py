"""Rebuild time-resolved KSC elevation maps offline from the 2026 raw MCAPs."""

import argparse
import struct
from collections import deque
from pathlib import Path

import numpy as np
from mcap.reader import make_reader
from scipy.spatial.transform import Rotation

# When the scored runs begin in the raw recordings (s), by the robot's stamps. Everything else
# (ksc_replay.py, events, labels, video) goes by when the driver station received it, and its
# clock was 1.45 s behind the robot's in run 1 and 43.99 s ahead of it in run 2
# (docs/calibration.md, Two clocks).
CLOCKS_APART = {'r1': -1.45, 'r2': 43.99}
START = {
    'r1': 142.8 - 4.380 - CLOCKS_APART['r1'],
    'r2': 96.4 + 46.671 - CLOCKS_APART['r2'],
}
CELL = 0.025
SIZE = 640
WINDOW = 5


def stamp(data, offset):
    sec, ns = struct.unpack_from('<II', data, offset)
    return sec * 10**9 + ns


def transform(data):
    p = np.frombuffer(data[-56:], '<f8')
    return p[:3], Rotation.from_quat(p[3:]).as_matrix()


def registered(reader):
    """Match each scan to recorded odom TF, without accumulating old terrain."""
    start = reader.get_summary().statistics.message_start_time
    pending = deque()
    poses = {}
    mount = None
    topics = ['/multiscan/lidar_scan', '/tf_static', '/tf']
    # Drain the queue at EOF too.
    for _, channel, msg in reader.iter_messages(topics=topics):
        b = msg.data
        if channel.topic == '/tf_static' and b'base_link' in b and b'lidar_link' in b:
            mount = transform(b)
        elif channel.topic == '/tf' and b'odom' in b and b'base_link' in b:
            if len(b) != 100:
                raise ValueError('Expected single odom transform')
            poses[stamp(b, 8)] = transform(b)
        elif channel.topic == '/multiscan/lidar_scan':
            pending.append((stamp(b, 4), b))
        while pending and mount and pending[0][0] < msg.log_time - 10**9:
            yield pending.popleft(), mount, poses, start
    if mount is None:
        raise ValueError('Missing lidar transform')
    while pending:
        yield pending.popleft(), mount, poses, start


def build(path, run, out):
    out.mkdir(exist_ok=False, parents=True)
    current = None
    batch = []
    missing = used = 0
    with path.open('rb') as stream:
        for (ts, b), mount, poses, start in registered(make_reader(stream)):
            if ts not in poses:
                missing += 1
                continue
            used += 1
            t = (ts - start) * 1e-9 - START[run]
            bucket = int(t // WINDOW) * WINDOW
            if current != bucket and batch:
                save(out, current, batch)
                batch = []
            current = bucket
            # 2026 MultiScan PointCloud2 CDR layout (XYZ float32 at offset 0).
            n = struct.unpack_from('<I', b, 32)[0]
            if len(b) != 364 + n * 52 or b[348:352] != struct.pack('<I', 52):
                raise ValueError('Unexpected PointCloud2 layout')
            xyz = np.frombuffer(b[360:-4], '<f4').reshape(n, 13)[:, :3]
            pos, R = poses[ts]
            p, M = mount
            base = xyz @ M.T + p
            world = base @ R.T + pos
            good = (np.abs(world[:, 2]) < 0.35) & (np.sum(base[:, :2] ** 2, axis=1) > 0.82**2)
            batch.append(world[good])
    if batch:
        save(out, current, batch)
    print(run, used, 'scans registered,', missing, 'without matching transform')
    if used == 0:
        raise ValueError('No matching scans')


def save(out, t, batch):
    xyz = np.vstack(batch)
    xy = np.floor(xyz[:, :2] / CELL).astype(int) + SIZE // 2
    ok = ((xy >= 0) & (xy < SIZE)).all(axis=1)
    x, y = xy[ok].T
    z = xyz[ok, 2]
    idx = y * SIZE + x
    order = np.lexsort((z, idx))
    cells, first, count = np.unique(idx[order], return_index=True, return_counts=True)
    mid = first + count // 2
    height = (z[order[mid]] + z[order[first + (count - 1) // 2]]) / 2
    np.savez_compressed(
        out / f'{t}.npz',
        cell=cells.astype('i4'),
        z_mm=np.rint(1000 * height).astype('i2'),
        count=count.astype('i4'),
        cell_m=CELL,
        origin_xy=[-8.0, -8.0],
        size=SIZE,
        start_s=t,
        duration_s=WINDOW,
    )


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('run', choices=START)
    ap.add_argument('bag', type=Path)
    ap.add_argument('out', type=Path)
    args = ap.parse_args()
    build(args.bag, args.run, args.out)
