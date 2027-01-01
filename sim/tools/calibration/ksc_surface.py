"""The untouched beds of the KSC 2026 runs, from every LiDAR sweep, with the errors
of the logged pose and the shaking of the LiDAR's mount taken out.

    python tools/calibration/ksc_surface.py points r1 RAW.mcap REPLAY.npz r1_points.npz
    python tools/calibration/ksc_surface.py surface r1 r1_points.npz REPLAY.npz r1_surface.npz

`points` keeps the ground points of each sweep with their own times (it needs the
mcap package). `surface` lays them on the bed. A sweep takes 50 ms, in which the
shaking LiDAR swings to and fro, so each twelfth of a sweep gets a correction of
its own: the height, tilt and shift that fit it best to the bed the others see.
What each of the LiDAR's layers then still reads too high or far is taken out
too. The bed and the corrections are found in turns.

REPLAY.npz is an output of ksc_replay.py for the run: the arena's frame and the
robot's path, which tells when it first came near a place. Only sweeps from
before that count there. docs/calibration.md, The beds as LANCE-2 met them.
"""

import argparse
import struct
import sys
from pathlib import Path

import numpy as np
from scipy import ndimage
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parent))

CELL = 0.02
SHAPE = 251, 345  # cells of the bed
PARTS = 12  # of a sweep, each corrected by itself
SWEEP_S = 0.05
TICK_S = 0.05  # between the replay's poses
POINT_M = 0.00025  # unit the kept points are rounded to
OWN_REACH_M = 0.82  # the robot sees itself within this
REACH_M = 0.75  # around the robot, what it may have touched
HIGHEST_M = 0.45
LAYERS = 16
NOISE_M = 0.008  # of a point's height
# How far a part of a sweep may be off: height (m), two tilts (rad), two shifts (m).
SHAKING = np.array([0.008, 0.006, 0.006, 0.006, 0.006])
LAYER_OFFSETS = np.array([0.01, 0.003])  # range (m) and elevation (rad)
ROUNDS = 7
# How far the walls show the replay's frame turned about the robot's start (rad): in
# run 1 the south wall moves away by 10 cm over 5.5 m, the west and east walls agree.
FRAME_TURN = {'r1': 0.016, 'r2': 0.0}
POINT = np.dtype(
    {
        'names': ('x', 'y', 'z', 'layer', 'echo', 'time'),
        'formats': ['<f4', '<f4', '<f4', '<u4', '<u4', '<u4'],
        'offsets': [0, 4, 8, 28, 32, 40],
        'itemsize': 52,
    }
)


def read_points(run, bag, replay, out):
    from ksc_maps import START, registered
    from mcap.reader import make_reader

    level, origin = replay['R'], replay['origin']
    points, times, layers, counts, poses_kept = [], [], [], [], []
    with bag.open('rb') as stream:
        for (stamp, message), mount, poses, start in registered(make_reader(stream)):
            if stamp not in poses:
                continue
            sweep = np.frombuffer(message[360:-4], POINT)
            assert len(sweep) == struct.unpack_from('<I', message, 32)[0]
            sweep = sweep[sweep['echo'] == 0]
            xyz = np.stack([sweep['x'], sweep['y'], sweep['z']], axis=1)
            position, turn = poses[stamp]
            body = xyz @ mount[1].T + mount[0]
            x, y, z = ((body @ turn.T + position) @ level.T + origin).T
            kept = (abs(z) < 0.5) & (np.hypot(*body[:, :2].T) > OWN_REACH_M)
            kept &= (x > -0.05) & (x < 6.93) & (y > -0.05) & (y < 5.05) & (abs(xyz).max(1) < 8)
            points.append(np.rint(xyz[kept] / POINT_M).astype(np.int16))
            times.append((sweep['time'] - sweep['time'].min())[kept].astype(np.uint16))
            layers.append(sweep['layer'][kept].astype(np.uint8))
            counts.append(kept.sum())
            seconds = (stamp - start) * 1e-9 - START[run]
            poses_kept.append(np.r_[seconds, position, turn.ravel()])
    np.savez(
        out, points=np.concatenate(points), times=np.concatenate(times),
        layers=np.concatenate(layers), counts=counts, poses=poses_kept,
        mount=np.r_[mount[0], mount[1].ravel()],
    )  # fmt: skip


def arena_frame(replay, run):
    """The rotation and origin that take the map into the arena, and the robot's path
    there (x, y, yaw), square to the walls."""
    path, turn = replay['ref'].copy(), -FRAME_TURN[run]
    c, s = np.cos(turn), np.sin(turn)
    square = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    start = np.r_[path[0, :2], 0]
    path[:, :2] = (path[:, :2] - start[:2]) @ square[:2, :2].T + start[:2]
    path[:, 2] += turn
    return square @ replay['R'], square @ (replay['origin'] - start) + start, path


def first_reached(path):
    """Seconds until the robot first came near each cell."""
    first = np.full(SHAPE, np.inf)
    y, x = np.mgrid[: SHAPE[0], : SHAPE[1]] * CELL
    for tick in range(0, len(path), 20):
        near = np.hypot(x - path[tick, 0], y - path[tick, 1]) < REACH_M
        first[near] = np.minimum(first[near], tick * TICK_S)
    return first


def part_poses(kept, level, origin):
    """The LiDAR's rotation and place in the arena for each part of each sweep,
    between the poses the robot logged once a sweep."""
    poses = kept['poses']
    seconds, position, turn = poses[:, 0], poses[:, 1:4], poses[:, 4:].reshape(-1, 3, 3)
    after = np.minimum(np.arange(len(poses)) + 1, len(poses) - 1)
    gap = seconds[after] - seconds
    known = (gap > 0.6 * SWEEP_S) & (gap < 1.6 * SWEEP_S)
    turned = Rotation.from_matrix(np.einsum('nji,njk->nik', turn, turn[after])).as_rotvec()
    turned[~known] = 0
    moved = np.where(known[:, None], position[after] - position, 0)
    share = (np.arange(PARTS) + 0.5) / PARTS * SWEEP_S / np.where(known, gap, SWEEP_S)[:, None]
    part = Rotation.from_rotvec((turned[:, None] * share[..., None]).reshape(-1, 3)).as_matrix()
    body = np.einsum('nij,npjk->npik', turn, part.reshape(-1, PARTS, 3, 3)).reshape(-1, 3, 3)
    place = (position[:, None] + moved[:, None] * share[..., None]).reshape(-1, 3)
    mount, mount_turn = kept['mount'][:3], kept['mount'][3:].reshape(3, 3)
    body = np.einsum('ij,njk->nik', level, body)
    eye = body @ mount + place @ level.T + origin
    return (body @ mount_turn).astype(np.float32), eye.astype(np.float32)


def cell_of(x, y):
    row = np.clip(np.rint(y / CELL).astype(int), 0, SHAPE[0] - 1)
    return row * SHAPE[1] + np.clip(np.rint(x / CELL).astype(int), 0, SHAPE[1] - 1)


def untouched(kept, path, turn, eye):
    """The points on ground the robot had not reached yet: their place, the part
    of a sweep they belong to and their layer."""
    first = first_reached(path).ravel()
    sweep = np.repeat(np.arange(len(kept['counts'])), kept['counts'])
    part = np.minimum(kept['times'].astype(int) * PARTS // 50000, PARTS - 1)
    part = sweep * PARTS + part
    seconds = kept['poses'][:, 0]
    points, found = kept['points'], []
    for start in range(0, len(part), 4_000_000):
        which = np.s_[start : start + 4_000_000]
        mine = part[which]
        xyz = points[which] * np.float32(POINT_M)
        xyz = np.einsum('nij,nj->ni', turn[mine], xyz) + eye[mine]
        good = seconds[mine // PARTS] < first[cell_of(xyz[:, 0], xyz[:, 1])]
        good &= abs(xyz[:, 2]) < HIGHEST_M
        found.append((xyz[good], mine[good], kept['layers'][which][good]))
    return [np.concatenate(columns) for columns in zip(*found, strict=True)]


def medians(x, y, z):
    """The median height in each cell and how many points it has."""
    cell = cell_of(x, y)
    order = np.lexsort((z, cell))
    cells, first, count = np.unique(cell[order], return_index=True, return_counts=True)
    height, number = np.zeros(SHAPE), np.zeros(SHAPE, int)
    height.flat[cells] = z[order[first + count // 2]]
    number.flat[cells] = count
    return height, number


def smoothed(height, count, sigma, least=3):
    """The heights smoothed over sigma cells and filled from the nearest where
    there are none, and where that is."""
    weight = np.where(count >= least, np.minimum(count, 20), 0).astype(float)
    near = ndimage.gaussian_filter(weight, sigma)
    height = ndimage.gaussian_filter(height * weight, sigma) / np.maximum(near, 1e-6)
    hole = near < 0.5
    nearest = ndimage.distance_transform_edt(hole, return_distances=False, return_indices=True)
    return height[tuple(nearest)], hole


def fit(columns, weight, group, target, stiffness, before, groups):
    """Least squares of target on the columns for each group by itself, held to
    small totals (before is what earlier rounds found)."""
    size = len(columns)
    normal, right = np.zeros((groups, size, size)), np.zeros((groups, size))
    for i in range(size):
        right[:, i] = np.bincount(group, weight * columns[i] * target, groups)
        for j in range(i, size):
            product = np.bincount(group, weight * columns[i] * columns[j], groups)
            normal[:, i, j] = normal[:, j, i] = product
    normal[:, range(size), range(size)] += stiffness
    return np.linalg.solve(normal, (right - stiffness * before)[..., None])[..., 0]


def agreement(x, y, z, part):
    """Spread of the heights in a cell, and how far the beds seen by two halves
    of the sweeps (ten seconds each in turns) are apart: median and 90% (mm).
    Steadied halves were fitted to one bed, so they agree better than they should."""
    cell = cell_of(x, y)
    number = np.maximum(np.bincount(cell, minlength=SHAPE[0] * SHAPE[1]), 1)
    mean = np.bincount(cell, z, len(number)) / number
    spread = np.sqrt(np.bincount(cell, (z - mean[cell]) ** 2, len(number)) / number)
    half = (part // PARTS // 200) % 2 == 0
    (one, n_one), (other, n_other) = (medians(x[h], y[h], z[h]) for h in (half, ~half))
    apart = abs(one - other)[(n_one > 15) & (n_other > 15)]
    numbers = np.median(spread[number > 15]), np.median(apart), np.percentile(apart, 90)
    return '{:.1f} mm, {:.1f} and {:.1f} mm'.format(*(1000 * v for v in numbers))


def steady(xyz, part, layer, eye):
    """Take the shaking and the layers' offsets out of the points."""
    ray = xyz - eye[part]
    flat = np.hypot(ray[:, 0], ray[:, 1])
    along, across = ray[:, 0] / flat, ray[:, 1] / flat
    down = ray[:, 2] / np.linalg.norm(ray, axis=1)
    level = np.sqrt(1 - down**2)
    x, y, z = xyz.T
    shaking, offsets = np.zeros((len(eye), 5)), np.zeros((LAYERS, 2))
    hold, layer_hold = NOISE_M**2 / SHAKING**2, 50 * NOISE_M**2 / LAYER_OFFSETS**2
    for turn in range(ROUNDS):
        bed, _ = smoothed(*medians(x, y, z), 1.5 if turn == 0 else 1.0)
        at = [y / CELL, x / CELL]
        slopes = np.gradient(bed, CELL)
        above = z - ndimage.map_coordinates(bed, at, order=1, mode='nearest')
        rise_y, rise_x = (
            ndimage.map_coordinates(slope, at, order=1, mode='nearest') for slope in slopes
        )
        weight = np.where(abs(above) < (0.05 if turn == 0 else 0.03), 1.0, 0.0)
        weight /= (1 + (above / 0.012) ** 2) * (1 + (rise_x**2 + rise_y**2) / 0.15)
        dx, dy = x - eye[part, 0], y - eye[part, 1]
        columns = [np.ones_like(dx), dx, dy, -rise_x, -rise_y]
        step = fit(columns, weight, part, above, hold, shaking, len(eye))
        shaking += step
        if turn:
            left = above - np.einsum('ij,ij->i', step[part], np.stack(columns, axis=1))
            rise = rise_x * along + rise_y * across
            columns = [down - rise * level, flat + rise * ray[:, 2]]
            step = fit(columns, weight, layer, left, layer_hold, offsets, LAYERS)
            offsets += 0.7 * step
        off, lift = shaking[part], offsets[layer]
        out = lift[:, 0] * level - lift[:, 1] * ray[:, 2]
        x = xyz[:, 0] - out * along - off[:, 3]
        y = xyz[:, 1] - out * across - off[:, 4]
        z = xyz[:, 2] - lift[:, 0] * down - lift[:, 1] * flat
        z = z - off[:, 0] - off[:, 1] * dx - off[:, 2] * dy
    return x, y, z, shaking


def make_surface(run, kept, replay, out):
    level, origin, path = arena_frame(replay, run)
    turn, eye = part_poses(kept, level, origin)
    xyz, part, layer = untouched(kept, path, turn, eye)
    print(len(kept['counts']), 'sweeps,', len(xyz), 'points on untouched ground')
    print('as logged: spread in a cell, halves apart', agreement(*xyz.T, part))
    x, y, z, shaking = steady(xyz, part, layer, eye)
    print('steadied:  spread in a cell, halves apart', agreement(x, y, z, part))
    moved = shaking[np.bincount(part, minlength=len(eye)) > 30].std(axis=0)
    moved *= [1000, *np.degrees([1, 1]), 1000, 1000]
    print('taken out: {:.1f} mm, {:.2f} and {:.2f} deg, {:.1f} and {:.1f} mm'.format(*moved))
    height, count = medians(x, y, z)
    np.savez_compressed(out, height=height.astype('f4'), count=count, cell_m=CELL)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument('stage', choices=('points', 'surface'))
    parser.add_argument('inputs', nargs=4, help='RUN, BAG or POINTS, REPLAY and OUT')
    args = parser.parse_args()
    run, source, replay_path, out_path = args.inputs
    with np.load(replay_path) as replay:
        if args.stage == 'points':
            read_points(run, Path(source), replay, out_path)
        else:
            with np.load(source) as kept:
                make_surface(run, dict(kept), replay, out_path)
