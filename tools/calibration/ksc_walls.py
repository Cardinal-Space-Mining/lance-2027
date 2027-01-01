"""The arena's walls, column and boards against real scans (LS-40, #40).

    python tools/calibration/ksc_walls.py sweeps RAW.mcap r1_poses.npz      (needs mcap)
    python tools/calibration/ksc_walls.py compare r1 r1_poses.npz REPLAY.npz [--picture FILE.png]

`sweeps` keeps every 25th sweep of a KSC run with the robot's logged poses. `compare` puts each
beam where it was fired, fires it again in LunaSIM on the scanned bed, and prints where the real
and the simulated ones end on each surface. The picture shows the column from above, by height:
real orange, simulated blue. docs/calibration.md, The walls against real scans.
"""

import argparse
import sys
from pathlib import Path

import numpy as np
from PIL import Image
from scipy.ndimage import gaussian_filter1d
from scipy.spatial.transform import Rotation, Slerp

sys.path.insert(0, str(Path(__file__).resolve().parent))
from ksc_surface import FRAME_TURN, arena_frame

EVERY = 25
# Between two sweeps that count; places where the robot stood would outvote the rest.
APART_M = 0.05
POINT = np.dtype(
    {
        'names': ('x', 'y', 'z', 'range', 'echo', 'time', 'reflective'),
        'formats': ['<f4'] * 4 + ['<u4', '<u4', '<f4'],
        'offsets': [0, 4, 8, 16, 32, 40, 48],
        'itemsize': 52,
    }
)
# Name, axis measured, its span, the other axis's span, heights (m).
SURFACES = (
    ('west wall, digging half', 0, (-0.1, 0.1), (3.0, 4.5), (0.1, 0.4)),
    ('east wall', 0, (6.75, 7.0), (0.5, 4.5), (0.4, 1.0)),
    ('board on the west wall', 0, (-0.05, 0.3), (0.35, 0.85), (0.2, 0.9)),
    ('board on the south wall', 1, (-0.05, 0.3), (0.35, 0.85), (0.2, 0.9)),
    ('north wall of the building', 1, (5.2, 5.6), (0.5, 3.0), (0.7, 1.0)),
    ('south wall of the building', 1, (-0.3, 0.0), (1.0, 3.0), (0.4, 1.0)),
)
COLUMN = 3.0, 2.05, 3.9, 2.95  # around it: x min, y min, x max, y max
SLEEVE, TRUSS = (0.1, 0.35), (0.9, 2.0)  # heights at which only that is met
BANDS = SLEEVE, (0.35, 0.8), (0.8, 1.3), (1.3, 2.0)
SCALE = 400  # pixels a metre


def keep_sweeps(bag, out):
    from ksc_maps import registered
    from mcap.reader import make_reader

    sweeps, seconds, poses = [], [], {}
    with bag.open('rb') as stream:
        for n, ((stamp, message), fixed, known, start) in enumerate(
            registered(make_reader(stream))
        ):
            poses, mount = known, fixed
            if n % EVERY == 0:
                sweeps.append(np.frombuffer(message[360:-4], POINT))
                seconds.append((stamp - start) * 1e-9)
    size = max(map(len, sweeps))
    np.savez(
        out,
        sweeps=np.stack([s for s in sweeps if len(s) == size]),
        seconds=[t for s, t in zip(sweeps, seconds, strict=True) if len(s) == size],
        poses=[np.r_[(t - start) * 1e-9, p, turn.ravel()] for t, (p, turn) in poses.items()],
        mount=np.r_[mount[0], mount[1].ravel()],
    )


def upright(level):
    """arena_frame levels the ground by its third row alone. That leaves everything upright
    leaning, by 6 cm in a metre in run 1. This is the rotation that levels the ground."""
    up = level[2] / np.linalg.norm(level[2])
    ahead = level[0] - (level[0] @ up) * up
    ahead /= np.linalg.norm(ahead)
    return np.stack([ahead, np.cross(up, ahead), up])


def beams(kept, replay, run):
    """The origin, direction and range of each beam in the arena, at its own time."""
    level, origin, _ = arena_frame(replay, run)
    level = upright(level)
    poses = kept['poses'][np.unique(kept['poses'][:, 0], return_index=True)[1]]
    t, places = poses[:, 0], poses[:, 1:4]
    turns = Slerp(t, Rotation.from_matrix(poses[:, 4:].reshape(-1, 3, 3)))
    mount, facing = kept['mount'][:3], kept['mount'][3:].reshape(3, 3)
    last, rows = np.full(2, 99.0), []
    for sweep, at in zip(kept['sweeps'], kept['seconds'], strict=True):
        here = np.array([np.interp(at, t, places[:, i]) for i in (0, 1)])
        if not t[0] < at < t[-1] - 0.1 or np.hypot(*(here - last)) < APART_M:
            continue
        last = here
        sweep = sweep[(sweep['echo'] == 0) & (sweep['range'] > 1.0)]  # beyond the robot itself
        when = at + (sweep['time'] - sweep['time'].min()) * 1e-6
        turn = turns(when)
        place = np.stack([np.interp(when, t, places[:, i]) for i in range(3)], 1)
        o = (turn.apply(np.broadcast_to(mount, place.shape)) + place) @ level.T + origin
        way = np.stack([sweep[axis] for axis in 'xyz'], 1) / sweep['range'][:, None]
        d = turn.apply(way @ facing.T) @ level.T
        if 0 < o[0, 0] < 6.9 and 0 < o[0, 1] < 5:
            rows.append(np.c_[o, d, sweep['range']])
    print(f'{run}: {len(rows)} sweeps from different places')
    return np.concatenate(rows)


def fire_again(rays, run):
    from lunasim.ros.session import load_plan
    from lunasim.sensors.scene import Scene
    from lunasim.sim.arena import Arena

    arena = Arena.from_plan(7, load_plan('crossing.json'), layout='ksc26_run' + run[1])
    arena.add_fiducial_boards()
    return Scene(arena).without_robot().trace(rays[:, :3], rays[:, 3:6])[0]


def inside(points, axis, span, along, heights):
    limits = zip((points[:, axis], points[:, 1 - axis], points[:, 2]), (span, along, heights))
    return points[np.logical_and.reduce([(v > low) & (v < high) for v, (low, high) in limits])]


def two_peaks(values, start):
    """Where the two sides of something open or hollow stand: the density's strongest peaks."""
    bins = np.arange(start, start + 0.9, 0.004)
    density = gaussian_filter1d(np.histogram(values, bins)[0].astype(float), 2)
    top = 1 + np.flatnonzero((density[1:-1] >= density[:-2]) & (density[1:-1] > density[2:]))
    chosen = []
    for i in top[np.argsort(-density[top])]:
        if all(abs(i - j) > 0.1 / 0.004 for j in chosen):
            chosen.append(i)
    return np.sort(start + 0.004 * (np.array(chosen[:2]) + 0.5))


def report(real, simulated):
    print(f'{"":28s}{"beams":>13s}{"real, m":>9s}{"LunaSIM":>9s}{"off, cm":>9s}')

    def line(name, count, a, b):
        print(f'{name:28s}{count:>13s}{a:9.3f}{b:9.3f}{100 * (b - a):9.1f}')

    for name, axis, *box in SURFACES:
        found = [inside(points, axis, *box)[:, axis] for points in (real, simulated)]
        count = f'{len(found[0])}, {len(found[1])}'
        if min(map(len, found)) < 50:
            print(f'{name:28s}{count:>13s}  too few')
        else:
            line(name, count, *map(np.median, found))
    for name, heights in ('sleeve', SLEEVE), ('truss', TRUSS):
        for axis in (0, 1):
            box = (COLUMN[axis], COLUMN[axis + 2]), (COLUMN[1 - axis], COLUMN[3 - axis]), heights
            found = [inside(points, axis, *box)[:, axis] for points in (real, simulated)]
            sides = [two_peaks(f, COLUMN[axis]) for f in found]
            count = f'{len(found[0])}, {len(found[1])}'
            line(f"column's {name}, middle {'xy'[axis]}", count, *(s.mean() for s in sides))
            line(f"column's {name}, width {'xy'[axis]}", '', *(np.ptp(s) for s in sides))


def bed(real, simulated):
    """Between which faces of the ducts the bed lies, and where its middle is. The real ducts
    show best above the soil along them, LunaSIM's lower ones below their top."""
    for axis, along, far in (0, (2.6, 4.7), (6.8, 7.0)), (1, (0.8, 6.2), (4.93, 5.12)):
        for name, points, heights in (
            ('real', real, (0.2, 0.35)),
            ('LunaSIM', simulated, (0.1, 0.2)),
        ):
            faces = []
            for span in (-0.06, 0.06), far:
                hits = inside(points, axis, span, along, heights)[:, axis]
                bins = np.arange(*span, 0.004)
                density = gaussian_filter1d(np.histogram(hits, bins)[0].astype(float), 1.5)
                faces.append(bins[density.argmax()] + 0.002)
            print(
                f'bed along {"xy"[axis]}, {name:8s}{faces[0]:7.3f} to {faces[1]:.3f} m: '
                f'{np.ptp(faces):.3f} long, middle {np.mean(faces):.3f}'
            )


def picture(real, simulated, out):
    """The column from above in each band of heights, 5 cm more to each side."""
    size = round((COLUMN[2] - COLUMN[0]) * SCALE)
    image = np.zeros((size, size * len(BANDS), 3))
    colours = np.array([[255, 150, 30], [40, 130, 255]]) / 255
    for k, heights in enumerate(BANDS):
        for points, colour in zip((real, simulated), colours, strict=True):
            q = inside(points, 0, COLUMN[::2], COLUMN[1::2], heights)
            x, y = ((q[:, :2] - COLUMN[:2]) * SCALE).astype(int).T.clip(0, size - 1)
            count = np.zeros((size, size))
            np.add.at(count, (size - 1 - y, x), 1)
            count = gaussian_filter1d(gaussian_filter1d(count, 0.8, axis=0), 0.8, axis=1)
            shown = np.clip(count / np.percentile(count[count > 0.05], 90), 0, 1) ** 0.6
            image[:, k * size : (k + 1) * size] += shown[..., None] * colour
        image[:, k * size] = 0.4
    Image.fromarray((255 * image.clip(0, 1)).astype(np.uint8)).save(out)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    keep = commands.add_parser('sweeps')
    keep.add_argument('bag', type=Path)
    keep.add_argument('out', type=Path)
    compare = commands.add_parser('compare')
    compare.add_argument('run', choices=FRAME_TURN)
    compare.add_argument('sweeps', type=Path)
    compare.add_argument('replay', type=Path)
    compare.add_argument('--picture', type=Path)
    args = parser.parse_args()
    if args.command == 'sweeps':
        keep_sweeps(args.bag, args.out)
        return
    with np.load(args.sweeps) as kept:
        rays = beams(dict(kept), np.load(args.replay), args.run)
    ranges = rays[:, 6], fire_again(rays, args.run)
    real, simulated = (rays[:, :3] + rays[:, 3:6] * r[:, None] for r in ranges)
    report(real, simulated)
    bed(real, simulated)
    if args.picture:
        picture(real, simulated, args.picture)


if __name__ == '__main__':
    main()
