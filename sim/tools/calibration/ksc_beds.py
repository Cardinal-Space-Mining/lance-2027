"""Build the arena files of the beds LANCE-2 met at KSC 2026
(lunasim/arenas/beds/): the soil's surface, the boulders, the divider's
stones and how loose the ground was, before the robot changed any of it.

    python tools/calibration/ksc_beds.py r1_surface.npz REPLAY.npz --run r1 \\
        --labels labels/ground-feel/labels.json --out lunasim/arenas/beds

r1_surface.npz is ksc_surface.py's output, REPLAY.npz ksc_replay.py's for the
run: it holds the robot's path. LABELS are the driver's ratings.
"""

import argparse
import json
import sys
from pathlib import Path

import numpy as np
from scipy import ndimage

sys.path.insert(0, str(Path(__file__).resolve().parent))
from ksc_surface import CELL, TICK_S, arena_frame, smoothed  # noqa: E402
from looseness_map import CELL_M, ratings  # noqa: E402

from lunasim.sim.arena import Arena  # noqa: E402

# Stones in the scans, checked against the livestream before each start and
# rocklabel's labels (labels/rocks/): roughly where each one's top is (m) or, where
# the scans run several together, [x, y, length, width, height above the soil, yaw].
BOULDERS = {
    'r1': [
        (2.22, 2.06), (4.35, 2.77), (4.28, 4.36), (6.23, 2.63),
        # Against the west wall.
        [0.30, 2.29, 0.30, 0.24, 0.17, 2.6],
        # Four in a row beside the column, the last one long and leaning.
        [2.80, 3.42, 0.24, 0.18, 0.13, 1.2], [2.83, 3.27, 0.17, 0.13, 0.11, 0.3],
        [2.81, 3.05, 0.23, 0.20, 0.17, 1.7], [2.83, 2.86, 0.30, 0.14, 0.17, 0.4],
        # Small ones leaning on the bigger.
        [4.40, 4.42, 0.14, 0.11, 0.10, 0.8], [6.37, 2.56, 0.15, 0.12, 0.10, 0.5],
        [2.04, 2.14, 0.18, 0.12, 0.06, 0.1],
    ],
    'r2': [
        (2.24, 2.08), (5.53, 2.57), (6.24, 2.60), (4.33, 4.27),
        # Against the west wall, before the post in the north wall, a lower one.
        [0.28, 2.31, 0.34, 0.25, 0.16, 1.9], [2.80, 4.50, 0.38, 0.24, 0.19, 2.9],
        [5.72, 2.66, 0.24, 0.18, 0.11, 0.2],
    ],
}  # fmt: skip
DIVIDER = {
    'r1': [(3.05, 0.49), (3.05, 0.97), (3.11, 1.49), (3.16, 2.02)],
    'r2': [(3.18, 0.38), (3.24, 0.85), (3.24, 1.43), (3.17, 2.06)],
}
LABELS = {'r1': 'KSC 2026 run 1', 'r2': 'KSC 2026 run 2'}
# Smoothed over the first; over the second where that changes less than the scans
# can tell, for the ripples left there are the LiDAR's rings.
SMOOTHING_CELLS, SMOOTHER_CELLS, TELL_M = 1.2, 3.5, 0.004
STONE_REACH_M = 0.30
SOIL_AROUND_M = 0.06  # of a stone, raised by the smoothing
STRUCTURE_AROUND_M = 0.14
# What stands this high on less than this width is no soil: the survey rods, the
# line between them, stray echoes.
NARROW_M, STANDS_M = 0.14, 0.015
# Within this distance of the bed's edge, what stands higher than this is the
# walls' foot, and this much around it with it (m).
EDGE_M, EDGE_HEIGHT_M, EDGE_AROUND_M = 0.16, 0.03, 0.05
HIGHEST_SOIL_M = 0.07  # over the bed around it; what is higher is stone or structure
SMALLEST_BURIED = 0.25  # share of a stone's height below the soil: a guess
UNTOUCHED_S = 30.0  # after the robot first comes near, ratings still tell how a spot was
NEAR_M = 0.5


def cells(metres):
    return round(metres / CELL)


def without(height, hole):
    """height with the hole filled as a membrane from its edge."""
    near = ndimage.distance_transform_edt(hole, return_distances=False, return_indices=True)
    filled = height[tuple(near)]
    for sigma in (12, 6, 3, 1.5):
        for _ in range(16):
            filled = np.where(hole, ndimage.gaussian_filter(filled, sigma), height)
    return filled


def ground_level(height, covered):
    """The bed around the stones: a low percentile within a metre."""
    coarse = np.where(covered, np.median(height[~covered]), height)[::2, ::2]
    level = ndimage.percentile_filter(coarse, 30, size=19)
    at = np.mgrid[: height.shape[0], : height.shape[1]] / 2
    level = ndimage.map_coordinates(level, at, order=1, mode='nearest')
    return ndimage.gaussian_filter(level, 4)


def disc(radius_m):
    y, x = np.mgrid[-cells(radius_m) : cells(radius_m) + 1, -cells(radius_m) : cells(radius_m) + 1]
    return np.hypot(x, y) <= radius_m / CELL


def record(x, y, length, width, exposed, yaw):
    height = exposed / (1 - SMALLEST_BURIED)
    values = dict(x=x, y=y, length=length, width=width, height=height, yaw=yaw)
    return {name: round(float(v), 2) for name, v in values.items()} | dict(embed=SMALLEST_BURIED)


def scanned_stone(above, top, others, x, y):
    """The stone peaking near top, as wide as at half its height."""
    near = np.hypot(x - top[0], y - top[1])
    mine = near < np.min([np.hypot(x - o[0], y - o[1]) for o in others], axis=0)
    peak = np.percentile(above[near < 0.06], 80)
    region, _ = ndimage.label(mine & (near < STONE_REACH_M) & (above > 0.5 * peak))
    j, i = np.unravel_index(np.argmax(np.where(near < 0.06, above, 0)), above.shape)
    region = region == region[j, i]
    points = np.c_[x[region], y[region]]
    middle = points.mean(axis=0)
    _, axes = np.linalg.eigh(np.cov((points - middle).T))
    # The sides of an even oval are four standard deviations apart.
    size = 4 * ((points - middle) @ axes).std(axis=0)[::-1]
    yaw = np.arctan2(axes[1, 1], axes[0, 1])
    return record(*middle, *size, np.percentile(above[region], 93), yaw)


def footprint(stone, x, y, margin):
    c, s = np.cos(stone['yaw']), np.sin(stone['yaw'])
    dx, dy = x - stone['x'], y - stone['y']
    along, across = c * dx + s * dy, c * dy - s * dx
    size = stone['length'] / 2 + margin, stone['width'] / 2 + margin
    return (along / size[0]) ** 2 + (across / size[1]) ** 2 < 1


def first_reached(path, x, y):
    """Seconds until the robot first came near each cell."""
    first = np.full(x.shape, np.inf)
    for tick in range(0, len(path), 20):
        near = np.hypot(x - path[tick, 0], y - path[tick, 1]) < NEAR_M
        first[near] = np.minimum(first[near], tick * TICK_S)
    return first


def looseness(labels, run, first):
    """The driver's ratings of ground that had not been worked yet, NaN elsewhere."""
    untouched = []
    for patch in json.loads(Path(labels).read_text())['patches']:
        j, i = cells(patch['y']), cells(patch['x'])
        if patch['run'] == run and patch['t'] < first[j, i] + UNTOUCHED_S:
            untouched.append(patch)
    print(run, 'ratings of untouched ground', len(untouched))
    return ratings(untouched)


def structure_near():
    """The walls and the column, with a margin."""
    solid = Arena(7, 0, []).structure
    return ndimage.binary_dilation(solid, iterations=round(100 * STRUCTURE_AROUND_M))[::2, ::2]


def build(args):
    with np.load(args.surface) as scans, np.load(args.replay) as replay:
        height, unseen = smoothed(scans['height'], scans['count'], SMOOTHING_CELLS)
        smoother, _ = smoothed(scans['height'], scans['count'], SMOOTHER_CELLS)
        path = arena_frame(replay, args.run)[2]
    y, x = np.mgrid[: height.shape[0], : height.shape[1]] * CELL
    walls = structure_near()
    narrow = height - ndimage.grey_opening(height, footprint=disc(NARROW_M / 2)) > STANDS_M
    level = ground_level(height, walls | unseen)
    above = np.where(walls | unseen, 0, height - level)
    tops = BOULDERS[args.run] + DIVIDER[args.run]
    stones = [
        record(*top)
        if isinstance(top, list)
        else scanned_stone(above, top, tops[:k] + tops[k + 1 :], x, y)
        for k, top in enumerate(tops)
    ]
    edge = np.minimum(np.minimum(x, x[0, -1] - x), np.minimum(y, y[-1, 0] - y)) < EDGE_M
    foot = (edge & (above > EDGE_HEIGHT_M)) | (above > HIGHEST_SOIL_M)
    foot = ndimage.binary_dilation(foot, iterations=cells(EDGE_AROUND_M))
    covered = walls | unseen | foot | ndimage.binary_dilation(narrow, iterations=2)
    for stone in stones:
        covered |= footprint(stone, x, y, SOIL_AROUND_M)
    height, smoother = without(height, covered), without(smoother, covered)
    change = ndimage.uniform_filter(abs(height - smoother), 5)
    surface = smoother + (height - smoother) * np.clip(change / TELL_M - 0.5, 0, 1)
    rated = looseness(args.labels, args.run, first_reached(path, x, y))
    count = len(BOULDERS[args.run])
    name = f'ksc26_run{args.run[1]}'
    args.out.mkdir(parents=True, exist_ok=True)
    kept = np.rint(1000 * surface).astype(np.int16)
    np.savez_compressed(args.out / f'{name}.npz', surface_mm=kept)
    bed = dict(
        format='lunasim-bed',
        format_version=1,
        name=name,
        label=LABELS[args.run],
        about="The bed as LANCE-2 met it, from the LiDAR's sweeps and the driver's ratings of "
        "the run: tools/calibration/ksc_beds.py. Metres and radians in the arena's frame",
        surface_cell_m=CELL,
        start=[round(float(v), 3) for v in path[0, :3]],
        boulders=stones[:count],
        divider=stones[count:],
        looseness=dict(
            cell_m=CELL_M,
            ratings=[[None if np.isnan(v) else round(float(v), 1) for v in row] for row in rated],
        ),
    )
    (args.out / f'{name}.json').write_text(json.dumps(bed, indent=1) + '\n')
    for stone in stones:
        print(stone)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument('surface', type=Path)
    parser.add_argument('replay', type=Path)
    parser.add_argument('--run', choices=LABELS, required=True)
    parser.add_argument('--labels', type=Path, required=True)
    parser.add_argument('--out', type=Path, required=True)
    build(parser.parse_args())
