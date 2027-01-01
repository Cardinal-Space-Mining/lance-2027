"""Turn the driver's painted ground ratings (csm-dev, labels/ground-feel) into
the coarse looseness grid of an arena file. Ratings run from 1, hard, to 5,
fluff. Prints the `bed_looseness` entry for lunasim/arenas/ksc.json.

    python tools/calibration/looseness_map.py <labels.json>
"""

import json
import sys

import numpy as np

CELL_M = 0.5
SHAPE = 10, 14  # rows (y), columns (x)
REACH_M = 0.45  # a painted spot speaks for grid points this near
UNPAINTED = 3.0  # what most of the driven ground was rated
# Patches painted before the robot had worked the ground, best source first.
UNTOUCHED = (('r1', 400.0), ('r2', 250.0))


def ratings(patches):
    """Distance-weighted rating at each grid point, NaN where unpainted."""
    rows, cols = np.mgrid[: SHAPE[0], : SHAPE[1]]
    x, y = (cols + 0.5) * CELL_M, (rows + 0.5) * CELL_M
    painted = np.array([[p['x'], p['y'], p['value']] for p in patches], float).reshape(-1, 3)
    distance = np.hypot(x[..., None] - painted[:, 0], y[..., None] - painted[:, 1])
    weight = (distance < REACH_M) / (0.05 + distance**2)
    total = weight.sum(axis=-1)
    with np.errstate(invalid='ignore'):
        return (weight * painted[:, 2]).sum(axis=-1) / total


def main():
    with open(sys.argv[1], encoding='utf-8') as file:
        patches = json.load(file)['patches']
    grid = np.full(SHAPE, np.nan)
    for run, before_s in UNTOUCHED:
        early = ratings([p for p in patches if p['run'] == run and p['t'] < before_s])
        grid = np.where(np.isnan(grid), early, grid)
    grid = np.round(np.nan_to_num(grid, nan=UNPAINTED), 1)
    print(json.dumps({'cell_m': CELL_M, 'ratings': grid.tolist()}))


if __name__ == '__main__':
    main()
