"""Beds measured at a competition (lunasim/arenas/beds/), to start on instead of
the hand-placed scene's or a generated layout's.

Each is the soil's surface, the boulders, the divider's stones and how loose the
driver found the ground, before the robot changed any of it.
tools/calibration/ksc_beds.py builds them; docs/layouts.md describes them.
"""

import functools
import json
from pathlib import Path
from types import MappingProxyType

import numpy as np
from scipy.ndimage import gaussian_filter, map_coordinates

BEDS_DIR = Path(__file__).resolve().parent.parent / 'arenas' / 'beds'
TRAMPLED = 0.9  # share of both beds under boot prints in the livestream, by eye
HOLLOW_WITHIN, HOLLOW_M = 0.45, 0.035  # a pit lies this far below the bed around it


def names():
    return sorted(path.stem for path in BEDS_DIR.glob('*.json'))


@functools.lru_cache
def read(name):
    """A bed file's contents, not to be changed: x, y and yaw in the arena's
    frame (m, rad)."""
    return MappingProxyType(json.loads((BEDS_DIR / f'{name}.json').read_text()))


def label(name):
    return read(name)['label']


def surface(name, x, y):
    """The soil's height (m) at x, y."""
    with np.load(BEDS_DIR / f'{name}.npz') as kept:
        height = kept['surface_mm'] / 1000
    cell = read(name)['surface_cell_m']
    return map_coordinates(height, [y / cell, x / cell], order=1, mode='nearest')


def looseness(name, elsewhere):
    """The driver's ratings, with those of the venue file where this run's
    ground was not rated."""
    rated = read(name)['looseness']
    if rated['cell_m'] != elsewhere['cell_m']:
        raise ValueError(f"{name}: its ratings and the venue's need cells of one size")
    mine = np.array(rated['ratings'], float)
    filled = np.where(np.isnan(mine), elsewhere['ratings'], mine)
    return dict(cell_m=rated['cell_m'], ratings=filled.tolist())


def pits(z, cell_m):
    """The cells that lie in a pit."""
    return z < gaussian_filter(z, HOLLOW_WITHIN / cell_m, mode='nearest') - HOLLOW_M
