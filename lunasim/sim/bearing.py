"""How hard a shoe can press on uneven ground before the soil gives way."""

import ctypes

import numpy as np

from .. import native
from . import packing
from .belts import SHOE_HALF_WIDTH
from .ground import CELL, COMPACT_DENSITY, COMPACT_REPOSE_SLOPE, RATIO

WIDTH = 2 * SHOE_HALF_WIDTH  # m of the strip that presses
WEIGHT = COMPACT_DENSITY * 9.81  # N/m3
LIBRARY = native.load()
LIBRARY.groundStrength.argtypes = [
    *(ctypes.c_int, ctypes.c_int, ctypes.c_double, *[ctypes.c_void_p] * 5),
    *(ctypes.c_double, ctypes.c_double, ctypes.c_void_p, ctypes.c_double, ctypes.c_double),
    *(ctypes.c_int, ctypes.c_void_p, ctypes.c_void_p),
]
LIBRARY.groundStrength.restype = None


def ground_strength(z, loose, damage, repose, fixed, cells):
    """Pa that each of the cells (rows, columns) bears under a belt: little on top of a bump,
    which its surroundings don't hold together (geometry.h, bearingCapacity)."""
    layers = [np.ascontiguousarray(field, float) for field in (z, loose, damage, repose)]
    solid = np.ascontiguousarray(fixed)
    index = np.ravel_multi_index(cells, z.shape).astype(np.int64)
    strength = np.empty(len(index))
    LIBRARY.groundStrength(
        *(z.shape[1], len(z), CELL, *(layer.ctypes.data for layer in layers), solid.ctypes.data),
        *(COMPACT_REPOSE_SLOPE, RATIO, packing.HEADS.ctypes.data, WEIGHT, WIDTH),
        *(len(index), index.ctypes.data, strength.ctypes.data),
    )
    return strength
