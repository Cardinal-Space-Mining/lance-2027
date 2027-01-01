"""Work on fields of the bed, a value per cell, by the native library: the same
results as NumPy's and SciPy's, sooner (native/fields.cpp)."""

import ctypes
from functools import lru_cache

import numpy as np

from .. import native

LIBRARY = native.load()
C_INT, C_POINTER, C_SIZE = ctypes.c_int, ctypes.c_void_p, ctypes.c_ssize_t
C_DOUBLE = ctypes.c_double
UNLOADED_M = 0.0005  # of soil on a cell make it forget what pressed it before
LIBRARY.blur.argtypes = [C_INT, C_INT, C_POINTER, C_INT, C_POINTER, C_POINTER]
LIBRARY.openSquares.argtypes = [C_INT, C_INT, C_INT, C_POINTER, C_POINTER]
LIBRARY.addAt.argtypes = [C_INT, C_POINTER, C_POINTER, C_SIZE, C_INT, C_POINTER, C_POINTER]
LIBRARY.underBands.argtypes = [C_SIZE, C_POINTER, C_POINTER, *[C_DOUBLE] * 4, C_POINTER]
LIBRARY.slumpMask.argtypes = [
    *(C_INT, C_INT, C_INT, C_POINTER, C_POINTER, C_POINTER, C_POINTER, C_POINTER, C_POINTER),
    *(C_DOUBLE, ctypes.c_bool, C_POINTER),
]
LIBRARY.scatterSoil.argtypes = [*[C_INT] * 5, *[C_POINTER] * 15, C_DOUBLE]
LIBRARY.scatterSoil.restype = C_INT
for function in (
    *(LIBRARY.blur, LIBRARY.openSquares, LIBRARY.addAt),
    *(LIBRARY.underBands, LIBRARY.slumpMask),
):
    function.restype = None


def true_cells(mask):
    """np.nonzero of a grid, which NumPy finds many times faster in one row."""
    return np.divmod(np.flatnonzero(mask), mask.shape[1])


def under_bands(u, v, half_gauge, half_width, rear, front):
    """The points under two bands along the robot, half_gauge to either side."""
    along, across = np.ascontiguousarray(u, float), np.ascontiguousarray(v, float)
    if along.shape != across.shape:
        raise ValueError('expected both coordinates of each point')
    mask = np.empty(along.shape, bool)
    LIBRARY.underBands(
        *(mask.size, along.ctypes.data, across.ctypes.data),
        *(half_gauge, half_width, rear, front, mask.ctypes.data),
    )
    return mask


def standing_cells(z, fixed, plane, limit, u, belts, headroom, behind):
    """The rigid cells and those where the robot stands in the soil: a belt, or
    the hull (limit, above the plane), if behind only behind its middle."""
    stride = fixed.strides[0]
    if z.strides != (8 * stride, 8) or fixed.strides != (stride, 1):
        raise ValueError('expected matching windows of the arena layers')
    under = [np.ascontiguousarray(field) for field in (plane, limit, u, belts)]
    if any(field.shape != z.shape for field in (*under, fixed)):
        raise ValueError('the robot does not cover the soil')
    mask = np.empty(z.shape, bool)
    LIBRARY.slumpMask(
        *(z.shape[1], len(z), stride, z.ctypes.data),
        *(field.ctypes.data for field in under),
        *(fixed.ctypes.data, headroom, behind, mask.ctypes.data),
    )
    return mask


def scatter(layers, rows, cols, shares, moved, reposes=None):
    """Spread soil over cells, which can repeat. moved is the soil of each source
    (bulk, loose, broken, returned; m), and shares, rows and cols tell where it
    goes: one place each, or a row of places. layers are windows of the arena's z,
    loose, damage, returned, deposits and peak. With reposes, the arena's and the
    undisturbed one, the soil also comes to rest at its original slope."""
    shares = np.ascontiguousarray(shares, float)
    rows, cols = (np.ascontiguousarray(index, np.intp) for index in (rows, cols))
    moved = [np.ascontiguousarray(amount, float) for amount in moved]
    if not rows.shape == cols.shape == shares.shape:
        raise ValueError('expected a row, a column and a share for each place')
    if any(amount.shape != shares.shape[:1] for amount in moved):
        raise ValueError('expected one amount for each source')
    layers = [*layers, *(reposes or ())]
    h, w = layers[0].shape
    stride = layers[0].strides[0]
    if any(a.dtype != float or a.shape != (h, w) or a.strides != (stride, 8) for a in layers):
        raise ValueError('expected matching windows of the arena layers')
    pointers = [a.ctypes.data for a in (rows, cols, shares, *moved, *layers)]
    if reposes is None:
        pointers += [None, None]
    places = shares.shape[1] if shares.ndim == 2 else 1
    if not LIBRARY.scatterSoil(w, h, stride // 8, len(shares), places, *pointers, UNLOADED_M):
        raise IndexError('soil destination outside the window')


def box_around(mask, margin):
    """The rows and columns that hold a mask's cells and a margin of others."""
    rows, cols = np.flatnonzero(mask.any(axis=1)), np.flatnonzero(mask.any(axis=0))
    return np.s_[
        max(0, rows[0] - margin) : rows[-1] + margin + 1,
        max(0, cols[0] - margin) : cols[-1] + margin + 1,
    ]


@lru_cache(maxsize=64)
def gaussian(sigma, radius):
    """The weights of a cell and of radius others beside it."""
    weights = np.exp(-0.5 / (sigma * sigma) * np.arange(-radius, radius + 1) ** 2)
    return (weights / weights.sum())[radius:].copy()


def blur(field, sigma, radius=None):
    """scipy.ndimage.gaussian_filter with mode='constant': nothing comes from
    beyond the field. sigma and radius in cells."""
    radius = int(4.0 * sigma + 0.5) if radius is None else radius
    out = np.zeros_like(field)
    if not field.any():
        return out
    box = box_around(field != 0, radius)
    part = np.ascontiguousarray(field[box], float)
    blurred = np.empty_like(part)
    weights = gaussian(float(sigma), radius)
    LIBRARY.blur(
        *(part.shape[1], len(part), part.ctypes.data),
        *(radius, weights.ctypes.data, blurred.ctypes.data),
    )
    out[box] = blurred
    return out


def in_open_squares(free, size):
    """The free cells that lie in some square of size cells with nothing in it."""
    free = np.ascontiguousarray(free)
    found = np.empty_like(free)
    LIBRARY.openSquares(free.shape[1], len(free), size, free.ctypes.data, found.ctypes.data)
    return found


def add_at(fields, rows, cols, amounts):
    """np.add.at(field, (rows, cols), amount) for each field, all parts of
    arrays of one shape, and its amount."""
    shape = np.broadcast_shapes(np.shape(rows), np.shape(cols))
    rows, cols = (np.ascontiguousarray(np.broadcast_to(i, shape), np.intp) for i in (rows, cols))
    if not rows.size:
        return
    size = fields[0].shape
    if rows.min() < 0 or cols.min() < 0 or rows.max() >= size[0] or cols.max() >= size[1]:
        raise IndexError(f'cells outside a field of {size}')
    strides = {field.strides for field in fields}
    if len(strides) > 1 or any(field.dtype != float or field.shape != size for field in fields):
        raise ValueError('expected fields of one shape and layout')
    ((row_bytes, value_bytes),) = strides
    if value_bytes != 8:
        raise ValueError('expected rows of neighbouring values')
    amounts = [np.ascontiguousarray(np.broadcast_to(a, shape), float) for a in amounts]
    LIBRARY.addAt(
        len(fields),
        (C_POINTER * len(fields))(*(field.ctypes.data for field in fields)),
        (C_POINTER * len(fields))(*(amount.ctypes.data for amount in amounts)),
        *(row_bytes // 8, rows.size, rows.ctypes.data, cols.ctypes.data),
    )
