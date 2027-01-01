"""The robot's lower envelope from its CAD: the height of its lowest point
above the belt contact plane over each 1 cm cell of the body frame (x forward,
y left), for the chassis and for the hinged body at a given angle.

Rocks meet the robot through this surface (sim/chassis.rock_contacts), so the
tracks, the frame, LANCE-1's push plate and the raised or lowered trencher or
ladder all touch a rock where the CAD has them. The soil keeps the calibrated
procedural underside (chassis.underside). Of the parts the CAD animates, the
track shoes are left out (the belt loops are in the chassis), and the scoops
are added at every position they reach around the ladder or trencher loop.
"""

import ctypes
from functools import lru_cache

import numpy as np

from .. import native

LIBRARY = native.load()
C_INT, C_DOUBLE, C_POINTER = ctypes.c_int, ctypes.c_double, ctypes.c_void_p
LIBRARY.thinSamples.argtypes = [
    *(C_INT, C_POINTER, C_DOUBLE, C_DOUBLE),
    *(C_INT, C_POINTER),
]
LIBRARY.markSlabs.argtypes = [
    *(C_INT, C_POINTER, C_DOUBLE),
    *(C_DOUBLE, C_DOUBLE, C_DOUBLE, C_DOUBLE, C_DOUBLE, C_INT),
    *(C_INT, C_INT, C_POINTER),
]
LIBRARY.envelopeExtremes.argtypes = [
    *(C_INT, C_POINTER, C_POINTER),
    *[C_DOUBLE] * 5,
    *(C_INT, C_INT, C_POINTER, C_POINTER),
]
LIBRARY.markSlabs.restype = LIBRARY.envelopeExtremes.restype = None

CELL = 0.01
# Body-frame extent of the grid in metres: x from U0, y from -V_HALF.
U0, U1, V_HALF = -1.2, 1.4, 0.6
COLUMNS = round((U1 - U0) / CELL) + 1
ROWS = round(2 * V_HALF / CELL) + 1
# Spacing of the points sampled on each CAD triangle: under a cell's width,
# so every cell under a face receives one.
SAMPLE_M = 0.007
VOXEL_M = 0.004  # of the points kept, one in each
# Angles are cached at this step (rad): 2.5 mm at a metre's reach.
ANGLE_STEP = 0.0025


def sample_points(faces):
    """Points on each triangle, no farther apart than SAMPLE_M along an edge,
    so a large face covers every cell under it."""
    a, b, c = faces[:, :9].reshape(-1, 3, 3).transpose(1, 0, 2)
    edges = (b - a, c - b, a - c)
    longest = np.max([np.linalg.norm(edge, axis=1) for edge in edges], axis=0)
    steps = np.maximum(1, np.ceil(longest / SAMPLE_M)).astype(int)
    points = [a, b, c]
    for n in np.unique(steps[steps > 1]):
        group = steps == n
        i, j = np.mgrid[: n + 1, : n + 1]
        keep = i + j <= n
        s, t = (i[keep] / n)[:, None, None], (j[keep] / n)[:, None, None]
        ga, gb, gc = a[group], b[group], c[group]
        points.append((ga + s * (gb - ga) + t * (gc - ga)).reshape(-1, 3))
    return np.vstack(points)


def thinned(points, voxel=VOXEL_M):
    """One point per voxel: the surface samples overlap heavily, and only the
    envelope's 1 cm resolution matters."""
    cells = np.floor(points / voxel).astype(np.int64)
    cells -= cells.min(0)
    # One integer per voxel: 21 bits per axis is 8 km at 4 mm.
    keys = (cells[:, 0] << 42) | (cells[:, 1] << 21) | cells[:, 2]
    _, first = np.unique(keys, return_index=True)
    return points[np.sort(first)]


def thinned_samples(faces):
    """thinned(sample_points(faces)), without holding all the points: there are
    ten million on the robot."""
    corners = np.ascontiguousarray(faces[:, :9], float)
    capacity = 1 << 18
    while True:
        points = np.empty((capacity, 3))
        count = LIBRARY.thinSamples(
            *(len(corners), corners.ctypes.data, SAMPLE_M, VOXEL_M),
            *(capacity, points.ctypes.data),
        )
        if count <= capacity:
            return points[:count].copy()
        capacity = count


def mark_slabs(faces, slabs, margin, cell, floor, ceiling, slab, num_slabs):
    """Set bit k over each cell of a grid that some of sample_points(faces) lie
    over, between floor + k * slab and the next. The grid starts at -margin."""
    corners = np.ascontiguousarray(faces[:, :9], float)
    LIBRARY.markSlabs(
        *(len(corners), corners.ctypes.data, SAMPLE_M),
        *(margin, cell, floor, ceiling, slab, num_slabs),
        *(*slabs.shape, slabs.ctypes.data),
    )


def extremes(points, pivot=(0.0, 0.0, 0.0), angle=0.0):
    """The lowest and highest z over each grid cell (inf and -inf where no point
    falls), of points pitched by angle and then moved by pivot."""
    points, pivot = np.ascontiguousarray(points, float), np.array(pivot, float)
    lowest, highest = np.empty((2, ROWS, COLUMNS))
    LIBRARY.envelopeExtremes(
        *(len(points), points.ctypes.data, pivot.ctypes.data),
        *(np.cos(angle), np.sin(angle), U0, -V_HALF, CELL),
        *(ROWS, COLUMNS, lowest.ctypes.data, highest.ctypes.data),
    )
    return lowest, highest


@lru_cache(maxsize=1)
def bodies():
    """(chassis points, hinged-body points, pivot, origin offset), or None
    without the CAD. Points are in each body's frame."""
    from . import chute, robot_cad

    cache = robot_cad.ready_cache()
    if cache is None:
        return None
    with np.load(cache) as data:
        chassis_name, hinged_name = list(robot_cad.LINKS)
        chassis = thinned_samples(data[chassis_name])
        hinged = [thinned_samples(data[hinged_name])]
        if 'scoop' in data.files:
            hinged.append(scoop_sweep(sample_points(data['scoop'].astype(float))))
        hinged = thinned(np.vstack([*hinged, thinned_samples(chute.solid())]))
        pivot = data['pivot'][:3].astype(float)
    return chassis, hinged, pivot, robot_cad.ORIGIN_OFFSET


def scoop_sweep(scoop, per_scoop=4):
    """The scoop's points at every place it reaches around the loop, in the
    hinged body's frame, posed as moving_cad places them."""
    from scipy.spatial.transform import Rotation

    from . import moving_cad

    count = moving_cad.NUM_SCOOPS * per_scoop
    swept = []
    for y in np.atleast_1d(moving_cad.SCOOP_Y):
        pos, theta = moving_cad.loop(moving_cad.LADDER, 0.0, count, y)
        pitch = np.pi / 2 - theta + moving_cad.SCOOP_PITCH
        matrices = Rotation.from_euler('y', pitch[:, None]).as_matrix()
        swept.append((scoop @ matrices.transpose(0, 2, 1) + pos[:, None, :]).reshape(-1, 3))
    return np.vstack(swept)


@lru_cache(maxsize=1)
def chassis_envelope():
    chassis, _, _, offset = bodies()
    return extremes(chassis)[0] + offset


@lru_cache(maxsize=256)
def hinged_envelope(step):
    """The hinged body at angle step * ANGLE_STEP about the pivot (pitch, as
    robot_cad.attach poses it)."""
    return hinged_extremes(step)[0]


def hinged_extremes(step):
    _, hinged, pivot, offset = bodies()
    lowest, highest = extremes(hinged, pivot, step * ANGLE_STEP)
    return lowest + offset, highest + offset


@lru_cache(maxsize=1)
def chassis_top():
    chassis, _, _, offset = bodies()
    return extremes(chassis)[1] + offset


@lru_cache(maxsize=256)
def whole_envelope(step):
    return np.minimum(chassis_envelope(), hinged_envelope(step))


def available():
    return bodies() is not None


@lru_cache(maxsize=256)
def lowest_point(step):
    """Of the whole robot, above the contact plane."""
    return whole_envelope(step).min()


def may_reach(u, v, height, angle):
    """Whether something that stands height (m) above the contact plane at body
    coordinates (u, v) could be higher than envelope there: a quick test that
    is never wrongly false."""
    inside = (abs(u - U0 - (COLUMNS - 1) * CELL / 2) <= COLUMNS * CELL / 2) & (
        abs(v) <= V_HALF + CELL
    )
    return inside & (height > lowest_point(round(angle / ANGLE_STEP)))


def envelope(u, v, angle):
    """The robot's lowest point above the contact plane at body coordinates
    (u, v) m, with the hinged body at angle rad; inf where the robot has
    nothing."""
    grid = whole_envelope(round(angle / ANGLE_STEP))
    col = np.rint((np.asarray(u) - U0) / CELL).astype(int)
    row = np.rint((np.asarray(v) + V_HALF) / CELL).astype(int)
    inside = (row >= 0) & (row < ROWS) & (col >= 0) & (col < COLUMNS)
    out = np.full(np.shape(u), np.inf)
    out[inside] = grid[row[inside], col[inside]]
    return out


@lru_cache(maxsize=64)
def cells(step):
    """Every cell the robot covers in plan, with the hinged body at angle
    step * ANGLE_STEP: body coordinates u, v (m) and the lowest and highest
    points above the contact plane, as four arrays."""
    grid = whole_envelope(step)
    top = np.maximum(chassis_top(), hinged_extremes(step)[1])
    row, col = np.nonzero(np.isfinite(grid))
    return U0 + col * CELL, row * CELL - V_HALF, grid[row, col], top[row, col]
