"""What the cameras need to colour a surface (native/surface.h), gathered from
the arena for the CPU and CUDA renderers alike."""

import ctypes as ct
from dataclasses import dataclass

import numpy as np

from .. import native
from ..robot import panels
from ..sim import geology
from ..sim.belts import CLEAT_LENGTH, CLEAT_PITCH
from ..sim.ground import rotation
from ..sim.mechanism import PIVOT

C_POINTER, C_INT = ct.c_void_p, ct.c_int
SKY_REACH = 34  # cells, as in surface.h
CLEATS = CLEAT_PITCH, CLEAT_LENGTH
LIB = native.load()


class Look(ct.Structure):
    """native/surface.h Look, field by field."""

    _fields_ = [
        *((name, ct.c_void_p) for name in
          ('bed', 'tint', 'sky', 'finish', 'pigments', 'paints', 'lamps', 'sheets')),
        ('eye', ct.c_double * 3),
        ('sheets_middle', ct.c_double * 3),
        ('sheets_reach', ct.c_double),
        *((name, ct.c_double * 3) for name in ('load_origin', 'load_x', 'load_y', 'load_z')),
        *((name, ct.c_double) for name in
          ('load_travel', 'lamp_power', 'sky_power', 'cleat_pitch', 'cleat_length')),
        ('w', ct.c_int),
        ('h', ct.c_int),
        ('num_sheets', ct.c_int),
    ]  # fmt: skip


LIB.paint.argtypes = [
    ct.POINTER(Look), C_INT, C_POINTER, C_POINTER, C_POINTER, C_POINTER, C_POINTER, C_POINTER,
    C_POINTER, C_INT,
]  # fmt: skip
LIB.paint.restype = None
LIB.skyShares.argtypes = [
    C_POINTER, C_POINTER, C_INT, C_INT, C_INT, C_INT, C_INT, C_INT, C_POINTER, C_INT,
]  # fmt: skip
LIB.skyShares.restype = None


@dataclass
class Lighting:
    """The arena's light for one picture: a seed moves the lamps and sets the
    exposure a little, so that recordings don't all share one light."""

    lamps: np.ndarray  # positions
    exposure: float
    pigments: np.ndarray  # one colour per rock, from 1, then one per stone in the soil


def lighting(a):
    rng = np.random.default_rng([a.seed, 21])
    lamps = np.array(a.env['lights'], float)
    lamps[:, :2] += rng.uniform(-0.55, 0.55, (len(lamps), 2))
    pigments = geology.pigments(rng, len(a.rocks) + 1)
    if a.stones:
        rng_stones = np.random.default_rng([a.seed, 22])
        greyer = geology.pigments(rng_stones, len(a.stones))
        greyer = (greyer + greyer.mean(axis=1, keepdims=True)) / 2
        pigments = np.vstack([pigments, greyer])
    return Lighting(lamps, rng.uniform(0.92, 1.08), pigments)


def look(a, eye, buffers):
    """The Look of arena a from a camera at eye, its arrays at the addresses in
    buffers."""
    rows, cols = a.z.shape
    hinge, axes = a.base + a.R @ PIVOT, a.R @ rotation(0, a.rig.angle)
    result = Look(**buffers, load_travel=a.rig.belt, w=cols, h=rows)
    result.load_origin[:] = hinge
    result.load_x[:], result.load_y[:], result.load_z[:] = axes.T
    result.lamp_power, result.sky_power = a.env['light']
    result.cleat_pitch, result.cleat_length = CLEATS
    result.eye[:] = eye
    sheets, result.sheets_middle[:], result.sheets_reach = panels.clear_sheets(a.rig.cover)
    result.num_sheets = len(sheets) if buffers['sheets'] else 0
    return result


def horizon(a):
    """What hides the sky from the bed: the higher of soil and rock."""
    return np.maximum(a.z, a.rock_top).astype(np.float32)


def sky(a, threads):
    """The share of the sky each cell of the bed sees.

    The CPU cameras need it every frame but the terrain changes little between
    frames, so it is kept on the arena and worked out again only within reach
    of the cells that changed. Each cell depends on the terrain alone, so the
    result equals a full recompute exactly."""
    surface, bed = horizon(a), a.z.astype(np.float32)
    rows, cols = surface.shape
    kept = getattr(a, 'sky_cache', None)
    if kept is None or kept[0].shape != surface.shape:
        shares, window = np.empty_like(surface), (0, 0, cols, rows)
    else:
        before, bed_before, shares = kept
        changed_rows, changed_cols = np.nonzero((before != surface) | (bed_before != bed))
        if not len(changed_rows):
            return shares
        window = (
            max(0, changed_cols.min() - SKY_REACH),
            max(0, changed_rows.min() - SKY_REACH),
            min(cols, changed_cols.max() + 1 + SKY_REACH),
            min(rows, changed_rows.max() + 1 + SKY_REACH),
        )
    LIB.skyShares(
        surface.ctypes.data,
        bed.ctypes.data,
        cols,
        rows,
        *map(int, window),
        shares.ctypes.data,
        threads,
    )
    a.sky_cache = surface, bed, shares
    return shares


def clear_sheets(scene):
    """The clear sheets that cover the robot in a scene, or None."""
    sheets = panels.clear_sheets(scene.a.rig.cover)[0]
    return sheets if scene.cad and len(sheets) else None


def pixel_sizes(distance, normals, rays, angle):
    """The size on the surface of the pixel behind each ray (m); angle is what
    a pixel spans (rad). As in kernels.cu render."""
    facing = np.abs(np.einsum('ij,ij->i', normals, rays))
    return (angle * distance / np.sqrt(np.maximum(0.09, facing))).astype(np.float32)


def paint(scene, eye, light, points, normals, rays, ids, pixels, lit, threads):
    """Linear colours of what unit rays from eye hit, on the CPU."""
    a, sheets = scene.a, clear_sheets(scene)
    paints = np.ascontiguousarray(scene.cad[2][9:]) if scene.cad else None
    tint = np.ascontiguousarray(a.color, float)
    bed = np.ascontiguousarray(a.z, np.float32)
    shares = sky(a, threads)
    colors = np.zeros((len(points), 3))
    arrays = [np.ascontiguousarray(x, float) for x in (points, normals, rays)]
    ids = np.ascontiguousarray(ids, np.int32)
    buffers = dict(
        bed=bed.ctypes.data,
        tint=tint.ctypes.data,
        sky=shares.ctypes.data,
        finish=a.finish.cells.ctypes.data,
        pigments=light.pigments.ctypes.data,
        paints=None if paints is None else paints.ctypes.data,
        lamps=light.lamps.ctypes.data,
        sheets=None if sheets is None else sheets.ctypes.data,
    )
    LIB.paint(
        look(a, eye, buffers), len(points), *(x.ctypes.data for x in arrays), ids.ctypes.data,
        pixels.ctypes.data, lit.ctypes.data, colors.ctypes.data, threads,
    )  # fmt: skip
    return colors
