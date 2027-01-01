"""Soil that comes to rest away from the usual slides: where a dump or the robot
left it beyond the patch that follows the robot, and in gaps too narrow for it
to slide out of."""

import ctypes

import numpy as np
from scipy.ndimage import binary_dilation, distance_transform_edt

from ..parameters import value
from . import fields, packing
from .belts import BELT_HEIGHT
from .fields import LIBRARY, blur, box_around, in_open_squares, true_cells
from .ground import CELL, COMPACT_REPOSE_SLOPE, FLOOR, LOOSE_REPOSE_SLOPE, RATIO

LIBRARY.slump.argtypes = [
    *(ctypes.c_int, ctypes.c_int, ctypes.c_double, *[ctypes.c_void_p] * 3),
    *(ctypes.c_int, ctypes.c_double, ctypes.c_void_p, *[ctypes.c_double] * 4),
    *(ctypes.c_void_p, ctypes.c_double, ctypes.c_void_p, ctypes.c_void_p),
]
LIBRARY.slump.restype = None
LIBRARY.spillTargets.argtypes = [
    *(ctypes.c_int, ctypes.c_int, ctypes.c_void_p, ctypes.c_void_p),
    *(ctypes.c_int, ctypes.c_int, *[ctypes.c_void_p] * 5),
]

RELAXATION_SWEEPS = value('soil', 'relaxation_sweeps_per_tick')
MOVED_M = 1e-6  # a slide moves more than this, or has ended
RELAXATION_REACH = 3  # cells around moving soil that it may set off
GAP_CELLS = 11  # an open square this wide lets soil slide out
SPILL_CELLS = 5  # spread of what spills out of a gap
SPILLING_M = 0.001  # less than this stays in it
SEARCHED = 1024  # cells whose nearest open ground is looked for one by one


def relax(z, L, lock, passes, damage=None, returned=None, repose=LOOSE_REPOSE_SLOPE):
    """Let the soil slide until it rests. repose is loose soil's steepest slope,
    for all cells or for each."""
    broken = np.ascontiguousarray(damage) if damage is not None else np.zeros_like(z, order='C')
    recut = np.ascontiguousarray(returned) if returned is not None else np.zeros_like(z, order='C')
    a, b, c = map(np.ascontiguousarray, (z, L, lock))
    slope = np.ascontiguousarray(np.broadcast_to(repose, z.shape), dtype=float)
    LIBRARY.slump(
        *(a.shape[1], len(a), CELL, a.ctypes.data, b.ctypes.data, c.ctypes.data, passes, FLOOR),
        slope.ctypes.data,
        *(
            COMPACT_REPOSE_SLOPE,
            RATIO,
            packing.MIX,
            packing.FALL,
            packing.HEADS.ctypes.data,
            packing.SETTLE_SHARE,
        ),
        broken.ctypes.data,
        recut.ctypes.data,
    )
    z[:], L[:] = a, b
    if damage is not None:
        damage[:] = broken
    if returned is not None:
        returned[:] = recut


class Slides:
    """The cells whose soil has moved and may slide on."""

    def __init__(self, shape):
        self.moving = np.zeros(shape, bool)

    def landed(self, rows, cols):
        """Soil came down on these cells."""
        self.moving[rows, cols] = True

    def follow(self, arena, patch, before):
        """Note what this tick moved in the robot's patch, which slides there
        for as long as the robot stays, and let the soil beyond it slide."""
        beyond = self.moving.copy()
        beyond[patch] = False
        self.moving[patch] = abs(arena.z[patch] - before) > MOVED_M
        if beyond.any():
            self.slide(arena, box_around(beyond, RELAXATION_REACH), beyond, patch)

    def slide(self, arena, box, beyond, patch):
        """One tick of slides around the cells that moved. The rest of the box
        stays as it is: nothing has touched it."""
        z = arena.z[box]
        before = z.copy()
        still = ~binary_dilation(beyond[box], iterations=RELAXATION_REACH)
        relax(
            z,
            arena.loose[box],
            standing_cells(arena, box) | still,
            RELAXATION_SWEEPS,
            arena.damage[box],
            arena.returned[box],
            arena.repose[box],
        )
        within = self.moving[patch].copy()
        self.moving[box] = abs(z - before) > MOVED_M
        self.moving[patch] |= within


def standing_cells(arena, patch):
    """Cells no soil slides into: obstacles, and where the robot stands in
    the soil. Only columns near the surface are sealed, so a hanging track
    can still bridge a flowing bank. Soil that slid under the hull would only
    be cleared out again on the next tick, and pile up beside it."""
    near = arena.nearby
    # Ahead, the trench and the ruts need the soil that falls back in.
    working = arena.active_cut or abs(arena.chassis.speed) + abs(arena.chassis.turn) > 0.001
    return fields.standing_cells(
        *(arena.z[patch], arena.fixed[patch]),
        *(near.plane(arena, patch), near.underside(arena, patch)),
        *(near.coordinates(arena, patch)[0], near.belts(arena, patch)),
        *(0.035, bool(working)),
    )


def break_bonds(arena, patch):
    """Soil that lies above the lowest the ground has been was moved there.
    Pressing it packs it but does not bond it to a bank that could stand."""
    z, bed, damage = arena.z[patch], arena.bed[patch], arena.damage[patch]
    np.minimum(bed, z, out=bed)
    moved = z - bed - (1 - RATIO) * arena.loose[patch]  # compact-equivalent metres
    np.maximum(damage, moved, out=damage)


def nearest(roomy, belts, rows, cols):
    """For each cell in rows and cols: the distance (cells) to the nearest of the
    roomy cells, its row and column, and whether a belt is within GAP_CELLS."""
    if len(rows) <= SEARCHED:
        found = np.empty((2, len(rows)), np.int32)
        beside = np.empty(len(rows), bool)
        cells = rows.astype(np.int32), cols.astype(np.int32)
        pointers = (*cells, *found, beside)
        if LIBRARY.spillTargets(
            *(roomy.shape[1], len(roomy), roomy.ctypes.data, belts.ctypes.data),
            *(GAP_CELLS, len(rows), *(array.ctypes.data for array in pointers)),
        ):
            return np.sqrt((rows - found[0]) ** 2 + (cols - found[1]) ** 2), *found, beside
    # Many cells, or some deep in a gap: distances from everywhere are quicker.
    distance, found = distance_transform_edt(~roomy, return_indices=True)
    beside = binary_dilation(belts, iterations=GAP_CELLS)
    return (*(field[rows, cols] for field in (distance, *found, beside)),)


def spill(arena, patch, solid):
    """Soil squeezed into a gap between solid parts, such as a belt and a rock,
    finds no way out along the ground and would rise in a fin. It stands no
    higher than loose soil heaps up from the nearest open ground, nor than the
    belt it leans on: the rest spills over to that ground."""
    belts = arena.nearby.belts(arena, patch)
    free = ~(solid | belts)
    roomy = in_open_squares(free, GAP_CELLS)
    z, loose = arena.z[patch], arena.loose[patch]
    rows, cols = true_cells(free & ~roomy & (loose > SPILLING_M) & (z - FLOOR > SPILLING_M))
    if not len(rows) or not roomy.any():
        return
    distance, *open_ground, beside_belt = nearest(roomy, np.ascontiguousarray(belts), rows, cols)
    height = z[rows, cols]
    top = z[tuple(open_ground)] + LOOSE_REPOSE_SLOPE * CELL * distance
    # Beside a belt it falls over the belt's upper run at the latest.
    run = arena.nearby.plane(arena, patch)[rows, cols] + BELT_HEIGHT
    top = np.where(beside_belt, np.minimum(top, run), top)
    excess = np.minimum(height - top, height - FLOOR)
    # Only what is loose gives way: a firm bank beside a rock stands.
    excess = np.minimum(excess, loose[rows, cols])
    over = excess > SPILLING_M
    if not over.any():
        return
    source = rows[over], cols[over]
    depth = excess[over]
    removed = packing.removed(loose[source], depth, z[source] - FLOOR)
    z[source] -= depth
    loose[source] -= removed
    moved = packing.transfer(
        arena.damage[patch],
        arena.returned[patch],
        source,
        depth,
        removed,
        0.0,
        z[source] - FLOOR - (1 - RATIO) * loose[source],
    )
    # Each cell's share falls off around the open ground closest to it.
    beside = np.zeros_like(z)
    np.add.at(beside, tuple(index[over] for index in open_ground), depth)
    share = blur(beside, SPILL_CELLS) * roomy
    share /= share.sum()
    layers = (arena.z, arena.loose, arena.damage, arena.returned, arena.deposits['track'])
    for field, amount in zip(layers, (*moved, moved[0]), strict=True):
        field[patch] += amount.sum() * share
    arena.peak[patch][share * depth.sum() > 0.0005] = 0
    arena.peak[patch][source] = 0
