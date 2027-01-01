"""Soil gives way to the robot: what is left inside its belts, hull or tools after
the slides of a tick moves out beside them."""

import numpy as np

from ..parameters import value
from . import fields, packing
from .belts import (
    AXLES,
    BELT_END_COMPLIANCE,
    BELT_END_RISE,
    BELT_FLAT_HALF_LENGTH,
    BELT_HALF_WIDTH,
    CLEAT_PITCH,
    CONTACT_HALF_LENGTH,
)
from .chassis import TRAVEL, belt_envelope
from .ground import CELL, FLOOR, LOOSE_REPOSE_SLOPE, RATIO
from .nearby import window

REACH_CELLS = 84  # around the robot, of what it can stand in
HEADROOM_M = 0.035  # open below the robot, for soil to move into
LEAST_M = 1e-9  # overlap that is only rounding
AT_REST = 0.002  # m/s: a belt whose ends move sideways slower than this doesn't sweep
FIRM_LIFT = value('soil', 'firm_lift_m')
# How strongly spoil lands where the ground holds a steeper face.
LUMPINESS = value('soil', 'repose_unevenness')[2]


def clear_soil(arena, belt_speed=0.0):
    """Resolve residual overlap after the last slump, including rigid belt ends.
    The soil yields: only the contact forces carry the robot."""
    patch = window(arena.pose, REACH_CELLS)
    z, fixed = arena.z[patch], arena.fixed[patch]
    plane = arena.nearby.plane(arena, patch)
    belt = arena.nearby.belts(arena, patch)
    limit = clearance(arena, patch, belt)
    overlap = np.where(fixed, 0.0, z - plane - limit)
    depth = np.clip(overlap, 0.0, np.maximum(0.0, z - FLOOR))
    if not depth.any():
        return
    open_soil = (~fixed) & ~belt & (overlap < -HEADROOM_M)
    if not open_soil.any():
        return
    # A belt pushes loose soil out of its way. Firm ground carries it: some is left in the
    # way, which lifts the rollers in the next tick, unless the belt sweeps more than it rolls.
    firm = np.clip(depth - arena.loose[patch], 0, FIRM_LIFT)
    depth[belt] -= min(1.0, 2 * rolling_share(arena)) * firm[belt]
    depth[depth < LEAST_M] = 0
    if not depth.any():
        return
    if depth[belt].any():
        squeeze_beside_belts(arena, patch, depth, belt, open_soil, belt_speed)
        depth[belt] = 0
        if not depth.any():
            return
        overlap = np.where(fixed, 0.0, z - plane - limit)
        open_soil &= overlap < -HEADROOM_M
        if not open_soil.any():
            return
    push_out(arena, patch, depth, overlap, open_soil, (~fixed) & np.isinf(limit))


def rolling_share(arena):
    """How much of the belts' motion over the ground is rolling (1) and not sweeping sideways
    (0). A belt at rest sweeps nothing, whatever its last trace of a turn."""
    rolling = abs(arena.chassis.speed)
    skid = abs(arena.chassis.turn) * CONTACT_HALF_LENGTH
    return rolling / (rolling + skid) if skid > AT_REST else 1.0


def clearance(arena, patch, belt):
    """How high above the robot's ground plane soil may stand in each cell (m)
    before it is in the robot: infinite where the robot isn't."""
    u, v = arena.nearby.coordinates(arena, patch)
    loose = arena.loose[patch]
    limit = arena.nearby.underside(arena, patch).copy()
    # Include the curved return ends beyond the pressure footprints. Keep
    # a small compliance allowance at the shoes to avoid shaving a new
    # layer off on every static suspension update.
    # A loaded roller moves up relative to the hull when its neighbors
    # lose support. Bound the belt envelope by the loaded roller stroke.
    # Allow the loose cover to close its remaining pore volume.
    share = rolling_share(arena)
    for k, side in enumerate((1, -1)):
        shoes = belt & (side * v > 0)
        along = u[shoes]
        end = np.maximum(0, abs(along) - BELT_FLAT_HALF_LENGTH)
        # Tension spans a gap between rollers. A shoe crossing the lip
        # can ride up to the loaded end of that span until the stroke
        # runs out. Lateral skid breaks this support during a pivot.
        stroke = arena.chassis.offset[k]
        span = np.clip(-stroke.min() / TRAVEL, 0, 1)
        rise = span * share * np.maximum(0, stroke.max() - (1 - RATIO) * loose[shoes])
        # Rolling, a belt lays its shoes down on the soil: the ground
        # pushes the rollers up instead of being planed off.
        laid = share * np.maximum(0, np.interp(along, AXLES, stroke))
        end = np.maximum(BELT_END_RISE * end, belt_envelope(along, v[shoes]))
        limit[shoes] = np.minimum(limit[shoes], BELT_END_COMPLIANCE + end + np.maximum(rise, laid))
    # The soil carries a belly that rests on it, and stopped teeth, by its springs. Keep the
    # compliant surface under them, or their weight would mill a hole.
    resting = np.isfinite(limit) & ~belt
    if arena.active_cut:
        resting &= limit > 0
    limit[resting] += packing.MIX
    return limit


def squeeze_beside_belts(arena, patch, depth, belt, open_soil, belt_speed):
    """Squeeze residual shoe penetration into the adjacent track shoulders."""
    # Normalize at each source so a blocked edge cannot redirect soil to
    # another track or the far end of the chassis.
    # Allow for mean lateral sweep between successive grousers. Limit
    # the path to one pitch when a belt pivots with little rotation.
    skid = abs(arena.chassis.turn) * CONTACT_HALF_LENGTH / 2
    sweep = CLEAT_PITCH * skid / max(skid, belt_speed, 1e-12)
    reach = (BELT_HALF_WIDTH + sweep) / CELL
    # No soil comes from or goes beyond the filter's radius.
    near = fields.box_around(belt & (depth > 0), round(2 * reach))
    depth, belt, open_soil = depth[near], belt[near], open_soil[near]
    patch = tuple(
        slice(whole.start + part.start, whole.start + min(part.stop, size))
        for whole, part, size in zip(patch, near, arena.z[patch].shape, strict=True)
    )

    def spread(field):
        return fields.blur(field, reach, round(2 * reach))

    # It lands in lumps: more where the ground holds a steeper face.
    landing = open_soil * (arena.repose[patch] / LOOSE_REPOSE_SLOPE) ** LUMPINESS
    receiving = spread(landing)
    swept = np.where(belt & (receiving > 0), depth, 0.0)
    z, loose = arena.z[patch], arena.loose[patch]
    top = packing.removed(loose, swept, z - FLOOR)
    z -= swept
    loose -= top
    mass = swept - (1 - RATIO) * top
    remaining = z - FLOOR - (1 - RATIO) * loose

    def deposit(field):
        return (
            spread(np.divide(field, receiving, out=np.zeros_like(field), where=receiving > 0))
            * landing
        )

    for tracer in (arena.damage, arena.returned):
        moved = packing.extract(tracer, patch, mass, remaining)
        if moved.any():
            tracer[patch] += deposit(moved)
    heap = deposit(swept)
    z += heap
    loose += deposit(top)
    arena.deposits['track'][patch] += heap
    arena.peak[patch][(swept > 0.001) | (heap > 0.0005)] = 0


def push_out(arena, patch, depth, overlap, open_soil, outside):
    """Take depth (m) of soil out of the hull and heap it on open soil near it, no
    higher than the robot leaves room for: the rest lands outside its outline."""
    z, loose = arena.z[patch], arena.loose[patch]
    cells = np.nonzero(depth)
    dug = depth[cells]
    dug_loose = packing.removed(loose[cells], dug, z[cells] - FLOOR)
    moved = packing.transfer(
        arena.damage[patch],
        arena.returned[patch],
        cells,
        dug,
        dug_loose,
        0.0,
        z[cells] - dug - FLOOR - (1 - RATIO) * (loose[cells] - dug_loose),
    )
    taken, fill, mobile, broken, recut = np.zeros((5, *z.shape))
    for field, amount in zip((taken, fill, mobile, broken, recut), (dug_loose, *moved)):
        field[cells] = amount
    heap = fields.blur(fill, 6) * open_soil
    if not heap.any():
        heap = open_soil.astype(float)
    heap *= fill.sum() / heap.sum()
    # An adjacent plate may have limited headroom. Send any excess
    # beyond the footprint instead of reintroducing an intersection.
    excess = np.maximum(0.0, heap + overlap)
    excess[~open_soil] = 0.0
    if excess.any() and outside.any():
        spread = fields.blur(excess, 10) * outside
        if not spread.any():
            spread = outside.astype(float)
        heap += spread * (excess.sum() / spread.sum()) - excess
    z += heap - depth
    loose += heap * (mobile.sum() / fill.sum()) - taken
    arena.damage[patch] += heap * (broken.sum() / fill.sum())
    arena.returned[patch] += heap * (recut.sum() / fill.sum())
    arena.deposits['hull'][patch] += heap
    arena.peak[patch][(depth > 0.001) | (heap > 0.0005)] = 0
