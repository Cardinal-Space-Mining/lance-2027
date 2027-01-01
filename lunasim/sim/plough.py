"""Soil the belts push aside: it gives way under them where it is too loose to
carry them, and their sides act as blades. In a skid turn each end of a belt sweeps
sideways and pushes the loose soil standing above its sole ahead of it, which
leaves a ridge around the turn."""

import numpy as np
from scipy.ndimage import map_coordinates

from ..parameters import value
from . import fields, packing
from .belts import (
    BELT_END_COMPLIANCE,
    BELT_END_RISE,
    BELT_FLAT_HALF_LENGTH,
    BELT_FRONT_X,
    BELT_HALF_WIDTH,
    BELT_HEIGHT,
    BELT_REAR_X,
    CLEAT_HEIGHT,
    CONTACT_HALF_LENGTH,
    HALF_GAUGE,
    SHOE_HALF_WIDTH,
    TURN_CENTER_X,
    U,
)
from .ground import AREA, CELL, FLOOR, LOOSE_DENSITY, LOOSE_REPOSE_SLOPE, RATIO

DIG = value('soil', 'skid_dig_rate')
BEARING_COVER, BEARING_PRESSURE = value('soil', 'bearing_cover')
SQUEEZED, RIM_SQUEEZED = value('soil', 'squeezed_share')
BEARING_TIME = value('soil', 'bearing_time_s')
_BEARING = np.radians(value('soil', 'bearing_friction_deg'))
# Bearing capacity factors of a long footing, for its depth and for its width
# (Reissner 1924, Vesic 1973).
DEPTH_FACTOR = np.exp(np.pi * np.tan(_BEARING)) * np.tan(np.pi / 4 + _BEARING / 2) ** 2
WIDTH_FACTOR = 2 * (DEPTH_FACTOR + 1) * np.tan(_BEARING)
# Peak pressure (Pa) that marks soil too busy flowing for the belts to pack it.
FLOWING = 1e9
IN_THE_WAY = 0.005  # m that moved soil stands above a belt's sole before it resists it
SLIP_SINKAGE = value('soil', 'slip_sinkage')
SLIP_SHEAR = value('soil', 'slip_shear_m')
G = 9.81
# How far a sole sinks per metre of loose soil that fails: some flows out from
# below it and the rest packs.
LOWERING = SQUEEZED + (1 - SQUEEZED) * (1 - RATIO)
_REPOSE = np.arctan(LOOSE_REPOSE_SLOPE)
PASSIVE = np.tan(np.pi / 4 + _REPOSE / 2) ** 2  # Rankine, loose soil
SIDE_SHARE, SIDE_GROWTH = value('soil', 'side_pressure_share')
SIDE_WEDGE = value('soil', 'side_wedge_m')
FACE_STEP = 0.02  # m, between the points that find the hull's faces
FACE_TOP = 0.6  # m above the ground plane, where the hull ends
HEAP_CELLS = 12  # beyond the belt's edge, over which pushed soil lands
CLOD_SHARE, CLOD_REACH, SMALLEST_CLOD, LARGEST_CLOD = value('soil', 'spoil_clods')


def clod_radius(share):
    """Of a clod drawn at random (share 0 to 1): most are small."""
    return SMALLEST_CLOD * (LARGEST_CLOD / SMALLEST_CLOD) ** share


CLOD_VOLUME = np.mean(2 / 3 * np.pi * clod_radius(np.linspace(0, 1, 101)) ** 3)  # half balls


def plough(arena, patch, left, right, speed, omega, dt):
    """Move soil a belt slid into this tick to the ground beyond its edge."""
    skid = abs(omega) * CONTACT_HALF_LENGTH
    if skid < 1e-3:
        return
    rows, cols, u, v = around = arena.nearby.around_belts(arena, patch)
    z, loose = arena.z[patch], arena.loose[patch]
    pressing = (abs(u) < CONTACT_HALF_LENGTH) & ~arena.fixed[patch][rows, cols]
    for k, (side, belt_speed) in enumerate(((1, left), (-1, right))):
        load = arena.chassis.forces[k].sum()
        if load < 1:
            continue
        offset = abs(v - side * HALF_GAUGE)
        belt = pressing & (offset < SHOE_HALF_WIDTH)
        core = belt & (offset < 0.5 * SHOE_HALF_WIDTH)
        sole = sole_height(u[core], z[rows[core], cols[core]])
        row, col, along = rows[belt], cols[belt], u[belt]
        sideways = omega * (along - TURN_CENTER_X)
        toward = np.where(sideways < 0, -1.0, 1.0)
        lateral = abs(sideways) * dt
        slip = belt_speed - (speed - omega * side * HALF_GAUGE)
        # Spinning in place recirculates the same grains; only a turn exports.
        turning = skid / (skid + abs(speed) + abs(slip))
        # Packed ground resists both the blade and the cleats.
        soft = np.minimum(1.0, loose[row, col] / (2 * packing.MIX))
        depth = np.zeros(len(along))
        # The cleats grind down soil that bears the belt, not hollows below it.
        pressed = np.clip((z[row, col] - sole(along)) / CLEAT_HEIGHT + 1, 0, 1)
        depth += DIG * turning * np.hypot(lateral, slip * dt) * soft * pressed
        target = heap(arena, patch, along, side, toward)
        push(arena, patch, (row, col), depth, target, (along, side, toward))
    sweep(arena, patch, around, speed, omega)


def sweep(arena, patch, around, speed, omega):
    """Push the soil standing in the space a belt has just turned into beyond
    its leading edge: all of the belt, with its ends, which move fastest.
    around: Nearby.around_belts of the patch."""
    from .nearby import on_belts

    rows, cols, u, v = around
    plane = arena.base[2] + arena.grade[0] * u + arena.grade[1] * v
    end = np.maximum(0, abs(u) - BELT_FLAT_HALF_LENGTH)
    standing = arena.z[patch][rows, cols] - plane - BELT_END_COMPLIANCE - BELT_END_RISE * end
    belts = on_belts(u, v) & ~arena.fixed[patch][rows, cols] & (standing > 0)
    for side in (1, -1):
        belt = belts & (side * v > 0)
        if not belt.any():
            continue
        row, col, along = rows[belt], cols[belt], u[belt]
        sideways = omega * (along - TURN_CENTER_X)
        # Where it rolls more than it sweeps, as in the middle of a turning
        # belt, it presses the soil down instead.
        rolling = abs(speed - omega * side * HALF_GAUGE)
        depth = standing[belt] * abs(sideways) / (abs(sideways) + rolling + 1e-9)
        # Packed ground resists the blade.
        depth *= np.minimum(1.0, arena.loose[patch][row, col] / (2 * packing.MIX))
        toward = np.where(sideways < 0, -1.0, 1.0)
        target = heap(arena, patch, along, side, toward)
        push(arena, patch, (row, col), depth, target, (along, side, toward))


def push(arena, patch, source, depth, target, edge=None):
    """Move depth (m) of soil from the source cells to each one's heap. Beyond
    a belt's edge, given as the arguments of heap, part of it tumbles as clods."""
    z, loose = arena.z[patch], arena.loose[patch]
    rows, cols, share = target
    room = share.sum(axis=1)
    depth = np.minimum(depth, z[source] - FLOOR) * (room > 0)
    moving = depth > 1e-7
    if not moving.any():
        return
    source = source[0][moving], source[1][moving]
    depth, rows, cols = depth[moving], rows[moving], cols[moving]
    share = share[moving] / room[moving, None]
    # Fluff has no lumps left to break off: it flows, and stays by the belts.
    firm = np.minimum(1.0, BEARING_COVER / np.maximum(loose[source], 1e-9))
    top = packing.removed(loose[source], depth, z[source] - FLOOR)
    z[source] -= depth
    loose[source] -= top
    # The cleats have sheared this soil through once: work of one breakup.
    moved = packing.transfer(
        arena.damage[patch],
        arena.returned[patch],
        source,
        depth,
        top,
        np.full(len(depth), packing.BREAKUP),
        z[source] - FLOOR - (1 - RATIO) * loose[source],
    )
    if edge is not None:
        along, side, toward = edge
        edge = along[moving], side, toward[moving]
        moved = tumble(arena, patch, moved, CLOD_SHARE * firm, edge)
    settle(arena, patch, moved, rows, cols, share)


def settle(arena, patch, moved, rows, cols, share):
    """Add moved soil (bulk, loose, broken, returned; m per source) to cells."""
    reposes = arena.repose[patch], arena.undisturbed_repose[patch]
    fields.scatter(arena.soil_layers(patch), rows, cols, share, moved, reposes)


def tumble(arena, patch, moved, lumpy, edge):
    """Drop part of the soil a belt pushes as clods, which roll farther than
    the rest and leave the bank lumpy. lumpy is the share of each source's soil
    that does. Returns what remains to be heaped."""
    along, side, toward = edge
    bulk = lumpy * moved[0]
    volume = bulk.sum() * AREA
    rng = arena.clod_rng
    count = rng.poisson(volume / CLOD_VOLUME)
    if not count:
        return moved
    source = rng.choice(len(bulk), count, p=bulk / bulk.sum())
    radius = clod_radius(rng.random(count))
    reach = rng.triangular(0, 0, CLOD_REACH, count)
    across = side * HALF_GAUGE + toward[source] * (BELT_HALF_WIDTH + reach)
    u = along[source] + rng.uniform(-0.5, 0.5, count) * CELL
    x, y, yaw = arena.pose
    c, s = np.cos(yaw), np.sin(yaw)
    column = (x + c * u - s * across) / CELL - patch[1].start
    row = (y + s * u + c * across) / CELL - patch[0].start
    # A half ball per clod, on the cells it covers.
    near = np.arange(-3, 4)
    rows = np.rint(row).astype(int)[:, None, None] + near[:, None]
    cols = np.rint(column).astype(int)[:, None, None] + near
    gap = np.hypot(rows - row[:, None, None], cols - column[:, None, None]) * CELL
    share = np.sqrt(np.maximum(0, radius[:, None, None] ** 2 - gap**2))
    num_rows, num_cols = arena.z[patch].shape
    inside = (rows >= 0) & (rows < num_rows) & (cols >= 0) & (cols < num_cols)
    rows, cols = np.clip(rows, 0, num_rows - 1), np.clip(cols, 0, num_cols - 1)
    share *= inside & ~arena.fixed[patch][rows, cols]
    if not share.any():
        return moved
    share /= share.sum()
    clods = [np.full(count, (lumpy * amount).sum()) for amount in moved]
    flat = (q.reshape(count, -1) for q in np.broadcast_arrays(rows, cols, share))
    settle(arena, patch, clods, *flat)
    return [(1 - lumpy) * amount for amount in moved]


def cells(arena, patch, x, y):
    """The patch's cells at world points and whether soil can land there."""
    rows = np.rint(y / CELL).astype(int) - patch[0].start
    cols = np.rint(x / CELL).astype(int) - patch[1].start
    num_rows, num_cols = arena.z[patch].shape
    inside = (rows >= 0) & (rows < num_rows) & (cols >= 0) & (cols < num_cols)
    rows, cols = np.clip(rows, 0, num_rows - 1), np.clip(cols, 0, num_cols - 1)
    return rows, cols, inside & ~arena.fixed[patch][rows, cols]


def failing(cover, depth, pressure, firmness=1.0):
    """How much of the loose cover (m) cannot bear a belt that stands `depth`
    below the ground beside it."""
    weight = LOOSE_DENSITY * G * firmness
    strength = weight * (depth * DEPTH_FACTOR + SHOE_HALF_WIDTH * WIDTH_FACTOR)
    held = BEARING_COVER * BEARING_PRESSURE / pressure * firmness
    too_shallow = (pressure - strength) / (weight * DEPTH_FACTOR * LOWERING)
    return np.clip(np.minimum(cover - held, too_shallow), 0, None)


def sink(arena, patch, left, right, speed, omega, dt):
    """Lower the belts into loose soil that cannot bear them.

    Soil fails under a belt until the sole is far enough below the ground
    beside it to be held, so a rim, with nothing beside it, crumbles. The firm
    ground below holds thin cover. Part of what fails packs and the rest
    squeezes out along both edges of the belt. A slipping belt shears the soil
    that carries it and settles further, until the belly takes the weight."""
    rows, cols, u, v = arena.nearby.around_belts(arena, patch)
    z, loose, peak = arena.z[patch], arena.loose[patch], arena.peak[patch]
    peak[peak == FLOWING] = 0
    # Soil that was moved here and stands above the soles would have to lift
    # that end of the robot: half of a belt's load on one roller.
    plane = arena.base[2] + arena.grade[0] * u + arena.grade[1] * v
    height = z[rows, cols]
    in_the_way = height > plane + IN_THE_WAY
    in_the_way &= height > arena.bed[patch][rows, cols] + IN_THE_WAY
    # It fails as the belt arrives, before it can.
    rear, front = np.sort([0, speed * dt]) + [-CONTACT_HALF_LENGTH, CONTACT_HALF_LENGTH]
    pressing = (u > rear) & (u < front) & ~arena.fixed[patch][rows, cols]
    for k, (side, belt_speed) in enumerate(((1, left), (-1, right))):
        offset = v - side * HALF_GAUGE
        belt = pressing & (abs(offset) < SHOE_HALF_WIDTH)
        stations = arena.chassis.forces[k]
        if stations.sum() < 1 or not belt.any():
            continue
        mean_pressure = stations.sum() / (4 * CONTACT_HALF_LENGTH * SHOE_HALF_WIDTH)
        belt &= loose[rows, cols] > 0
        row, col, along = rows[belt], cols[belt], u[belt]
        raised = in_the_way[belt]
        # Where the rollers press harder, as at the back of a robot whose nose
        # is lifted by its cutter, the belt settles deeper.
        uneven = np.interp(along, U[k], stations / stations.mean())
        uneven = np.maximum(uneven, np.where(raised, len(stations) / 2, 0.2))
        pressure = mean_pressure * uneven
        slip = np.hypot(
            belt_speed - (speed - omega * side * HALF_GAUGE), omega * CONTACT_HALF_LENGTH / 2
        )
        depth = bank_height(arena, along, side) - z[row, col]

        # Soil under too much load gives way at once. What a belt shears off
        # below itself takes some distance of slip.
        cover = loose[row, col]
        at_rest = failing(cover, depth, pressure)
        firmness = 1 - SLIP_SINKAGE * slip / (slip + abs(speed) + 0.02)
        sheared = failing(cover, depth, pressure, firmness) - at_rest
        yielding = at_rest * -np.expm1(-dt / BEARING_TIME)
        yielding -= sheared * np.expm1(-dt * slip / SLIP_SHEAR)
        moving = yielding > 1e-5
        if not moving.any():
            continue
        row, col, along = row[moving], col[moving], along[moving]
        yielding = yielding[moving]
        # Buried soil mostly packs. Nothing holds in what stands above a sole.
        aside = np.where(raised[moving], RIM_SQUEEZED, SQUEEZED)
        packed = (1 - aside) * yielding
        loose[row, col] -= packed
        z[row, col] -= packed * (1 - RATIO)
        nearer_edge = np.where(offset[belt][moving] < 0, -1.0, 1.0)
        target = heap(arena, patch, along, side, nearer_edge)
        push(arena, patch, (row, col), aside * yielding, target)
        peak[row, col] = FLOWING


def bank_height(arena, along, side):
    """The ground's mean height over the wedge that would shear beside a belt,
    at places along it, on the side where it is lower and fails first."""
    x, y, yaw = arena.pose
    c, s = np.cos(yaw), np.sin(yaw)
    places = np.linspace(-CONTACT_HALF_LENGTH, CONTACT_HALF_LENGTH, 15)
    reach = np.arange(1.5 * CELL, SIDE_WEDGE, CELL)[:, None]
    beside = []
    for edge in (-1, 1):
        across = side * HALF_GAUGE + edge * (BELT_HALF_WIDTH + reach)
        coords = [(y + s * places + c * across) / CELL, (x + c * places - s * across) / CELL]
        beside.append(map_coordinates(arena.z, coords, order=1, mode='nearest').mean(axis=0))
    return np.interp(along, places, np.minimum(*beside))


def side_moment(arena, turning):
    """Moment (N m) of the soil standing against the belts on a turn, as passive
    earth pressure on the half of each side that sweeps into it. turning is
    positive to the left."""
    x, y, yaw = arena.pose
    c, s = np.cos(yaw), np.sin(yaw)
    along = np.linspace(BELT_REAR_X, BELT_FRONT_X, 19)
    # The front half sweeps toward the turn and the rear half away from it.
    # Soil out to the end of the wedge that would shear holds the belt: a
    # narrow heap against it gives way more easily than level ground.
    reach = np.arange(1.5 * CELL, SIDE_WEDGE, CELL)[:, None]
    ahead = np.sign(turning * (along - TURN_CENTER_X)) * (BELT_HALF_WIDTH + reach)
    moment = 0.0
    for side in (1, -1):
        across = side * HALF_GAUGE + ahead
        rows, cols = (y + s * along + c * across) / CELL, (x + c * along - s * across) / CELL
        belt = side * HALF_GAUGE
        sole = arena.base[2] + arena.grade[0] * along + arena.grade[1] * belt
        height = map_coordinates(arena.z, [rows, cols], order=1, mode='nearest') - sole
        height = np.clip(height, 0, BELT_HEIGHT).mean(axis=0)
        # Soil closing over the belt holds it more than in proportion.
        share = SIDE_SHARE * (height / BELT_HEIGHT) ** SIDE_GROWTH
        push = share * 0.5 * PASSIVE * LOOSE_DENSITY * G * height**2
        moment += np.sum(push * abs(along - TURN_CENTER_X)) * (along[1] - along[0])
    return moment


def bank_push(arena, direction):
    """Force (N) of a bank standing against the hull where it leads: passive
    earth pressure on each upright face of its underside, down from the soil's
    surface just ahead of the face."""
    from .chassis import underside

    x, y, yaw = arena.pose
    c, s = np.cos(yaw), np.sin(yaw)
    # From well ahead of the leading end back to the middle of the hull.
    along = direction * np.arange(0.70, 0.0, -FACE_STEP)
    across = np.arange(-0.29, 0.30, FACE_STEP)
    u, v = np.meshgrid(along, across, indexing='ij')
    under = underside(u, v, arena.active_cut, arena.rig.angle)
    coords = [(y + s * u + c * v) / CELL, (x + c * u - s * v) / CELL]
    soil = map_coordinates(arena.z, coords, order=1, mode='nearest')
    soil -= arena.base[2] + arena.grade[0] * u + arena.grade[1] * v
    # A face hangs down from the underside ahead of it to the one behind it.
    ahead, behind = np.minimum(under[:-1], FACE_TOP), np.minimum(under[1:], FACE_TOP)
    depth = np.maximum(0, soil[:-1] - behind)
    above = np.maximum(0, soil[:-1] - np.maximum(ahead, behind))
    return 0.5 * PASSIVE * LOOSE_DENSITY * G * FACE_STEP * float(np.sum(depth**2 - above**2))


def sole_height(u, z):
    """The mean height of the ground pressed flat under the belt, along it, from
    the heights z in its middle at u."""
    edges = np.arange(-0.6, 0.61, 0.05)
    place = np.digitize(u, edges)
    count = np.bincount(place, minlength=len(edges) + 1)
    total = np.bincount(place, z, minlength=len(edges) + 1)
    used = np.flatnonzero(count)
    if not len(used):
        return lambda along: np.full_like(along, np.inf)
    centers = np.r_[edges[0] - 0.025, edges + 0.025]
    return lambda along: np.interp(along, centers[used], total[used] / count[used])


def heap(arena, patch, along, side, toward):
    """Cells beyond the leading edge and their shares, falling with distance."""
    x, y, yaw = arena.pose
    reach = np.arange(1, HEAP_CELLS + 1)
    across = side * HALF_GAUGE + toward[:, None] * (BELT_HALF_WIDTH + (reach - 0.5) * CELL)
    along = along[:, None]
    c, s = np.cos(yaw), np.sin(yaw)
    rows, cols, free = cells(arena, patch, x + c * along - s * across, y + s * along + c * across)
    return rows, cols, free * (HEAP_CELLS + 1.0 - reach)
