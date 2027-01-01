"""What the belts do to the soil they run on: press it down, tear it loose and
carry it to their sides and behind them. gpu/soil.cu does the same with CUDA."""

from dataclasses import dataclass

import numpy as np

from ..parameters import value
from . import bearing, fields, packing
from .belts import (
    AXLES,
    CLEAT_HEIGHT,
    CLEAT_LENGTH,
    CLEAT_PITCH,
    CONTACT_HALF_LENGTH,
    HALF_GAUGE,
    SHOE_HALF_WIDTH,
    SPOIL_EDGE_OFFSET,
    TURN_CENTER_X,
)
from .ground import (
    AREA,
    CELL,
    COMPACT_REPOSE_SLOPE,
    FLOOR,
    LOOSE_REPOSE_SLOPE,
    RATIO,
    rotation,
)

FLOWING = 1e9  # peak pressure that marks soil too busy flowing to pack (plough.py)
RUNNING_MPS = 0.02  # belt speed from which it throws dust
CREEP = 0.02  # m/s, of soil that a standing belt squeezes out to all sides
# Bekker's pressure over sinkage: at SINKAGE_PRESSURE (Pa) a shoe sinks by SINKAGE_FIRM (m) into
# firm ground and by SINKAGE_LOOSE more where it is loose down to LOOSE_DEEP.
SINKAGE_PRESSURE, SINKAGE_FIRM, SINKAGE_LOOSE, LOOSE_DEEP, SINKAGE_POWER = value('soil', 'sinkage')
REBOUND = value('soil', 'sinkage_rebound_m')
# The cells under a belt, along and across it.
FOOTPRINT = tuple(int(2 * reach / CELL) + 1 for reach in (CONTACT_HALF_LENGTH, SHOE_HALF_WIDTH))


@dataclass
class Shoes:
    """The cells under one belt, and how it presses and slides on each."""

    cells: tuple  # rows and columns in the patch
    u: np.ndarray  # body coordinates (m)
    w: np.ndarray
    side: int  # 1 left, -1 right
    cleat: np.ndarray  # whether a cleat is on the cell
    sunk: np.ndarray  # how deep the shoe is in the soil (m)
    gap: np.ndarray  # room between the sole and the soil below it (m)
    pressure: np.ndarray  # Pa
    failing: np.ndarray  # whether the soil bears no more and gives way
    sideways: np.ndarray  # m/s across the belt
    slip: float  # m/s along it
    rolling: float  # m/s of the hull beside it


def roll(arena, patch, belts, v, omega, dt):
    """Move the soil under both belts for a tick, running at belts = (left,
    right) m/s while the robot moves at v and turns at omega."""
    rows, cols, along, across = arena.nearby.around_belts(arena, patch)
    pressing = (abs(along) < CONTACT_HALF_LENGTH) & ~arena.fixed[patch][rows, cols]
    # Both belts see the same receiving surface before either starts to scatter.
    surface = arena.z[patch].copy()
    for k, side in enumerate((1, -1)):
        arena.travel[k] += belts[k] * dt
        under = pressing & (abs(across - side * HALF_GAUGE) < SHOE_HALF_WIDTH)
        if not under.any() or arena.chassis.forces[k].sum() < 1:
            continue
        cells, u, w = (rows[under], cols[under]), along[under], across[under]
        rolling = v - omega * side * HALF_GAUGE
        shoes = Shoes(
            *(cells, u, w, side, *stand(arena, patch, k, cells, u, w)),
            sideways=omega * (u - TURN_CENTER_X),
            slip=belts[k] - rolling,
            rolling=rolling,
        )
        fresh, entrained, yielding = compact(arena, patch, shoes, dt)
        torn, work, packed = tear(arena, patch, shoes, fresh, dt)
        amount = arena.track_mobility * entrained * torn + yielding
        scatter(arena, patch, shoes, surface, amount, work, packed, omega, dt)
        churn(arena, patch, shoes, dt)


def trails(arena, belts, v, omega):
    """Where the belts leave the soil, for the dust they throw there: x and y in the arena, the
    way they throw it (rad), and the metres a second of belt and of its sliding on the soil. Each
    belt has it at its own rear end, the front one when it runs backwards."""
    x, y, yaw = arena.pose
    c, s = np.cos(yaw), np.sin(yaw)
    found = []
    for k, side in enumerate((1, -1)):
        if abs(belts[k]) < RUNNING_MPS:
            continue
        way = -np.sign(belts[k])
        u, w = way * CONTACT_HALF_LENGTH, side * HALF_GAUGE
        place = x + c * u - s * w, y + s * u + c * w
        rows, columns = arena.fixed.shape
        row, column = (round(q / CELL) for q in reversed(place))
        inside = 0 <= row < rows and 0 <= column < columns
        # The end may hang in the air, or stand on a rock.
        pressing = arena.chassis.forces[k][way * AXLES > 0].sum() > 1
        if not inside or arena.fixed[row, column] or not pressing:
            continue
        sliding = np.hypot(belts[k] - (v - omega * w), omega * (u - TURN_CENTER_X))
        found.append((*place, yaw if way > 0 else yaw + np.pi, abs(belts[k]) + sliding))
    return found


def stand(arena, patch, k, cells, u, w):
    """Integrate nonlinear pressure over contacting shoes to support half the
    weight: where belt k has a cleat, how deep it sinks, the room below its sole,
    how hard it presses and where that is all the soil bears."""
    # Track shoes: periodic raised cleats moving with the belt.
    cleat = (u + arena.travel[k]) % CLEAT_PITCH < CLEAT_LENGTH
    dx, dy = arena.grade
    relief = (
        arena.z[patch][cells]
        - (arena.base[2] + dx * u + dy * w)
        - np.interp(u, AXLES, arena.chassis.offset[k])
        + CLEAT_HEIGHT * cleat
    )
    scale = SINKAGE_FIRM + SINKAGE_LOOSE * np.minimum(arena.loose[patch][cells] / LOOSE_DEEP, 1)
    peak = arena.peak[patch][cells]
    borne = scale * (np.where(peak < FLOWING, peak, 0) / SINKAGE_PRESSURE) ** (1 / SINKAGE_POWER)
    stiffness = SINKAGE_PRESSURE / scale**SINKAGE_POWER
    # Soil gives little until it bears more than it did before.
    elastic = stiffness * (borne + REBOUND) ** SINKAGE_POWER / REBOUND
    strength = bearing.ground_strength(
        *(arena.z[patch], arena.loose[patch], arena.damage[patch]),
        *(arena.repose[patch], arena.fixed[patch], cells),
    )
    load = arena.chassis.forces[k].sum()
    low, high = -relief.max(), 0.08 - relief.min()
    for _ in range(15):
        middle = (low + high) / 2
        sunk = np.maximum(0, middle + relief)
        pressure = np.where(
            sunk < REBOUND, elastic * sunk, stiffness * (borne + sunk) ** SINKAGE_POWER
        )
        pressure = np.minimum(pressure, strength)
        if pressure.sum() * AREA > load:
            high = middle
        else:
            low = middle
    gap = np.maximum(0, CLEAT_HEIGHT * cleat - middle - relief)
    return cleat, np.maximum(0, sunk - REBOUND), gap, pressure, pressure >= strength


def compact(arena, patch, shoes, dt):
    """Sink the shoes into loose soil, for good: it gives way to the sides, and hardly
    packs. Returns how much of the pressure is more than the cell bore before, what share
    of the soil torn loose the belt takes along, and the soil (m) that gives way."""
    loose, peak = arena.loose[patch], arena.peak[patch]
    cells, pressure = shoes.cells, shoes.pressure
    old = np.where(peak[cells] < FLOWING, peak[cells], 0)
    fresh = np.maximum(pressure - old, 0) / np.maximum(pressure, 1)
    settling = -np.expm1(-dt / packing.BEARING_TIME)
    peak[cells] = np.maximum(peak[cells], old + settling * np.maximum(pressure - old, 0))
    # A bump that bears no more is crushed, however firm it is.
    lowered = np.minimum(settling * shoes.sunk, np.where(shoes.failing, np.inf, loose[cells]))
    # Existing packing raises shear resistance before this shoe loads.
    # A rolling shoe on a thin veneer mainly compacts the bed.
    # Side skid and deep loose soil both mobilize grains.
    sliding = abs(shoes.sideways) + abs(shoes.slip)
    mobility = np.clip(loose[cells] / 0.065 + sliding / 0.09, 0.0, 1.0)
    entrain = 0.18 + 0.82 * mobility
    arena.tracks[patch][cells] |= pressure > 50
    return fresh, entrain, lowered


def tear(arena, patch, shoes, fresh, dt):
    """The soil the shoes tear loose from each cell in a tick (m), the work done on
    it (J/m³) and how firmly it was packed."""
    loose, pressure = arena.loose[patch][shoes.cells], shoes.pressure
    shear, slip = abs(shoes.sideways), abs(shoes.slip)
    # A sliding grouser can break compact soil too. Scale by sliding
    # distance and local load so unsupported belt spans cannot excavate.
    # Freshly loaded cleats scour in proportion to sliding at the
    # contact patch. Rolling at belt speed alone only compacts and shoves.
    slide = packing.SCOUR_ACROSS * shear + packing.SCOUR_ALONG * slip
    slide += 0.1 * packing.SCOUR_ACROSS * (slip + shear) * fresh
    bite = np.minimum(1.6, pressure / 5200) * (0.8 + 0.4 * shoes.cleat)
    packed = packing.strength(loose, arena.damage[patch][shoes.cells])
    threshold = packing.YIELD * packed
    plastic = np.maximum(0.0, arena.shear.mobilized[shoes.cells] - threshold) / (1 - threshold)
    work = (
        plastic
        * (
            pressure * (LOOSE_REPOSE_SLOPE + (COMPACT_REPOSE_SLOPE - LOOSE_REPOSE_SLOPE) * packed)
            + packing.COHESION * packed
        )
        * np.hypot(shear, slip)
        * dt
        / (2 * packing.MIX)
    )
    scour = (pressure > 50) * np.minimum(slide * dt * bite * plastic, 0.006)
    return scour, work, packed


def churn(arena, patch, shoes, dt):
    """Loosen the soil that stays under a sliding belt, and break its bonds."""
    z, loose, damage = arena.z[patch], arena.loose[patch], arena.damage[patch]
    cells = shoes.cells
    slide = np.hypot(shoes.sideways, shoes.slip) * dt * arena.shear.mobilized[cells]
    slide *= shoes.pressure > 50
    target = packing.CRITICAL * packing.CHURNED
    opened = np.maximum(0, target - loose[cells]) * -np.expm1(-slide / packing.CHURN_SLIDE)
    loose[cells] += opened
    z[cells] += (1 - RATIO) * opened
    damage[cells] += RATIO * opened
    bonds = np.maximum(0, packing.WORN - damage[cells])
    damage[cells] += bonds * -np.expm1(-slide / packing.WORN_SLIDE)


def scatter(arena, patch, shoes, surface, amount, work, packed, omega, dt):
    """Carry amount (m) of soil from under the shoes to both edges of the belt, and
    as a plug between its cleats to behind it."""
    z, fixed = arena.z[patch], arena.fixed[patch]
    x, y, yaw = arena.pose
    to_world = rotation(yaw)[:2, :2].T
    offset = shoes.w - shoes.side * HALF_GAUGE
    slip, shear = abs(shoes.slip), abs(shoes.sideways)
    # With no new ground passing under the belt, only the strip
    # disturbed by a cleat can feed a lateral bank. Yaw presents
    # fresh ground even when the chassis centre is stationary.
    skid = abs(omega) * CONTACT_HALF_LENGTH
    spin = max(0.0, slip - skid) / max(slip + abs(shoes.rolling), 1e-12)
    # A trapped pocket recirculates when the next grouser follows
    # the same path. Only renewed contact exports an intact plug.
    plug = (
        (1 - spin) * (CLEAT_HEIGHT / CLEAT_PITCH) * packed * slip / np.maximum(slip + shear, 1e-12)
    )
    # Cleats reach up only so far: beside a high bank, or at a wall, the soil
    # stays where it is, however long the belt slides on it.
    transfers = []
    total = np.zeros_like(amount)
    source = z[shoes.cells]
    for sign in [-1, 1, 0]:
        if sign:
            share = (1 - plug) * (0.5 + sign * 0.46 * np.tanh(shoes.sideways * 14))
            edge = sign * (SPOIL_EDGE_OFFSET + abs(offset) * 0.90)
        else:
            share = plug
            edge = offset
        landing = np.stack([shoes.u - shoes.slip * dt, shoes.side * HALF_GAUGE + edge], axis=1)
        landing = landing @ to_world + [x, y]
        rows, cols = np.round(landing[:, ::-1] / CELL).astype(int).T
        rows -= patch[0].start
        cols -= patch[1].start
        ok = (rows >= 0) & (rows < z.shape[0]) & (cols >= 0) & (cols < z.shape[1])
        if not sign:
            ok &= (rows != shoes.cells[0]) | (cols != shoes.cells[1])
        ok[ok] &= ~fixed[rows[ok], cols[ok]]
        rise = surface[rows[ok], cols[ok]] - source[ok]
        bank = (rise - CLEAT_HEIGHT) / packing.BANK_RISE
        accepted = share[ok] * np.clip(1 - bank, 0, 1)
        total[ok] += accepted
        transfers.append((rows[ok], cols[ok], ok, accepted))
    # What falls into a hollow on the way stays under the belt.
    across = (abs(shoes.sideways) + CREEP) / (abs(shoes.sideways) + slip + 2 * CREEP)
    lines, kept = hollows(shoes, offset, amount, omega, across, (1 - spin) * (1 - across))
    total = kept + (1 - kept) * total
    moved = take(arena, patch, shoes.cells, amount * total, work)
    fill(arena, patch, shoes, lines, [part * kept / np.maximum(total, 1e-12) for part in moved])
    for rows, cols, ok, accepted in transfers:
        accepted = accepted * (1 - kept[ok])
        share = np.divide(accepted, total[ok], out=np.zeros_like(accepted), where=accepted > 0)
        fields.scatter(arena.soil_layers(patch), rows, cols, share, [part[ok] for part in moved])


def hollows(shoes, offset, torn, omega, across, along):
    """Where soil that shoes tear loose (m) falls into the room below others on its way out,
    the way they slide: a share of it across the belt and one along it. Returns its lines of
    cells in both directions, each with what every cell gets of all that falls on the line, and
    how much of each cell's soil falls so."""
    row = ((shoes.u + CONTACT_HALF_LENGTH) / CELL).astype(int)
    column = ((offset + SHOE_HALF_WIDTH) / CELL).astype(int)
    outward = omega * ((row + 0.5) * CELL - CONTACT_HALF_LENGTH - TURN_CENTER_X) > 0
    lines, kept = [], np.zeros_like(torn)
    for line, step, shape, part, forward in (
        (row, column, FOOTPRINT, across, outward),
        (column, row, FOOTPRINT[::-1], along, shoes.slip < 0),
    ):
        bins = line * shape[1] + np.where(forward, step, shape[1] - 1 - step)
        count, room, dragged = (
            np.bincount(bins, weights, shape[0] * shape[1]).reshape(shape)
            for weights in (None, shoes.gap, part * torn)
        )
        landed, passing = drop(room, np.maximum(count, 1) * packing.DRAG_LAYER, dragged)
        kept += part * (1 - passing.ravel()[bins])
        total = landed.sum(1, keepdims=True) * room
        share = np.divide(landed, total, out=np.zeros_like(room), where=total > 0)
        lines.append((line, part * (1 - passing.ravel()[bins]), shoes.gap * share.ravel()[bins]))
    return lines, kept


def drop(room, layer, dragged):
    """Soil moving along the second axis over room (m): what lands in each cell, and the
    share of what each cell sends out that passes all cells after it."""
    landed, passing = np.zeros_like(room), np.ones_like(room)
    falls = np.minimum(1, room / layer)
    carried = np.zeros(len(room))
    for k in range(room.shape[1]):
        falls[:, k] = np.minimum(falls[:, k], room[:, k] / np.maximum(carried, 1e-12))
        landed[:, k] = falls[:, k] * carried
        carried += dragged[:, k] - landed[:, k]
    for k in range(room.shape[1] - 1, 0, -1):
        passing[:, k - 1] = passing[:, k] * (1 - falls[:, k])
    return landed, passing


def fill(arena, patch, shoes, lines, moved):
    """Lay soil that was dragged along its lines into the hollows there."""
    total = sum(share for _, share, _ in lines)
    landed = [np.zeros_like(part) for part in moved]
    for line, share, into in lines:
        portion = np.divide(share, total, out=np.zeros_like(share), where=total > 0)
        for part, there in zip(moved, landed):
            there += np.bincount(line, portion * part)[line] * into
    where = landed[0] > 0
    if where.any():
        rows, cols = (index[where] for index in shoes.cells)
        parts = [there[where] for there in landed]
        fields.scatter(arena.soil_layers(patch), rows, cols, np.ones(len(rows)), parts)


def take(arena, patch, cells, amount, work):
    """Remove amount (m) of soil from the cells: its bulk, its loose part and what
    it carries of broken and returned soil (packing.transfer)."""
    z, loose, peak = arena.z[patch], arena.loose[patch], arena.peak[patch]
    depth = np.clip(amount, 0, z[cells] - FLOOR)
    top = packing.removed(loose[cells], depth, z[cells] - FLOOR)
    z[cells] -= depth
    loose[cells] -= top
    peak[cells] = np.where(depth > 0.001, 0, peak[cells])
    return packing.transfer(
        arena.damage[patch],
        arena.returned[patch],
        cells,
        depth,
        top,
        work,
        z[cells] - FLOOR - (1 - RATIO) * loose[cells],
    )
