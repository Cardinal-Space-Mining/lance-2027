"""An offload in flight: soil grains with breakable bonds, between the hopper's
lip and the ground.

The bed is a height map, which cannot hold a block hanging off the belt or
one bursting where it lands. So soil leaving the hopper becomes grains of
about 1 cm³, moved by a material point method (native/grains.h, on the CPU or
CUDA with the same result), and goes back to the height map where it comes to
rest. docs/physics.md, "Falling soil", explains the model.
"""

import ctypes

import numpy as np

from .. import native
from ..parameters import value
from . import fields, packing
from .ground import AREA, CELL
from .hopper import COMPACT, LOOSE, crumble

CELL_M = 0.02  # of the grid the grains interact through
GRAIN_SPACING_M = value('grains', 'spacing_m')
YOUNGS_MODULUS = value('grains', 'youngs_modulus_pa')
POISSON = value('grains', 'poisson_ratio')
COHESION_LOOSE, COHESION_COMPACT = value('grains', 'cohesion_pa')
FAILURE_STRAIN = value('grains', 'failure_strain')
FIRM_PRESSURE, FIRM_TIME_S = value('grains', 'firming')
FRICTION_LOOSE, FRICTION_PACKED = np.radians(value('grains', 'friction_deg'))
GROUND_FRICTION, GROUND_FRICTION_FAST, FLUID_SPEED = value('grains', 'ground_friction')
FLUID_SHARE = value('grains', 'fluid_share')
SEAM_SIZE_M, SEAM_SPREAD = value('grains', 'seams')
CLOD_SLOPE, CLOD_LAYER_M = value('grains', 'clod_face')
SETTLE_SPEED = value('grains', 'settle_speed_m_per_s')
MAX_SPEED = 6.0  # m/s, sets how far the grid must reach
MARGIN_CELLS = 4
GRIP_LENGTH_M, GRIP_HEIGHT_M = 0.16, 0.35  # of the belt's hold, over and behind it
LIP_LAYER_M = 0.03  # beyond the lip, over which the soil's push on the load is averaged
HELD_M = 0.05  # of the load modelled on the belt behind the lip, to hang from
CEILING_CELLS = 64  # of the grid, above its lowest ground, if all grains are below it
SEAM_STREAM = 733  # random stream of the load's weak seams and packing

GRAIN = np.dtype(
    [
        ('position', 'f4', 3),
        ('velocity', 'f4', 3),
        ('affine', 'f4', 9),
        ('strain', 'f4', 6),
        ('gap', 'f4'),
        ('bond', 'f4'),
        ('cohesion', 'f4'),
        ('mass', 'f4'),
        ('volume', 'f4'),
    ]
)
STEP = np.dtype(
    [
        *((name, 'i4') for name in ('nx', 'ny', 'nz', 'grip')),
        *((name, 'f4') for name in ('cell', 'dt', 'gravity', 'shear_modulus', 'lame')),
        *((name, 'f4') for name in ('failure_strain', 'firm_pressure', 'firm_share')),
        *((name, 'f4') for name in ('cone_loose', 'cone_packed')),
        *((name, 'f4') for name in ('cotangent_loose', 'cotangent_packed')),
        *((name, 'f4') for name in ('ground_friction', 'ground_friction_fast')),
        *((name, 'f4') for name in ('fluid_speed', 'fluid_share')),
        ('lip', 'f4', 3),
        ('belt_axes', 'f4', 9),
        ('belt_velocity', 'f4', 3),
        *((name, 'f4') for name in ('grip_length', 'grip_half_width', 'grip_height')),
    ]
)
COLUMN = np.dtype([('ground', 'f4'), ('normal', 'f4', 3), ('solid', 'f4')])


def cone(angle):
    """Drucker-Prager slope that meets Mohr-Coulomb in triaxial compression."""
    return np.sqrt(2 / 3) * 2 * np.sin(angle) / (3 - np.sin(angle))


def cohesion(density):
    """Cohesion rises exponentially with packing (docs/calibration.md)."""
    share = (density - LOOSE) / (COMPACT - LOOSE)
    return COHESION_LOOSE * (COHESION_COMPACT / COHESION_LOOSE) ** np.clip(share, 0, 1)


SHEAR_MODULUS = YOUNGS_MODULUS / (2 * (1 + POISSON))
LAME = YOUNGS_MODULUS * POISSON / ((1 + POISSON) * (1 - 2 * POISSON))
WAVE_SPEED = np.sqrt((LAME + 2 * SHEAR_MODULUS) / LOOSE)
# A pressure wave crosses at most half a cell in a step. Up to 0.6 a full dump
# falls and piles up as with 0.3 (docs/calibration.md).
MAX_DT = 0.5 * CELL_M / (WAVE_SPEED + MAX_SPEED / 2)


class Lip:
    """The conveyor's end, where soil stops being held."""

    def __init__(self, position, axes, velocity, carrier_velocity, width_m):
        self.position = position  # m, world
        self.axes = axes  # belt frame in the world: columns x (forward), y, z
        self.velocity = velocity  # of the belt, m/s, world
        self.carrier_velocity = carrier_velocity  # of the robot
        self.width_m = width_m

    def to_world(self, local):
        return self.position + local @ self.axes.T

    def to_local(self, world):
        return (world - self.position) @ self.axes


class SoilStream:
    def __init__(self, seed=0):
        self.grains = np.empty(0, GRAIN)
        # Mass and volume in full precision: the ledger must balance exactly.
        self.kg = np.empty(0)
        self.volume = np.empty(0)
        self.held = np.empty(0, bool)  # still on the belt, part of the load
        self.lump = np.empty(0)  # from 0 to 1, which grains show as lumps
        self.corner = np.zeros(3, int)  # of the grid, in cells
        self.lip = None
        self.released_m = 0.0
        self.fluid_share = 1.0  # of this dump, see grains.fluid_share
        self.push_back = 0.0  # N, of the soil beyond the lip on the load, along the belt
        self.quiet_s = 0.0
        rng = np.random.default_rng([SEAM_STREAM, *np.atleast_1d(seed)])
        self.rng = rng
        # A few random waves make smooth patches of firmer and weaker packing.
        direction = rng.normal(size=(24, 3))
        direction /= np.linalg.norm(direction, axis=1, keepdims=True)
        self.waves = direction * (2 * np.pi / (SEAM_SIZE_M * rng.uniform(0.7, 2.0, (24, 1))))
        self.phases = rng.uniform(0, 2 * np.pi, 24)

    def __len__(self):
        return len(self.grains)

    @property
    def positions(self):
        """World coordinates in metres."""
        return self.grains['position'].astype(float) + self.corner * CELL_M

    # --- Release ----------------------------------------------------------------

    def release(self, kg, volume, travel_m, lip):
        """Add the slab the hopper gives up in this tick. It starts HELD_M
        behind the lip, where the belt still carries it."""
        if not len(self):
            self.fluid_share = self.rng.uniform(*FLUID_SHARE)
        size = np.array([travel_m, lip.width_m, volume / (travel_m * lip.width_m)])
        counts = np.maximum(1, np.rint(size / GRAIN_SPACING_M)).astype(int)
        n = counts.prod()
        lattice = np.stack(np.meshgrid(*(np.arange(c) for c in counts), indexing='ij'), axis=-1)
        jitter = self.rng.uniform(0.2, 0.8, (n, 3))
        local = (lattice.reshape(-1, 3) + jitter) / counts * size - [0, lip.width_m / 2, 0]
        local[:, 0] += HELD_M

        # The same place in the load keeps its packing from tick to tick.
        in_load = local + [self.released_m, 0, 0]
        self.released_m += travel_m
        seams = np.cos(in_load @ self.waves.T + self.phases).sum(axis=1) / np.sqrt(12)
        grains = np.zeros(n, GRAIN)
        grains['velocity'] = lip.velocity
        grains['bond'] = 1
        grains['cohesion'] = cohesion(kg / volume) * np.exp(SEAM_SPREAD * seams)
        grains['mass'] = kg / n
        grains['volume'] = volume / n
        grains['position'] = lip.to_world(local) - self.corner * CELL_M
        self.grains = np.concatenate([self.grains, grains])
        self.kg = np.concatenate([self.kg, np.full(n, kg / n)])
        self.volume = np.concatenate([self.volume, np.full(n, volume / n)])
        self.held = np.concatenate([self.held, np.ones(n, bool)])
        self.lump = np.concatenate([self.lump, self.rng.random(n)])

    # --- Motion -----------------------------------------------------------------

    def carry(self, lip):
        """Keep the soil still on the belt in its place as the robot moves."""
        if self.lip is not None and len(self):
            local = self.lip.to_local(self.positions[self.held])
            self.grains['position'][self.held] = lip.to_world(local) - self.corner * CELL_M
        self.lip = lip

    def take_back(self):
        """Remove the soil still on the belt: its mass and volume."""
        return self.remove(self.held)

    def move(self, arena, dt):
        """Advance the grains by one tick over the current ground."""
        gripping = bool(self.held.any())
        self.quiet_s = 0.0 if gripping else self.quiet_s + dt
        shape = self.place_grid(arena, dt)
        substeps = int(np.ceil(dt / MAX_DT))
        step = self.step_values(shape, dt / substeps, gripping)
        columns = self.ground_columns(arena, shape)
        move_grains(self.grains, step, columns, substeps)
        # The robot drove on while its lip stood still in the grid.
        self.lip.position = self.lip.position + self.lip.carrier_velocity * dt
        self.held = on_belt(self.lip.to_local(self.positions), self.lip)
        self.push_back = self.pressure_at_lip()

    def pressure_at_lip(self):
        """Force (N) along the belt through the soil that has just passed the lip.
        Nothing but the load behind it can bear it."""
        x, y, z = self.lip.to_local(self.positions).T
        near = (x < 0) & (x > -LIP_LAYER_M) & (z > -CELL_M) & (z < GRIP_HEIGHT_M)
        near &= abs(y) < self.lip.width_m / 2 + CELL_M
        xx, yy, zz, xy, xz, yz = self.grains['strain'][near].astype(float).T
        out = self.lip.axes[:, 0]
        along = xx * out[0] ** 2 + yy * out[1] ** 2 + zz * out[2] ** 2
        along += 2 * (xy * out[0] * out[1] + xz * out[0] * out[2] + yz * out[1] * out[2])
        stress = 2 * SHEAR_MODULUS * along + LAME * (xx + yy + zz)
        return max(0.0, -float(stress @ self.volume[near]) / LIP_LAYER_M)

    def place_grid(self, arena, dt):
        """Fit the grid around the grains and as far as they can go in a tick."""
        world = self.positions
        reach = MARGIN_CELLS + int(np.ceil(np.abs(self.grains['velocity']).max() * dt / CELL_M))
        low = np.floor(world.min(axis=0) / CELL_M).astype(int) - reach
        high = np.ceil(world.max(axis=0) / CELL_M).astype(int) + reach
        low[2] = min(low[2], int(np.floor(arena.z.min() / CELL_M)) - MARGIN_CELLS)
        # Soil squeezed against a wall can shoot up beyond the usual ceiling.
        top = int(np.ceil(world[:, 2].max() / CELL_M)) + MARGIN_CELLS
        high[2] = min(high[2], max(low[2] + CEILING_CELLS, top))
        # Whole cells, so that the grains keep their place on the grid.
        self.grains['position'] += ((self.corner - low) * CELL_M).astype('f4')
        self.corner = low
        return high - low + 1

    def step_values(self, shape, dt, gripping):
        step = np.zeros((), STEP)
        step['nx'], step['ny'], step['nz'] = shape
        step['cell'], step['dt'], step['gravity'] = CELL_M, dt, 9.81
        step['shear_modulus'], step['lame'] = SHEAR_MODULUS, LAME
        step['failure_strain'] = FAILURE_STRAIN
        step['firm_pressure'], step['firm_share'] = FIRM_PRESSURE, dt / FIRM_TIME_S
        step['cone_loose'], step['cone_packed'] = cone(FRICTION_LOOSE), cone(FRICTION_PACKED)
        step['cotangent_loose'] = 1 / np.tan(FRICTION_LOOSE)
        step['cotangent_packed'] = 1 / np.tan(FRICTION_PACKED)
        step['ground_friction'], step['fluid_speed'] = GROUND_FRICTION, FLUID_SPEED
        step['ground_friction_fast'] = GROUND_FRICTION_FAST
        step['fluid_share'] = self.fluid_share
        step['grip'] = gripping
        step['lip'] = self.lip.position - self.corner * CELL_M
        step['belt_axes'] = self.lip.axes.ravel()
        step['belt_velocity'] = self.lip.velocity
        step['grip_length'], step['grip_height'] = GRIP_LENGTH_M, GRIP_HEIGHT_M
        # Every node the held grains touch, or the belt would shear them.
        step['grip_half_width'] = self.lip.width_m / 2 + 2.5 * CELL_M
        return step

    def ground_columns(self, arena, shape):
        """Height, slope and obstacles under each column of the grid."""
        rows, cols = arena.z.shape
        scale = round(CELL_M / CELL)
        col = (np.arange(shape[0]) + self.corner[0]) * scale
        row = (np.arange(shape[1]) + self.corner[1]) * scale
        outside = ((col < 0) | (col >= cols))[:, None] | ((row < 0) | (row >= rows))[None]
        near = np.ix_(np.clip(row, 1, rows - 2), np.clip(col, 1, cols - 2))
        row, col = near
        height = sum(arena.z[row + j, col + i] for j in (-1, 0, 1) for i in (-1, 0, 1)) / 9
        slope_x = (arena.z[row, col + 1] - arena.z[row, col - 1]) / (2 * CELL)
        slope_y = (arena.z[row + 1, col] - arena.z[row - 1, col]) / (2 * CELL)
        normal = np.stack([-slope_x, -slope_y, np.ones_like(slope_x)], axis=-1)
        normal /= np.linalg.norm(normal, axis=-1, keepdims=True)
        columns = np.zeros(tuple(shape[:2]), COLUMN)
        columns['ground'] = (height - self.corner[2] * CELL_M).T
        columns['normal'] = normal.transpose(1, 0, 2)
        columns['solid'] = outside | obstacles(arena, near).T
        return columns.ravel()

    # --- Rest ---------------------------------------------------------------------

    def settle(self, arena):
        """Return grains at rest on the ground to the bed, from the bottom of
        a pile up, and their total mass and released volume."""
        expired = self.quiet_s > 3.0  # nothing should creep for ever
        speed = np.linalg.norm(self.grains['velocity'], axis=1)
        still = ~self.held & ((speed < SETTLE_SPEED) | expired)
        total = np.zeros(2)
        while still.any():
            world = self.positions
            row, col = cells_under(arena, world)
            resting = still & ((world[:, 2] - arena.z[row, col] < 1.25 * CELL_M) | expired)
            if not resting.any():
                break
            self.deposit(arena, world[resting], resting)
            still = still[~resting]
            total += self.remove(resting)
        return tuple(total)

    def remove(self, chosen):
        kg, volume = self.kg[chosen].sum(), self.volume[chosen].sum()
        others = np.flatnonzero(~chosen)
        for name in ('grains', 'kg', 'volume', 'held', 'lump'):
            setattr(self, name, getattr(self, name).take(others))
        return kg, volume

    def deposit(self, arena, world, resting):
        """Spread each grain over the terrain cells around it. Broken soil
        takes its loose volume, intact soil keeps what it had."""
        kg = self.kg[resting]
        bond = self.grains['bond'][resting].astype(float)
        bulk = crumble(kg, self.volume[resting], bond)
        loose = np.clip((COMPACT * bulk - kg) / (COMPACT - LOOSE), 0, bulk)
        row, col, share = nearest_cells(arena, world)
        height = share * (bulk / AREA)[:, None]
        mobile = share * (loose / AREA)[:, None]
        broken = mobile * packing.RATIO
        where = row, col
        fields.add_at(
            [arena.z, arena.loose, arena.damage, arena.returned, arena.deposits['discharge']],
            *where,
            [height, mobile, broken, height - mobile + broken, height],
        )
        arena.peak[row[share > 0], col[share > 0]] = 0
        arena.slides.landed(row, col)
        hold_clods(arena, where, height, bond)


def hold_clods(arena, where, height, bond):
    """Steepen the slope the ground holds where intact clods come to rest, by
    their share of the top layer, and restore it under loose soil."""
    row, col = where
    first_row, first_col = row.min(), col.min()
    patch = np.s_[first_row : row.max() + 1, first_col : col.max() + 1]
    repose = arena.repose[patch]
    landed, intact = np.zeros_like(repose), np.zeros_like(repose)
    amounts = [height, height * bond[:, None]]
    fields.add_at([landed, intact], row - first_row, col - first_col, amounts)
    new = landed > 0
    share = intact[new] / landed[new]
    held = (1 - share) * arena.undisturbed_repose[patch][new] + share * CLOD_SLOPE
    fresh = -np.expm1(-landed[new] / CLOD_LAYER_M)
    repose[new] += fresh * (held - repose[new])


def cells_under(arena, world):
    """Row and column of the terrain cell under each point."""
    rows, cols = arena.z.shape
    row = np.rint(world[:, 1] / CELL).astype(int)
    col = np.rint(world[:, 0] / CELL).astype(int)
    return np.clip(row, 0, rows - 1), np.clip(col, 0, cols - 1)


def on_belt(local, lip):
    """Whether soil, in the belt's frame, is still behind the lip."""
    x, y, z = local.T
    return (
        (x > 0)
        & (x < GRIP_LENGTH_M)
        & (abs(y) < lip.width_m / 2 + CELL_M)
        & (z > -CELL_M)
        & (z < GRIP_HEIGHT_M)
    )


def obstacles(arena, cells):
    """Which cells no soil can enter: walls, rocks and the tracks."""
    x, y, yaw = arena.pose
    dx, dy = arena.X[cells] - x, arena.Y[cells] - y
    forward = np.cos(yaw) * dx + np.sin(yaw) * dy
    left = np.cos(yaw) * dy - np.sin(yaw) * dx
    return arena.fixed[cells] | arena.belts(forward, left)


def nearest_cells(arena, world):
    """The free cells within two of each point and their shares (sum 1). A
    grain on one cell would leave a spike as high as itself."""
    rows, cols = arena.z.shape
    x = np.clip(world[:, 0] / CELL, 0, cols - 1)
    y = np.clip(world[:, 1] / CELL, 0, rows - 1)
    ahead = np.arange(-1, 3)
    col = np.clip(np.floor(x).astype(int), 1, cols - 3)[:, None] + ahead
    row = np.clip(np.floor(y).astype(int), 1, rows - 3)[:, None] + ahead
    share_x = np.maximum(0, 2 - abs(col - x[:, None]))
    share_y = np.maximum(0, 2 - abs(row - y[:, None]))
    share = (share_y[:, :, None] * share_x[:, None]).reshape(-1, 16)
    row = np.repeat(row, 4, axis=1)
    col = np.tile(col, 4)
    share *= ~arena.fixed[row, col]
    stuck = np.flatnonzero(share.sum(axis=1) < 1e-9)
    if len(stuck):
        # Squeezed against an obstacle: the closest open ground takes it.
        free_row, free_col = np.nonzero(~arena.fixed)
        for i in stuck:
            distance = (free_row - y[i]) ** 2 + (free_col - x[i]) ** 2
            nearest = np.argmin(distance)
            row[i], col[i], share[i] = free_row[nearest], free_col[nearest], 1 / 16
    return row, col, share / share.sum(axis=1, keepdims=True)


def move_grains(grains, step, columns, substeps):
    """Falling soil for one tick, in place (native/grains.cpp). CUDA does the
    rest of the physics, but no faster than this: every grain adds to 27 nodes
    that others add to as well."""
    pointer = ctypes.c_void_p
    LIBRARY.moveGrains(
        pointer(grains.ctypes.data),
        len(grains),
        pointer(step.ctypes.data),
        pointer(columns.ctypes.data),
        substeps,
        native.THREADS,
        False,
    )


LIBRARY = native.load()
