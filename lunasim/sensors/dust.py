"""Dust that the ladder, the tracks and offloading raise, and what the LiDAR makes of it.

Measured on both KSC 2026 runs, in the livestream and in the raw sweeps
(docs/calibration.md, Dust). The humps of lidar_errors.py are the near and dense
part of it, thrown up by the teeth. This is the rest: a haze that hangs over the bed.

**Two clouds** lie over the arena and not over the robot, one from the ladder and the hopper and
one from the tracks. They spread, drift with the hall's air and settle, the tracks' dust sooner.
A track raises it where it leaves the soil: behind the robot when it drives forward, where the
LiDAR doesn't look, and in front of it when it backs up, where it does.

**The LiDAR** shows only some of it: what is about 1.0 to 1.3 m away from the sensor. There
the thicker the cloud, the more beams end in it. They come back a little short and far
brighter than soil. Which beams do goes by patches that stay at their place of the arena.
"""

import numpy as np

from ..parameters import value

STREAM = 742  # random stream of how dusty digs are, and of the patches

DIGGING, PER_METRE, PER_KG = value('dust', 'raised')
USUAL_MPS = value('lidar_errors', 'hump_strength')[0]
FASTEST = 1.5  # times the usual chain speed, from which it raises no more
VARIES = value('dust', 'varies')
AHEAD_M = value('dust', 'ahead_m')
BEHIND_M = value('dust', 'behind_m')
START_M = value('dust', 'start_spread_m')
SPREADING = value('dust', 'spreading_m2_per_s')
DRIFT_MPS = np.array(value('dust', 'drift_mps'))
LADDER_SETTLES_S, TRACKS_SETTLE_S = value('dust', 'settles_s')
SEEN_DEPTH = value('dust', 'seen_depth')
HEAVY = value('dust', 'heavy')

LENGTH_M = np.array(value('dust', 'beam_length_m'))
SHARE = np.array(value('dust', 'beam_share'))
QUANTILES = np.array(value('dust', 'short_quantiles'))
SHORT_M = np.array(value('dust', 'short_m'))  # a row for each length
SIGNAL = np.array(value('dust', 'signal'))

SIZE_M = value('dust', 'patch_m')
LASTS_S = value('dust', 'patch_lasts_s')
GRAIN = value('dust', 'patch_grain')

CELL_M = 0.1
MARGIN_M = 1.0  # of air around the bed, for dust to drift off into
STEP_S = 0.05  # at most, for the spreading to be stable
CLEAR = 1e-3  # optical depth from which there is nothing to see
NEW_SPELL_S = 6.0  # without raising any, until the next is a dig or a drive of its own
WAVES = 60
LEAST, MOST = 0.002, 0.95  # chance of a beam to end in dust: none below, no more above
JITTER = 0.12  # spread of how deep in its patch a beam reads


class Cloud:
    """Optical depth straight down through the dust of one kind, in cells over the arena."""

    def __init__(self, width_m, height_m, settles_s):
        self.settles_s = settles_s
        self.quiet_s = np.inf  # since anything raised dust
        self.dusty = 1.0  # this dig or drive, against the usual
        self.x = np.arange(-MARGIN_M, width_m + MARGIN_M + CELL_M, CELL_M)
        self.y = np.arange(-MARGIN_M, height_m + MARGIN_M + CELL_M, CELL_M)
        # With a rim of clear air that spares the edges a case of their own.
        self.air = np.zeros((len(self.y) + 2, len(self.x) + 2))

    @property
    def depth(self):
        return self.air[1:-1, 1:-1]

    def gather(self, dt, risen, rng):
        """A tick. risen: the places where dust comes up in it, x, y and how much at the usual
        dustiness (raise_at)."""
        self.advance(dt)
        risen = [(x, y, amount) for x, y, amount in risen if amount > 0]
        if not risen:
            self.quiet_s += dt
            return
        if self.quiet_s > NEW_SPELL_S:
            self.dusty = rng.uniform(*VARIES)
        self.quiet_s = 0.0
        for x, y, amount in risen:
            self.raise_at(x, y, self.dusty * amount)

    def raise_at(self, x, y, amount):
        """Dust comes up around a place. amount: its optical depth times its area (m2)."""
        across = np.exp(-0.5 * ((self.x - x) / START_M) ** 2)
        along = np.exp(-0.5 * ((self.y - y) / START_M) ** 2)
        self.depth[:] += amount / (2 * np.pi * START_M**2) * along[:, None] * across

    def advance(self, dt):
        """Spread, drift and settle. What leaves the edge is gone."""
        if self.depth.max() < CLEAR:
            self.air[:] = 0
            return
        steps = int(np.ceil(dt / STEP_S - 1e-9))
        for _ in range(steps):
            self.move(dt / steps)
        self.air *= np.exp(-dt / self.settles_s)

    def move(self, dt):
        spread = SPREADING * dt / CELL_M**2
        x, y = 0.5 * DRIFT_MPS * dt / CELL_M
        air = self.air
        west, east = air[1:-1, :-2], air[1:-1, 2:]
        south, north = air[:-2, 1:-1], air[2:, 1:-1]
        self.depth[:] = (
            (1 - 4 * spread) * self.depth
            + (spread + x) * west
            + (spread - x) * east
            + (spread + y) * south
            + (spread - y) * north
        )

    def at(self, x, y, more=None):
        """Between the cells' middles; nothing outside. more: another cloud, to add."""
        depth = self.depth if more is None else self.depth + more.depth
        column, row = (x - self.x[0]) / CELL_M, (y - self.y[0]) / CELL_M
        rows, columns = depth.shape
        inside = (column >= 0) & (column < columns - 1) & (row >= 0) & (row < rows - 1)
        column, row = np.where(inside, column, 0), np.where(inside, row, 0)
        i, j = row.astype(int), column.astype(int)
        u, v = column - j, row - i
        near = (1 - u) * depth[i, j] + u * depth[i, j + 1]
        far = (1 - u) * depth[i + 1, j] + u * depth[i + 1, j + 1]
        return np.where(inside, (1 - v) * near + v * far, 0.0)


class Patches:
    """A field over the arena and time in patches of all sizes. The small ones change quicker."""

    def __init__(self, rng):
        self.rng = rng
        size = np.exp(rng.uniform(*np.log(SIZE_M), WAVES))
        lasts = np.exp(np.interp(np.log(size), np.log(SIZE_M), np.log(LASTS_S)))
        turn = rng.uniform(0, 2 * np.pi, WAVES)
        self.waves = 2 * np.pi / size * np.array([np.cos(turn), np.sin(turn)])
        self.pace = 2 * np.pi / lasts * rng.normal(0, 0.5, WAVES)
        self.phase = rng.uniform(0, 2 * np.pi, WAVES)

    def rank(self, x, y, seconds):
        """The share of all places, 0 to 1, where the field is lower than here."""
        # In single precision: this is most of what dust costs a sweep.
        places = np.column_stack([x, y, np.ones(len(x))]).astype(np.float32)
        turns = np.vstack([self.waves, (self.pace * seconds + self.phase) % (2 * np.pi)])
        waves = np.cos(places @ turns.astype(np.float32)).sum(axis=1)
        grain = self.rng.normal(size=len(x))
        field = np.sqrt((1 - GRAIN**2) * 2 / WAVES) * waves + GRAIN * grain
        return 0.5 * (1 + np.tanh(0.8 * field))  # close to the normal distribution's


class Dust:
    """The dust of one run, tick by tick, and the beams of its LiDAR that end in it."""

    def __init__(self, rng, size_m, heavy=False):
        """size_m: the bed's, along x and y."""
        self.rng = rng
        self.ladder = Cloud(*size_m, LADDER_SETTLES_S)
        self.tracks = Cloud(*size_m, TRACKS_SETTLE_S)
        self.patches = Patches(rng)
        self.much = HEAVY if heavy else 1.0
        self.seconds = 0.0

    def stir(self, dt, chain_mps, teeth, offloaded=(0.0, None), trails=()):
        """A tick. chain_mps: the chain's speed where it runs in the soil, 0 where it
        doesn't. teeth: x, y and heading of the ladder's front in the arena. offloaded:
        soil that left the hopper in the tick (kg), and where. trails: where the tracks
        leave the soil (treads.trails)."""
        self.seconds += dt
        x, y, yaw = teeth
        speed = min(FASTEST, abs(chain_mps) / USUAL_MPS)
        dug = x + AHEAD_M * np.cos(yaw), y + AHEAD_M * np.sin(yaw), speed * DIGGING * dt
        kg, lip = offloaded
        fallen = (*lip[:2], PER_KG * kg) if kg > 0 else (0.0, 0.0, 0.0)
        self.ladder.gather(dt, [dug, fallen], self.rng)
        thrown = [
            (x + BEHIND_M * np.cos(way), y + BEHIND_M * np.sin(way), PER_METRE * mps * dt)
            for x, y, way, mps in trails
        ]
        self.tracks.gather(dt, thrown, self.rng)

    def level(self, x, y):
        """How much of what the LiDAR could show of the dust it shows at a place, 0 to 1."""
        depth = self.ladder.at(x, y, self.tracks)
        return np.minimum(self.much * (1 - np.exp(-depth / SEEN_DEPTH)), 1.0)

    def veil(self, distance, signal, sweep, spared):
        """Stop the beams of a sweep that end in dust, in place, and say which. distance is
        inf where a beam met nothing. spared: beams that dust does nothing to."""
        ended = np.zeros(len(distance), bool)
        if not (self.ladder.depth.any() or self.tracks.depth.any()):
            return ended
        near = np.flatnonzero((distance > LENGTH_M[0]) & (distance < LENGTH_M[-1]) & ~spared)
        length = distance[near]
        x, y = (sweep.origins[near, :2] + length[:, None] * sweep.directions[near, :2]).T
        chance = np.minimum(self.level(x, y) * np.interp(length, LENGTH_M, SHARE), MOST)
        dusty = chance > LEAST
        near, length, chance = near[dusty], length[dusty], chance[dusty]
        x, y = x[dusty], y[dusty]
        rank = self.patches.rank(x, y, self.seconds)
        hit = rank > 1 - chance
        # 0 at the edge of its patch, 1 in the middle, where the dust is thickest.
        inside = (rank[hit] - 1 + chance[hit]) / chance[hit]
        met, length = near[hit], length[hit]
        distance[met] = length - self.shortfall(length, inside)
        signal[met] = np.interp(self.rng.random(len(met)), *SIGNAL)
        ended[met] = True
        return ended

    def shortfall(self, length, inside):
        """How much too short (m) beams read in dust, the most in the middle of a patch."""
        inside = np.clip(inside + self.rng.normal(0, JITTER, len(inside)), 0, 1)
        row = np.interp(length, LENGTH_M, np.arange(len(LENGTH_M)))
        i = np.minimum(row.astype(int), len(LENGTH_M) - 2)
        column = np.interp(inside, QUANTILES, np.arange(len(QUANTILES)))
        j = np.minimum(column.astype(int), len(QUANTILES) - 2)
        u, v = column - j, row - i
        near = (1 - u) * SHORT_M[i, j] + u * SHORT_M[i, j + 1]
        far = (1 - u) * SHORT_M[i + 1, j] + u * SHORT_M[i + 1, j + 1]
        return (1 - v) * near + v * far
