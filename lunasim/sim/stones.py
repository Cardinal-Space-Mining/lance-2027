"""Stones mixed into the regolith: pebbles everywhere, bigger ones deeper down.

They lie hidden in the bed until something uncovers them. A scoop that meets
one drags on it until it breaks out of the soil and is flung out ahead of the
cutter. Only pebbles that fit into a scoop may ride up into the hopper and leave
with the load. A big stone deep in firm soil takes many scoops to scrape loose,
and shears the rivets of some of them (excavation.py). That ended LANCE-2's
second run at KSC 2026 (docs/calibration.md, Stones in the bed).

The bed's soil does not know of them: a stone takes no room in it and its own
weight counts in no load. Nor do the tracks climb them: the robot presses a
stone it drives over into the soil. The rocks on the bed are obstacles of
another kind (rocks.py).
"""

import numpy as np
from scipy.ndimage import distance_transform_edt
from scipy.spatial.transform import Rotation

from ..parameters import value
from . import packing
from .geology import fragment
from .ground import CELL, FLOOR, LOOSE_REPOSE_SLOPE, local

NONE, KSC, HARMLESS = CONDITIONS = ('none', 'ksc', 'harmless')
KINDS = value('stones', 'small'), value('stones', 'large')
EXPONENT = value('stones', 'size_exponent')
LEAST_DEPTH = np.transpose(value('stones', 'least_depth_m'))
DEEPEST = value('stones', 'depth_m')
WIDTH_SHARE, THICKNESS_SHARE = np.reshape(value('stones', 'shape'), (2, 2))
WEDGE = value('stones', 'wedge')
SCRAPED = value('stones', 'scraped')
DENSITY = value('rocks', 'density_kg_per_m3')
FRICTION = value('rocks', 'ground_friction')
LOOSE_GRIP, COMPACT_GRIP = value('stones', 'grip_pa')
ROLLING_SLOPE = LOOSE_REPOSE_SLOPE * 0.8
RADIUS = value('excavation', 'impact_radius_m')
HALF_WIDTH = value('cutter', 'drum_half_width_m')
LIFT_LIMIT = value('excavation', 'lift_limit_n')
KEPT = value('excavation', 'stones_kept')
SCOOP_DEPTH, *_ = value('motion', 'stand_in_parts')['scoop']
PULLEY = value('motion', 'ladder_pulleys')[-1][2]
PAYLOAD_LENGTH, _, PAYLOAD_START, PAYLOAD_BASE = value('motion', 'payload')

G = 9.81
FIRST_ID = 100  # of the rocks' materials, which the stones' follow
IN_BED, IN_SCOOP, IN_HOPPER, FALLING = range(4)
STREAM = 1213  # random stream of where they lie and what becomes of them
SHAPES = 12  # different meshes of each fineness
FINER_M = 0.05, 0.12  # lengths from which a stone is drawn with more triangles
SOLID_SHARE = 0.9  # of the ellipsoid around it that a broken stone fills
LEAST_REACH_M = 0.002  # a tooth that reaches no farther into a stone slides over it
SUNK = 0.5  # of its half height that a stone lies in the soil it fell on
RING = np.column_stack([f(np.arange(8) * np.pi / 4) for f in (np.cos, np.sin)])
MOVED_M = 0.002  # a stone that moved less is not drawn again


class Stones:
    """Every array has one entry per stone."""

    def __init__(self, arena, condition=KSC):
        if condition not in CONDITIONS or condition == NONE:
            raise ValueError(f'stones: {condition!r} is not one of {", ".join(CONDITIONS)}')
        self.condition = condition
        self.rng = arena.stream(STREAM)
        kinds = [self.kind(arena, *kind) for kind in KINDS]
        self.half, buried = (np.concatenate(parts) for parts in zip(*kinds))
        n = len(buried)
        self.size = 2 * np.cbrt(self.half.prod(axis=1))  # of the ellipsoid's equal sphere
        self.mass = DENSITY * SOLID_SHARE * np.pi / 6 * self.size**3
        turns = self.rng.uniform(-np.pi, np.pi, n), *self.rng.normal(0, 0.4, (2, n))
        self.turn = Rotation.from_euler('zyx', np.column_stack(turns)).as_matrix()
        self.at = self.scatter(arena, buried)
        self.where = np.full(n, IN_BED)
        self.hold = np.ones(n)  # share of its first hold in the soil
        self.scoop = np.full(n, -1)
        self.aboard = np.zeros((n, 3))  # in the hopper: along the belt, across, height
        self.velocity = np.zeros((n, 3))
        self.shape = self.rng.integers(SHAPES, size=n)
        self.hits = 0

    @property
    def breaks(self):
        return self.condition != HARMLESS

    def __len__(self):
        return len(self.size)

    # --- The population -------------------------------------------------------

    def kind(self, arena, per_m3, shortest, longest):
        """Half axes (longest first) and depths of the tops of one kind."""
        n = self.rng.poisson(per_m3 * arena.width_m * arena.height_m * DEEPEST)
        most, least = shortest**-EXPONENT, longest**-EXPONENT
        length = (most - self.rng.random(n) * (most - least)) ** (-1 / EXPONENT)
        width = length * self.rng.uniform(*WIDTH_SHARE, n)
        thickness = width * self.rng.uniform(*THICKNESS_SHARE, n)
        half = np.column_stack([length, width, thickness]) / 2
        buried = self.rng.uniform(0, DEEPEST, n)
        there = buried >= np.interp(length, *LEAST_DEPTH)
        return half[there], buried[there]

    def scatter(self, arena, buried):
        """Their centres: anywhere clear of walls and rocks, no part showing."""
        room = distance_transform_edt(~arena.fixed) * CELL
        room[[0, -1]] = room[:, [0, -1]] = 0
        at = np.empty((len(buried), 3))
        for k, (half, depth) in enumerate(zip(self.half, buried)):
            while True:
                x, y = self.rng.uniform(0, [arena.width_m, arena.height_m])
                row, col = round(y / CELL), round(x / CELL)
                if room[row, col] > half[0]:
                    break
            at[k] = x, y, arena.z[row, col] - depth
        at[:, 2] -= self.half_height
        return at

    @property
    def half_height(self):
        """From each stone's centre to its top as it lies."""
        return np.sqrt(((self.turn[:, 2] * self.half) ** 2).sum(axis=1))

    # --- Its geometry ---------------------------------------------------------

    def mesh(self, k):
        """Vertices about the centre, and faces."""
        levels = 1 + np.searchsorted(FINER_M, 2 * self.half[k, 0])
        points, faces = fragment(np.random.default_rng([STREAM, self.shape[k]]), levels)
        return points * self.half[k] @ self.turn[k].T, faces

    def parts(self):
        """The stones as geology.tree takes the rocks."""
        meshes = [self.mesh(k) for k in range(len(self))]
        return [('stone', [(points + at, faces)]) for (points, faces), at in zip(meshes, self.at)]

    def drawn(self, arena):
        """The stones' triangles are in the arena's tree, as they lie now."""
        ids = arena.tris[:, 9] - FIRST_ID - len(arena.rocks)
        order = np.argsort(ids, kind='stable')
        edges = np.searchsorted(ids[order], np.arange(len(self) + 1))
        self.rows = [np.sort(order[a:b]) for a, b in zip(edges[:-1], edges[1:])]
        self.drawn_at, self.drawn_turn = self.at.copy(), self.turn.copy()

    def redraw(self, arena):
        """Move the triangles of the stones that moved. One on board is drawn
        with the robot (robot/moving_cad.py) and waits below the bed."""
        at = self.at.copy()
        aboard = (self.where == IN_SCOOP) | (self.where == IN_HOPPER)
        at[aboard] = np.column_stack(
            [self.drawn_at[aboard, :2], np.full(aboard.sum(), FLOOR - 0.2)]
        )
        moved = np.abs(at - self.drawn_at).max(axis=1) > MOVED_M
        if not moved.any():
            return
        tris = arena.tris
        for k in np.flatnonzero(moved):
            block = tris[self.rows[k]]
            turn = self.drawn_turn[k] @ self.turn[k].T  # of row vectors
            block[:, :3] = (block[:, :3] - self.drawn_at[k]) @ turn + at[k]
            for start in (3, 6, 10, 13, 16):
                block[:, start : start + 3] = block[:, start : start + 3] @ turn
            tris[self.rows[k]] = block
        self.drawn_at[moved], self.drawn_turn[moved] = at[moved], self.turn[moved]
        rows = np.concatenate([self.rows[k] for k in np.flatnonzero(moved)])
        arena.geometry_moved(np.sort(rows))

    def on_board(self, arena, hinge, axes, scoops):
        """Triangles and material of each stone in a scoop or in the hopper.
        scoops are the scoops' centres in the frame of hinge and axes."""
        for k in np.flatnonzero((self.where == IN_SCOOP) | (self.where == IN_HOPPER)):
            if self.where[k] == IN_SCOOP:
                local = scoops[self.scoop[k]]
            else:
                along, across, height = self.aboard[k]
                local = PAYLOAD_START + PAYLOAD_LENGTH - along, across, PAYLOAD_BASE + height
            points, faces = self.mesh(k)
            yield points[faces] + hinge + axes @ local, FIRST_ID + len(arena.rocks) + k

    def record(self):
        """Where each one lies and how big it is, for a recording's truth."""
        return [
            dict(center=at.round(4).tolist(), size=(2 * half).round(4).tolist())
            for at, half in zip(self.at, self.half)
        ]

    # --- In the cutter --------------------------------------------------------

    def meet(self, arena, lane, pose, depth, center):
        """The stone in the way of a scoop that passes under the drum on the
        side of lane, how hard it holds the scoop (N), and whether it comes
        loose. (None, 0, False) if none is."""
        x, y, yaw = pose
        u, v = local(self.at[:, 0] - x, self.at[:, 1] - y, yaw)
        plane = arena.base[2] + arena.grade[0] * u + arena.grade[1] * v
        half = self.size / 2
        slim = np.sqrt(np.maximum(0, half**2 - np.maximum(0, abs(v) - HALF_WIDTH) ** 2))
        reach = RADIUS + slim - np.hypot(u - center, self.at[:, 2] - plane + depth - RADIUS)
        reach[(self.where != IN_BED) | (slim == 0) | (v * np.sign(lane) < -half)] = 0
        k = int(np.argmax(reach))
        if reach[k] < LEAST_REACH_M:
            return None, 0.0, False
        grip = self.grip(arena, k)
        # A tooth that reaches a little way into a round stone lifts the
        # cutter over it. The lift holds the cutter down with a limited force,
        # which bounds the pull however far the tooth reaches in.
        share = min(reach[k] / half[k], 0.999)
        catch = LIFT_LIMIT * min(1.0, np.sqrt(2 * share) / (1 - share))
        self.hold[k] *= SCRAPED
        self.hits += catch >= grip
        return k, min(catch, grip), catch >= grip

    def grip(self, arena, k):
        """The force (N) that breaks a stone out of the soil around it."""
        half = self.size[k] / 2
        rows, cols = self.cells(arena, self.at[k, :2] + half * RING)
        surface, foot = arena.z[rows, cols], self.at[k, 2] - half
        around = np.clip((surface - foot) / (2 * half), 0, 1)
        buried = around.mean()
        # Moved and loose soil lies on top: what counts is how much of the stone it reaches down to.
        moved = arena.damage[rows, cols] + (1 - packing.RATIO) * arena.loose[rows, cols]
        firm = surface - np.maximum(moved, arena.loose[rows, cols])
        intact = np.clip((firm - foot) / (2 * half), 0, around).sum() / max(around.sum(), 1e-9)
        pressure = LOOSE_GRIP + (COMPACT_GRIP - LOOSE_GRIP) * intact
        return self.mass[k] * G + self.hold[k] * buried * WEDGE * pressure * np.pi * half**2

    def fits(self, k):
        """Into a scoop, lying as flat as it can."""
        return 2 * self.half[k, 1] <= SCOOP_DEPTH

    def dig_up(self, arena, k, scoop, front):
        """A scoop tore stone k loose. It flings it out ahead of the cutter,
        whose foremost point is front, or takes a pebble along."""
        if self.fits(k) and self.rng.random() < KEPT:
            self.where[k], self.scoop[k] = IN_SCOOP, scoop
        else:
            self.fling(arena, k, front)

    def fling(self, arena, k, front):
        """As fast as the scoops' edges run, like the spray of soil."""
        x, y, yaw = arena.pose
        across = (self.at[k, :2] - [x, y]) @ [-np.sin(yaw), np.cos(yaw)]
        across = np.clip(across, -HALF_WIDTH, HALF_WIDTH)
        self.at[k] = arena.base + arena.R @ [front + self.half[k, 1], across, RADIUS]
        speed = abs(arena.rig.chain_speed) * RADIUS / PULLEY * self.rng.uniform(0.6, 1.1)
        angle = self.rng.uniform(np.pi / 12, np.pi / 3)
        sideways = self.rng.normal(across / HALF_WIDTH, 0.4) * 0.8 * speed
        self.velocity[k] = arena.R @ [
            speed * np.cos(angle) + arena.chassis.speed,
            sideways,
            speed * np.sin(angle),
        ]
        self.where[k], self.scoop[k] = FALLING, -1

    def riding(self, scoop):
        return np.flatnonzero((self.where == IN_SCOOP) & (self.scoop == scoop))

    def let_go(self, arena, scoop, front):
        """The chain runs backwards: what a scoop carried falls out of it."""
        for k in self.riding(scoop):
            self.fling(arena, k, front)

    def tip_out(self, arena, scoop, lane):
        """A scoop empties over the crest onto the load."""
        bin = arena.rig.bin
        for k in self.riding(scoop):
            along = self.rng.uniform(0.1, 0.6) * PAYLOAD_LENGTH
            across = lane + self.rng.normal(0, 0.03)
            height = bin.surface(
                np.array([PAYLOAD_START + PAYLOAD_LENGTH - along]), np.array([across])
            )
            self.aboard[k] = along, across, height[0] - PAYLOAD_BASE + 0.5 * self.half[k, 2]
            self.where[k], self.scoop[k] = IN_HOPPER, -1

    # --- On their own ---------------------------------------------------------

    def advance(self, arena, dt):
        self.unload(arena, dt)
        self.fall(arena, dt)
        self.press_in(arena)
        self.come_to_rest(arena)
        if arena.ray_geometry:
            self.redraw(arena)

    def unload(self, arena, dt):
        """Stones in the hopper move with the belt and drop off its end."""
        moved = arena.rig.load_speed * dt
        aboard = np.flatnonzero(self.where == IN_HOPPER)
        if not moved or not len(aboard):
            return
        self.aboard[aboard, 0] = np.maximum(0, self.aboard[aboard, 0] + moved)
        lip = arena.rig.lip(arena)
        for k in aboard[self.aboard[aboard, 0] >= PAYLOAD_LENGTH]:
            self.at[k] = lip.to_world(np.array([0.0, self.aboard[k, 1], self.half[k, 2]]))
            self.velocity[k] = lip.velocity
            self.where[k] = FALLING

    def fall(self, arena, dt):
        for k in np.flatnonzero(self.where == FALLING):
            for _ in range(5):
                self.velocity[k, 2] -= G * dt / 5
                ahead = self.at[k] + self.velocity[k] * dt / 5
                if arena.fixed[self.cells(arena, ahead[None, :2])][0]:
                    self.velocity[k, :2] = 0
                    ahead[:2] = self.at[k, :2]
                self.at[k] = ahead
                rest = self.floor(arena, k) + SUNK * self.half[k, 2]
                if self.at[k, 2] <= rest:
                    self.slide_out(arena, k)
                    self.lie_flat(k)
                    self.at[k, 2] = self.floor(arena, k) + SUNK * self.half[k, 2]
                    self.where[k], self.hold[k] = IN_BED, 1.0
                    break

    def slide_out(self, arena, k):
        """Where a stone that comes down moving stops."""
        speed = np.hypot(*self.velocity[k, :2])
        reach = speed**2 / (2 * FRICTION * G)
        if reach > CELL:
            ahead = self.at[k, :2] + self.velocity[k, :2] / speed * reach
            path = np.linspace(self.at[k, :2], ahead, int(reach / CELL) + 2)
            free = np.cumsum(arena.fixed[self.cells(arena, path)]) == 0
            if free.any():
                self.at[k, :2] = path[free][-1]

    def lie_flat(self, k):
        yaw = np.arctan2(self.turn[k, 1, 0], self.turn[k, 0, 0])
        self.turn[k] = Rotation.from_euler('z', yaw).as_matrix()

    def floor(self, arena, k):
        """What a falling stone lands on: the bed, or an offload lying on it
        that has yet to become part of it."""
        rows, cols = self.cells(arena, self.at[k, None, :2])
        height = arena.z[rows, cols][0]
        stream = arena.rig.stream
        if len(stream):
            points = stream.positions[~stream.held]
            near = np.hypot(*(points[:, :2] - self.at[k, :2]).T) < self.half[k, 0]
            under = points[near & (points[:, 2] < self.at[k, 2]), 2]
            height = max(height, np.percentile(under, 50)) if len(under) else height
        return height

    def press_in(self, arena):
        """The robot pushes a stone it stands on down into the soil."""
        from .chassis import belt_envelope, underside

        x, y, yaw = arena.pose
        near = np.flatnonzero(
            (self.where == IN_BED) & (np.hypot(self.at[:, 0] - x, self.at[:, 1] - y) < 0.8)
        )
        u, v = local(self.at[near, 0] - x, self.at[near, 1] - y, yaw)
        lowest = np.minimum(underside(u, v, arena.active_cut, arena.rig.angle), belt_envelope(u, v))
        lowest += arena.base[2] + arena.grade[0] * u + arena.grade[1] * v
        self.at[near, 2] = np.minimum(self.at[near, 2], lowest - self.half_height[near])

    def come_to_rest(self, arena):
        """A stone the soil has left hanging drops, and rolls down a slope that
        is too steep for it."""
        rows, cols = self.cells(arena, self.at[:, :2])
        clear = self.at[:, 2] - arena.z[rows, cols]
        for k in np.flatnonzero((self.where == IN_BED) & (clear > 0)):
            half = max(CELL, self.half[k, 1])
            ring = arena.z[self.cells(arena, self.at[k, :2] + half * RING)]
            downhill = -2 / len(RING) * ring @ RING / half
            slope = np.hypot(*downhill)
            if slope > ROLLING_SLOPE:
                ahead = self.at[k, :2] + downhill / slope * 1.5 * CELL
                there, here = (self.cells(arena, at[None]) for at in (ahead, self.at[k, :2]))
                if not arena.fixed[there][0] and arena.z[there][0] < arena.z[here][0]:
                    self.at[k, :2] = ahead
            self.at[k, 2] = min(self.at[k, 2], self.floor(arena, k) + SUNK * self.half_height[k])

    @staticmethod
    def cells(arena, points):
        rows, cols = arena.z.shape
        col, row = np.rint(np.asarray(points) / CELL).astype(int).T
        return np.clip(row, 0, rows - 1), np.clip(col, 0, cols - 1)
