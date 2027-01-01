"""How the soil in the hopper lies and moves, beyond its sections.

The sections of hopper.Hopper hold the load's mass and volume along the belt:
they decide how much fits and how fast it leaves. This module adds how the soil
of each section is spread across the belt, the slides where a slope is too steep
for the way the hopper leans, and the soil still falling in from the ladder.
"""

import math

import numpy as np

from ..parameters import value

WIDTH = value('motion', 'payload')[1]
SECTIONS = value('actuation', 'hopper_num_bins')
ACROSS = 17  # cells over the belt's width, about as wide as a section is long
CELL_M = WIDTH / ACROSS
Y = (np.arange(ACROSS) + 0.5) * CELL_M - WIDTH / 2
LANDING_M = 0.075  # half width over which one scoop's load comes down
SLIDE_STEP_S = 0.008  # a slide runs one cell in this time, about 3 m/s at most
SLIDE_SHARE = 0.3  # of the excess height that moves on in a step
AT_REST_M = 1.0e-5
CLODS = 24  # drawn for one scoop's load on its way down
CLOD_SPREAD_M = np.array([0.012, 0.045, 0.012])
CLOD_SCATTER_M_PER_S = np.array([0.08, 0.12, 0.08])


def excess(height, spacing, forward, backward):
    """How far each step between neighbours along the first axis is higher than
    a slope that holds: positive where soil has to move on to the next cell,
    negative where it has to come back. The limits are slopes, negative on a
    floor that leans more than the soil holds; a cell gives no more than it has."""
    fall = height[:-1] - height[1:]
    onward = np.clip(fall - forward * spacing, 0, height[:-1])
    return onward - np.clip(-fall - backward * spacing, 0, height[1:])


def limits(friction, lean):
    """The steepest slopes, measured against a floor whose far end stands
    higher by the angle lean, that fall toward that end and away from it."""
    repose = math.atan(friction)
    # Never vertical, however far the floor leans.
    return tuple(math.tan(np.clip(repose + side * lean, -1.4, 1.4)) for side in (1, -1))


class Spread:
    """The share of each section's soil in every cell across the belt."""

    def __init__(self):
        self.share = np.full((SECTIONS, ACROSS), 1 / ACROSS)

    def add(self, volume, added, profile):
        """Soil comes on top of the volume each section holds."""
        total = volume + added
        some = added > 0
        self.share[some] = (
            self.share[some] * volume[some, None] + added[some, None] * profile
        ) / total[some, None]

    def shift(self, volume, forward):
        """The belt moved everything on by one section; the last two merge."""
        rows, held = (self.share, volume) if forward else (self.share[::-1], volume[::-1])
        last, arriving = held[-1], held[-2]
        end = rows[-1].copy()
        rows[1:] = rows[:-1].copy()
        rows[0] = 1 / ACROSS
        if last > 0:
            rows[-1] = (end * last + rows[-1] * arriving) / (last + arriving)

    def transfer(self, volume, source, target, moved):
        """Some of a section's soil joins another's, before volume changes."""
        total = volume[target] + moved
        if total > 0:
            self.share[target] = (
                self.share[target] * volume[target] + self.share[source] * moved
            ) / total

    def flow(self, volume, moved):
        """Slides between neighbours, as in excess(), before volume changes."""
        cells = self.share * volume[:, None]
        source = np.arange(len(moved)) + (moved < 0)
        flux = self.share[source] * moved[:, None]
        cells[:-1] -= flux
        cells[1:] += flux
        total = cells.sum(axis=1)
        some = total > 0
        self.share[some] = np.maximum(0, cells[some]) / total[some, None]
        self.share[~some] = 1 / ACROSS

    def level(self, height, friction, lean, steps):
        """Slides across the belt, given each section's mean height."""
        some = np.flatnonzero(height > 0)
        scale = height[some] * ACROSS
        cells = (self.share[some] * scale[:, None]).T
        slopes = limits(friction, lean)
        for _ in range(steps):
            moved = SLIDE_SHARE * excess(cells, CELL_M, *slopes)
            if np.abs(moved).max(initial=0) < AT_REST_M:
                break
            cells[:-1] -= moved
            cells[1:] += moved
        self.share[some] = (cells / scale).T

    def fit(self, height, ceiling):
        """Flatten what would stand higher than the walls hold."""
        peak = self.share.max(axis=1) * ACROSS * height
        over = peak > ceiling
        above = np.maximum(peak - height, 1e-12)  # flat rows can round to over
        keep = np.clip((ceiling - height)[over] / above[over], 0, 1)
        self.share[over] = 1 / ACROSS + keep[:, None] * (self.share[over] - 1 / ACROSS)


class Falling:
    """Soil between the ladder's crest and the load, in the hopper's frame. For
    show only: its mass counts as loaded when it leaves the scoop."""

    def __init__(self):
        self.points = np.empty((0, 3))
        self.velocity = np.empty((0, 3))
        self.volume = np.empty(0)

    def add(self, volume, start, speed, rng):
        size = rng.uniform(0.25, 1.0, CLODS) ** 4
        velocity = rng.normal(0, CLOD_SCATTER_M_PER_S, (CLODS, 3)) - [speed, 0, 0]
        # The scoop empties over a moment, not all at once.
        lead = rng.uniform(0, 0.05, (CLODS, 1))
        points = start + rng.normal(0, CLOD_SPREAD_M, (CLODS, 3)) + velocity * lead
        self.points = np.vstack([self.points, points])
        self.velocity = np.vstack([self.velocity, velocity])
        self.volume = np.append(self.volume, volume * size / size.sum())

    def move(self, surface, pitch, dt):
        """Fall for dt, until below surface(x, y)."""
        if not len(self.volume):
            return
        gravity = 9.81 * np.array([math.sin(pitch), 0, -math.cos(pitch)])
        self.points += self.velocity * dt + 0.5 * gravity * dt**2
        self.velocity += gravity * dt
        self.points[:, 1] = np.clip(self.points[:, 1], Y[0], Y[-1])
        up = self.points[:, 2] > surface(self.points[:, 0], self.points[:, 1])
        self.points, self.velocity = self.points[up], self.velocity[up]
        self.volume = self.volume[up]
