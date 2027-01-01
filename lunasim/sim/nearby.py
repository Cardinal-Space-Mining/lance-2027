"""Where the bed's cells lie in the robot's frame, and what the robot has above
them. Much of a tick asks for the same cells at the same pose, so this works
them out once for the window around the robot and hands out parts of it."""

import numpy as np

from .belts import (
    BELT_FRONT_X,
    BELT_HALF_WIDTH,
    BELT_REAR_X,
    CONTACT_HALF_LENGTH,
    HALF_GAUGE,
    SHOE_HALF_WIDTH,
)
from .chassis import underside
from .fields import true_cells, under_bands
from .ground import CELL

REACH_CELLS = 108  # of the window around the robot, to each side
# Beyond the belts, for what a tick's travel adds to them.
AROUND_BELTS_M = 0.15
BELTS_X = (
    min(BELT_REAR_X, -CONTACT_HALF_LENGTH) - AROUND_BELTS_M,
    max(BELT_FRONT_X, CONTACT_HALF_LENGTH) + AROUND_BELTS_M,
)
BELTS_HALF_WIDTH = max(BELT_HALF_WIDTH, SHOE_HALF_WIDTH)


def window(pose, reach=REACH_CELLS):
    """The part of the bed within reach cells of the robot."""
    i, j = round(pose[0] / CELL), round(pose[1] / CELL)
    return np.s_[max(0, j - reach) : j + reach + 1, max(0, i - reach) : i + reach + 1]


def on_belts(u, v):
    return under_bands(u, v, HALF_GAUGE, BELT_HALF_WIDTH, BELT_REAR_X, BELT_FRONT_X)


class Nearby:
    """Each method returns shared arrays, which can only be read."""

    def __init__(self):
        self.key = self.window = None
        self.kept = {}

    def coordinates(self, arena, patch):
        """Body coordinates u, v (m) of a patch's cells."""
        return self.look_up(arena, patch, 'coordinates', None, lambda u, v: (u, v))

    def plane(self, arena, patch):
        """Height of the plane the robot stands on, at a patch's cells."""
        (base, (pitch, roll)) = arena.base[2], arena.grade
        key = base, pitch, roll
        return self.look_up(
            arena, patch, 'plane', key, lambda u, v: (base + pitch * u + roll * v,)
        )[0]

    def underside(self, arena, patch):
        """The robot's lower envelope over a patch's cells (chassis.underside)."""
        key = arena.active_cut, arena.rig.angle
        return self.look_up(arena, patch, 'underside', key, lambda u, v: (underside(u, v, *key),))[
            0
        ]

    def belts(self, arena, patch):
        """Which of a patch's cells the belts cover."""
        return self.look_up(arena, patch, 'belts', None, lambda u, v: (on_belts(u, v),))[0]

    def around_belts(self, arena, patch):
        """Rows and columns in the patch, and u and v, of its cells under and
        just beyond the belts, in the order of the patch."""

        def find(u, v):
            rows, cols = true_cells(under_bands(u, v, HALF_GAUGE, BELTS_HALF_WIDTH, *BELTS_X))
            return rows, cols, u[rows, cols], v[rows, cols]

        return self.look_up(arena, patch, 'around belts', None, find, whole=True)

    def look_up(self, arena, patch, name, key, compute, whole=False):
        """What compute gives for the coordinates of a patch, kept for the window
        while the robot stays at one pose and the key is the same. whole: the
        result isn't one value per cell, so no part of it can be handed out."""
        self.follow(arena)
        inner = within(patch, self.window)
        if inner is None or (whole and patch != self.window):
            return compute(*self.locate(arena, patch))
        if name not in self.kept or self.kept[name][0] != key:
            values = compute(*self.kept['at'])
            for value in values:
                value.flags.writeable = False
            self.kept[name] = key, values
        values = self.kept[name][1]
        return values if whole else tuple(value[inner] for value in values)

    def follow(self, arena):
        key = tuple(arena.pose), arena.z.shape
        if key != self.key:
            self.key = key
            self.window = window(arena.pose)
            self.kept = {'at': self.locate(arena, self.window)}

    @staticmethod
    def locate(arena, patch):
        x, y, yaw = arena.pose
        rows, cols = patch
        dx, dy = arena.X[0, cols] - x, arena.Y[rows, 0, None] - y
        c, s = np.cos(yaw), np.sin(yaw)
        return c * dx + s * dy, -s * dx + c * dy


def within(patch, window):
    """The patch as a part of the window, or None where it isn't one."""
    pairs = tuple(zip(patch, window, strict=True))
    if any(p.start is None or p.start < w.start or p.stop > w.stop for p, w in pairs):
        return None
    return tuple(slice(p.start - w.start, p.stop - w.start) for p, w in pairs)
