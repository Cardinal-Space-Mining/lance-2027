"""How the bed's surface was left, for the cameras only: pressed smooth, an old
crust or freshly loosened, the tread and boot prints on it, and how much soil has
come or gone there, which gives it other crumbs.

The bed is a height per 1 cm cell, too coarse for a cleat's edge or a crumb.
Each cell keeps what a camera needs to draw them (native/surface.h Finish);
nothing here changes the soil. The values are set by eye from the 2026 KSC
broadcast (docs/physics.md, "How the arena looks").
"""

import numpy as np

from .belts import (
    AXLES,
    CLEAT_LENGTH,
    CLEAT_PITCH,
    CONTACT_HALF_LENGTH,
    HALF_GAUGE,
    SHOE_HALF_WIDTH,
)
from .ground import CELL
from .nearby import window

STATE, HEADING, ALONG, ACROSS, PRINT, TURNED = range(6)

FRESHENED_M = 0.004  # soil that moved this far up or down is mostly fresh
BLURRED_M = 0.003  # and this much blurs the print on it
SMEAR_M_PER_S = 0.12  # a belt slipping along itself this fast smears its print
SKID_M_PER_S = 0.60  # sideways it only draws the grooves out into arcs
TOUCHING_M = 0.012  # a belt this close above the soil prints it
BELT_REACH = 75  # cells around the robot's centre that hold its belts
PRESSED, SCUFFED = -0.55, 0.45  # the state a rolling and a sliding shoe leave
SCRAPED = -0.30  # and the scoops, on the floor of their cut
BURIED_M = 0.006  # soil fallen back onto that floor hides it

BOOT_LENGTH_M, BOOT_WIDTH_M = 0.29, 0.105


class Finish:
    def __init__(self, X, Y, *, visual=True):
        self.X, self.Y = X, Y
        self.cells = np.zeros((*X.shape, 6), np.float32) if visual else None
        self.before = None  # the bed's height when last looked at
        self.cuts = []  # what the scoops cut in this tick: patch, mask and height left
        self.fresh_rows = 0, len(X)  # not yet on the GPU

    def weathered(self, coarse, fine):
        """An old bed: crusted, a little looser here and firmer there."""
        self.cells[..., STATE] = np.clip(0.06 + 0.16 * coarse + 0.08 * fine, -0.35, 0.6)

    def print(self, patch, mask, heading, x, y, strength, state=None):
        """Print a pattern on mask of a patch, or on given rows and columns of
        it: along heading, with its own origin at (x, y). strength above 0 is a
        track's tread, below a boot's."""
        cells = self.cells[patch]
        c, s = np.cos(heading), np.sin(heading)
        where = mask if isinstance(mask, tuple) else (mask,)
        cells[(*where, HEADING)] = heading
        cells[(*where, ALONG)] = -(c * x + s * y)
        cells[(*where, ACROSS)] = -(c * y - s * x)
        cells[(*where, PRINT)] = strength
        if state is not None:
            cells[(*where, STATE)] = state

    def old_rut(self, u, v, heading, x, y, half_gauge, strength):
        """A worn pair of tracks along u through (x, y)."""
        mask = (abs(u) < 1.1) & (abs(abs(v) - half_gauge) < SHOE_HALF_WIDTH)
        everywhere = np.s_[:, :]
        self.print(everywhere, mask, heading, x, y, strength * np.exp(-((u[mask] / 0.9) ** 4)))

    def boot(self, x, y, heading, strength):
        """A boot's sole at (x, y). Returns the patch around it, how far along
        the sole each cell lies (-1 to 1) and its outline (below 1 inside), or
        None at the edge of the bed."""
        reach = int(BOOT_LENGTH_M / 2 / CELL) + 2
        rows, cols = self.X.shape
        i, j = round(x / CELL), round(y / CELL)
        if not (reach <= i < cols - reach and reach <= j < rows - reach):
            return None
        patch = np.s_[j - reach : j + reach + 1, i - reach : i + reach + 1]
        c, s = np.cos(heading), np.sin(heading)
        dx, dy = self.X[patch] - x, self.Y[patch] - y
        u = (c * dx + s * dy) / (BOOT_LENGTH_M / 2)
        v = (c * dy - s * dx) / (BOOT_WIDTH_M / 2)
        waist = 0.78 + 0.22 * np.cos(2 * np.pi * (u - 0.35))
        outline = abs(u) ** 3 + abs(v / waist) ** 2.5
        if self.cells is not None:
            self.print(patch, outline < 1, heading, x, y, -strength, -0.45 * strength)
        return patch, u, outline

    def scrape(self, patch, mask, height):
        """Scoops cut mask of a patch down to height."""
        self.cuts.append((patch, mask, height))

    def smooth_cuts(self, a):
        """The floor that the scoops left is smooth where no soil fell back on it."""
        for patch, mask, height in self.cuts:
            buried = np.maximum(a.z[patch][mask] - height, 0) / BURIED_M
            state = self.cells[patch][mask, STATE]
            self.cells[patch][mask, STATE] = state + np.exp(-buried) * (SCRAPED - state)
        self.cuts = []

    def update(self, a, patch, belts, speed, turn_rate):
        """Follow one tick of arena a: where soil moved in patch it is fresh,
        and under the belts it is pressed and takes their tread."""
        z = a.z[patch]
        if self.before is None or self.before.shape != a.z.shape:
            self.before = a.z.copy()
        moved = abs(z - self.before[patch])
        self.before[patch] = z
        stirred = moved > 2e-5
        for rows, cols in self.tread(a, belts, speed, turn_rate):
            stirred[rows - patch[0].start, cols - patch[1].start] = False
        rows, cols = np.nonzero(stirred)
        if len(rows):
            depth = moved[rows, cols]
            rows, cols = rows + patch[0].start, cols + patch[1].start
            state = self.cells[rows, cols, STATE]
            self.cells[rows, cols, STATE] = state + (1 - state) * -np.expm1(-depth / FRESHENED_M)
            self.cells[rows, cols, PRINT] *= np.exp(-depth / BLURRED_M)
            self.cells[rows, cols, TURNED] += depth
            self.changed(int(rows.min()), int(rows.max()) + 1)
        self.smooth_cuts(a)
        near = self.around(a.pose, BELT_REACH)
        self.changed(near[0].start, near[0].stop)

    def around(self, pose, reach):
        """The part of the bed within reach cells of the robot."""
        i, j = round(pose[0] / CELL), round(pose[1] / CELL)
        rows, cols = self.X.shape
        return np.s_[
            max(0, j - reach) : min(rows, j + reach + 1),
            max(0, i - reach) : min(cols, i + reach + 1),
        ]

    def tread(self, a, belts, speed, turn_rate):
        """Press the belts' tread into the soil they touch; returns the rows and
        columns of these cells for each belt."""
        x, y, yaw = a.pose
        c, s = np.cos(yaw), np.sin(yaw)
        pitch, roll = a.grade
        everywhere = np.s_[:, :]
        rows, cols, u, v = a.nearby.around_belts(a, window(a.pose))
        first_row, first_col = (part.start for part in window(a.pose))
        rows, cols = rows + first_row, cols + first_col
        under = (abs(u) < CONTACT_HALF_LENGTH) & ~a.fixed[rows, cols]
        beneath = []
        for k, side in enumerate((1, -1)):
            belt = under & (abs(v - side * HALF_GAUGE) < SHOE_HALF_WIDTH)
            at = u[belt]
            sole = a.base[2] + pitch * at + roll * v[belt]
            sole += np.interp(at, AXLES, a.chassis.offset[k])
            touching = a.z[rows[belt], cols[belt]] > sole - TOUCHING_M
            if not touching.any():
                continue
            pressed = rows[belt][touching], cols[belt][touching]
            beneath.append(pressed)
            along = belts[k] - (speed - turn_rate * side * HALF_GAUGE)
            sideways = abs(turn_rate * at[touching])
            firm = np.exp(-abs(along) / SMEAR_M_PER_S - sideways / SKID_M_PER_S)
            # The groove is centred on the cleat the soil model presses in.
            shift = a.travel[k] + (CLEAT_PITCH - CLEAT_LENGTH) / 2
            origin = np.array([x, y]) - shift * np.array([c, s])
            origin += side * HALF_GAUGE * np.array([-s, c])
            self.print(everywhere, pressed, yaw, *origin, np.maximum(firm, 1e-3))
            left = PRESSED * firm + SCUFFED * (1 - firm)
            self.cells[(*pressed, STATE)] += 0.5 * (left - self.cells[(*pressed, STATE)])
        return beneath

    def changed(self, first, end):
        """Rows that differ from what the cameras last took."""
        self.fresh_rows = min(self.fresh_rows[0], first), max(self.fresh_rows[1], end)

    def take_changes(self):
        """The rows that changed since the last call, as a slice."""
        first, end = self.fresh_rows
        self.fresh_rows = len(self.cells), 0
        return slice(first, max(first, end))
