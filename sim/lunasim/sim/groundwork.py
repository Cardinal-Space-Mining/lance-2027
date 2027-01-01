"""How the crew left the bed before the match.

Between matches at KSC people fill the pits, rake or scrape the bed level and
walk over it. In the 2026 broadcast a match starts anywhere between a bed raked
smooth and one covered in boot prints. Every seed draws its own: how much of
the bed is trampled and where, and whether the rest was raked or scraped.
"""

import numpy as np
from scipy.ndimage import distance_transform_edt, gaussian_filter

from ..parameters import value
from .ground import CELL

TRAMPLED_SHARE = value('groundwork', 'trampled_share')
RAKED_SHARE = value('groundwork', 'raked_share')
PRINTS_PER_M2 = value('groundwork', 'prints_per_m2')
PRINT_DEPTH_M = value('groundwork', 'print_depth_m')
UNEVEN_M = value('groundwork', 'uneven_m')
FURROW_SPACING_M = value('groundwork', 'furrow_spacing_m')
FURROW_HEIGHT_M = value('groundwork', 'furrow_height_m')
SEAM_HEIGHT_M = value('groundwork', 'seam_height_m')

STRAY_PRINTS = 0.05  # a levelled bed is stepped on this much as often
STROKE_M, RAKE_HALF_WIDTH_M = (0.7, 1.5), 0.24
STROKES_PER_M2 = 5.0  # enough to cover the raked soil two or three times
SEAMS_PER_M2 = 1.3
STEPS = (3, 9)
STRIDE_M, FEET_APART_M = 0.62, 0.17
LEVELLED_CELLS = 5  # raking and scraping take out what is smaller
CLEAR_CELLS = 2, 8  # from a rock, a pit or a wall: nothing done, all done
KEEP_OFF = 17  # cells from a boot's middle to a rock, a pit or a wall


def share_of(noise, share, soft=0.35):
    """1 where noise is among its highest share, blending to 0 around it."""
    edge = np.quantile(noise, 1 - share)
    return np.clip((noise - edge) / soft + 0.5, 0, 1)


class Groundwork:
    def __init__(self, a, rng, trampled=None):
        share = rng.uniform(*TRAMPLED_SHARE) if trampled is None else trampled
        raked = rng.uniform(*RAKED_SHARE)
        patches = a.field(rng, 0.9) + 0.5 * a.field(rng, 0.35)
        self.trampled = share_of(patches, share)
        self.raked = (1 - self.trampled) * share_of(a.field(rng, 1.3), raked)
        self.scraped = 1 - self.trampled - self.raked
        self.rng = rng
        self.a = a
        self.num_prints = 0

    def shares(self):
        """How much of the bed is which, for the record."""
        parts = dict(trampled=self.trampled, raked=self.raked, scraped=self.scraped)
        shares = {name: round(float(part.mean()), 3) for name, part in parts.items()}
        return shares | dict(boot_prints=self.num_prints)

    def apply(self, relief, levelled=True):
        """Shape the bed and its surface. relief scales every height, like the
        arena's roughness: at 0 only the looks change. A bed taken from scans is
        not levelled again: it only gets the boot prints, blurred in the scans."""
        a = self.a
        kept = distance_transform_edt(~(a.fixed | a.craters))
        near, far = CLEAR_CELLS
        clear = np.clip((kept - near) / (far - near), 0, 1)
        level = clear * (self.raked + self.scraped) * min(1.0, relief)
        if levelled:
            change = 0.85 * level * (gaussian_filter(a.z, LEVELLED_CELLS) - a.z)
            change += relief * clear * (self.furrows() + self.seams() + self.unevenness())
            self.move(np.s_[:, :], change)
        cells = a.finish.cells
        if cells is not None:
            cells[..., 0] += 0.20 * self.trampled + 0.30 * self.raked - 0.25 * self.scraped
            cells[..., 4] *= 1 - clear * (self.raked + self.scraped)
        self.walk_about(relief)

    def move(self, patch, change):
        """Raise or lower the loose soil on top; the firm soil below stays."""
        a = self.a
        a.z[patch] += change
        a.loose[patch] = np.maximum(0.003, a.loose[patch] + change)

    def unevenness(self):
        a, rng = self.a, self.rng
        noise = a.field(rng, 0.33) + 0.45 * a.field(rng, 0.13)
        return UNEVEN_M * self.trampled * noise

    def strokes(self, weight, per_m2):
        """Centres and headings of work done on the soil that weight marks."""
        a, rng = self.a, self.rng
        total = weight.sum()
        count = rng.poisson(per_m2 * total * CELL**2)
        if not count:
            return []
        cells = rng.choice(weight.size, count, p=(weight / total).ravel())
        rows, cols = np.unravel_index(cells, weight.shape)
        lines = rng.normal(rng.uniform(0, np.pi), 0.35, count)  # mostly one way
        return list(zip(a.X[rows, cols], a.Y[rows, cols], lines, strict=True))

    def along(self, x, y, heading, half_length, half_width):
        """The patch around a stroke, and the distances along and across it."""
        a = self.a
        rows, cols = a.X.shape
        reach = int((half_length + half_width) / CELL) + 2
        i, j = round(x / CELL), round(y / CELL)
        patch = np.s_[max(0, j - reach) : j + reach + 1, max(0, i - reach) : i + reach + 1]
        dx, dy = a.X[patch] - x, a.Y[patch] - y
        c, s = np.cos(heading), np.sin(heading)
        return patch, c * dx + s * dy, c * dy - s * dx

    def furrows(self):
        """What a rake's teeth leave, each stroke over the ones before."""
        rng, height = self.rng, np.zeros(self.a.z.shape)
        spacing = rng.uniform(*FURROW_SPACING_M)  # one rake
        for x, y, heading in self.strokes(self.raked, STROKES_PER_M2):
            half = rng.uniform(*STROKE_M) / 2
            patch, u, v = self.along(x, y, heading, half, RAKE_HALF_WIDTH_M)
            v = v + 0.02 * np.sin(rng.uniform(1, 3) * u + rng.uniform(0, 6.28))
            wave = np.cos(2 * np.pi * v / spacing)
            wave += 0.3 * wave**2 - 0.15  # troughs narrower than crests
            # The rake is lifted in and out, and its outer teeth bite less.
            here = np.exp(-((u / half) ** 6) - (v / RAKE_HALF_WIDTH_M) ** 8)
            crest = rng.uniform(*FURROW_HEIGHT_M) / 2
            height[patch] += here * (crest * wave - height[patch])
        return height * self.raked

    def seams(self):
        """The low ridges that a scraping board leaves along its edge."""
        rng, height = self.rng, np.zeros(self.a.z.shape)
        for x, y, heading in self.strokes(self.scraped, SEAMS_PER_M2):
            half = rng.uniform(*STROKE_M) / 2
            patch, u, v = self.along(x, y, heading, half, 0.05)
            v = v + 0.03 * np.sin(rng.uniform(1, 4) * u)
            ridge = np.exp(-((v / 0.014) ** 2) - (u / half) ** 6)
            height[patch] = np.maximum(height[patch], rng.uniform(*SEAM_HEIGHT_M) * ridge)
        return height * self.scraped

    def walk_about(self, relief):
        rng = self.rng
        weight = STRAY_PRINTS + self.trampled
        wanted = PRINTS_PER_M2 * weight.sum() * CELL**2
        for x, y, _ in self.strokes(weight, PRINTS_PER_M2):
            if self.num_prints >= wanted:
                break
            heading, worn = rng.uniform(-np.pi, np.pi), rng.uniform(0.35, 1.0)
            for step in range(rng.integers(*STEPS)):
                side = 1 if step % 2 else -1
                heading += rng.normal(0, 0.16)
                foot_x = x - side * FEET_APART_M / 2 * np.sin(heading)
                foot_y = y + side * FEET_APART_M / 2 * np.cos(heading)
                if not self.free(foot_x, foot_y):
                    break
                turned = heading + side * 0.12 + rng.normal(0, 0.05)
                self.step_on(foot_x, foot_y, turned, worn * rng.uniform(0.6, 1.0), relief)
                x += STRIDE_M / 2 * np.cos(heading)
                y += STRIDE_M / 2 * np.sin(heading)

    def free(self, x, y):
        """Whether a boot fits at (x, y), clear of rocks, walls and pits."""
        a = self.a
        rows, cols = a.X.shape
        i, j = round(x / CELL), round(y / CELL)
        if not (KEEP_OFF < i < cols - KEEP_OFF and KEEP_OFF < j < rows - KEEP_OFF):
            return False
        around = np.s_[j - KEEP_OFF : j + KEEP_OFF + 1, i - KEEP_OFF : i + KEEP_OFF + 1]
        return not (a.fixed[around].any() or a.craters[around].any())

    def step_on(self, x, y, heading, strength, relief):
        """One boot print: soil pressed flat below its surroundings, deepest at
        heel and ball, and some of it squeezed up around the edge."""
        a = self.a
        found = a.finish.boot(x, y, heading, strength)
        if found is None:
            return
        self.num_prints += 1
        patch, u, outline = found
        z = a.z[patch]
        sole = np.clip((1.12 - outline) / 0.3, 0, 1)
        give = np.clip(0.6 + 8 * a.loose[patch].mean(), 0.6, 1.5)  # looser soil gives more
        depth = relief * give * self.rng.uniform(*PRINT_DEPTH_M)
        level = np.average(z, weights=sole)
        floor = level - depth * (0.9 + 0.25 * np.cos(2 * np.pi * u))
        rim = 0.35 * depth * np.exp(-(((outline - 1.7) / 0.6) ** 2)) * (1 - sole)
        self.move(patch, min(1.0, relief) * 0.85 * sole * (floor - z) + rim)
