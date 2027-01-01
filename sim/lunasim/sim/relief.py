"""The shape of a new bed before anything is placed on it: its unevenness, how
loose it lies, the ruts of earlier runs and the clods on top."""

import numpy as np
from scipy.ndimage import gaussian_filter, zoom

from ..parameters import value
from ..terrain import bed as beds
from ..terrain import looseness
from . import arena_cad
from .ground import CELL, LOOSE_REPOSE_SLOPE, H, W, X, local

# (feature size m, amplitude m) of each smooth noise layer.
RELIEF = ((1.0, 0.021), (0.29, 0.009), (0.072, 0.004), (0.022, 0.0018), (0.01, 0.0009))
# A layout's surface already has the larger hills (terrain/grid.py's 2 m noise in
# four octaves): only the relief finer than this is added to it.
LAYOUT_RELIEF_BELOW_M = 0.1
REPOSE_SPREAD, REPOSE_LUMP, _ = value('soil', 'repose_unevenness')
BED_LOOSE_MEAN, BED_LOOSE_SPREAD = value('soil', 'bed_loose_m')
LEAST_LOOSE_M = 0.003
# Ruts left in the arena by earlier passes: part of the starting terrain,
# so they keep LANCE's gauge whichever robot is simulated.
OLD_RUT_HALF_GAUGE = 0.316
OLD_PRINT = 0.5  # how much of its tread an old rut still shows
NUM_OLD_RUTS = 7
NUM_CLODS = 1250
# Random streams: how loose a generated bed is, and where; where loose soil rests
# a little steeper or flatter; the clods.
LOOSENESS_STREAM, REPOSE_STREAM, SURFACE_CLOD_STREAM = 705, 735, 402


def field_samples(rng, scale, width_m, height_m):
    return rng.normal(size=(round(height_m / scale) + 1, round(width_m / scale) + 1))


def field(rng, scale, width_m=W, height_m=H, shape=X.shape):
    """Smooth noise over a width_m x height_m bed sampled at shape, with
    features about scale metres across."""
    a = field_samples(rng, scale, width_m, height_m)
    return zoom(a, np.divide(shape, a.shape), order=3)


def surface(arena, rng, roughness):
    """The height of the new bed, and where on it the robot starts unless the
    plan says otherwise."""
    if arena.layout is None and arena.measured is None:
        return roughness * sum(arena.field(rng, s) * a for s, a in RELIEF), [1.0, 3.65, 0.0]
    # The generator's rolling surface or the scans', with LunaSIM's finer relief on it.
    fine = sum(arena.field(rng, s) * a for s, a in RELIEF if s < LAYOUT_RELIEF_BELOW_M)
    if arena.measured is None:
        base = arena.layout.grid.sample(arena.layout.base, arena.X, arena.Y)
        return base + roughness * fine, arena.layout.spawn
    start = beds.read(arena.measured)['start']
    return beds.surface(arena.measured, arena.X, arena.Y) + roughness * fine, start


def loose_cover(arena, rng):
    """How thick the loose soil lies over each cell (m)."""
    venue = arena_cad.read_venue(arena.venue)
    layout, x, y = arena.layout, arena.X, arena.Y
    cover = BED_LOOSE_MEAN
    if layout is not None:
        noise = arena.field(arena.stream(LOOSENESS_STREAM), looseness.PATCH_M)
        cover = looseness.cover(looseness.drawn(arena.zones, x, y, noise, CELL))
    elif 'bed_looseness' in venue:
        rated = venue['bed_looseness']
        if arena.measured is not None:
            rated = beds.looseness(arena.measured, rated)
        cover = looseness.cover(looseness.rated(rated, x, y))
    loose = np.maximum(LEAST_LOOSE_M, cover + BED_LOOSE_SPREAD * arena.field(rng, 0.45))
    if layout is not None:
        loose = np.maximum(loose, layout.grid.sample(layout.loose, x, y))
    return loose


def uneven_repose(arena):
    """Loose soil's steepest slope in each cell. Lumps hold it steeper in some
    places than in others, so a slide leaves a rough face and not a plane."""
    rng = np.random.default_rng([REPOSE_STREAM, *np.atleast_1d(arena.seed)])
    lumps = gaussian_filter(rng.standard_normal(arena.X.shape), REPOSE_LUMP / CELL)
    return LOOSE_REPOSE_SLOPE * np.exp(REPOSE_SPREAD * lumps / lumps.std())


def tints(arena, rng):
    """How light or dark the soil is over each cell, for the cameras."""
    strengths = {0.065: 0.02, 0.35: 0.025, 0.01: 0.03}
    if not arena.ray_geometry:
        # What comes next must still get the same random numbers.
        for scale in strengths:
            field_samples(rng, scale, arena.width_m, arena.height_m)
        return None
    tint = 1
    for scale, strength in strengths.items():
        tint = tint + strength * arena.field(rng, scale)
    return np.clip(tint, 0.72, 1.3)


def old_ruts(arena, rng, roughness):
    """Remnant ridges from earlier passes and raking."""
    for _ in range(NUM_OLD_RUTS):
        x, y, yaw = rng.uniform([0, 0, 0], [arena.width_m, arena.height_m, np.pi])
        u, v = local(arena.X - x, arena.Y - y, yaw)
        if arena.ray_geometry:
            arena.finish.old_rut(u, v, yaw, x, y, OLD_RUT_HALF_GAUGE, OLD_PRINT)
        r = np.abs(np.abs(v) - OLD_RUT_HALF_GAUGE)
        arena.z += (
            roughness
            * np.exp(-((u / 1.1) ** 4))
            * (
                0.004 * np.exp(-(((r - 0.065) / 0.022) ** 2))
                - (0.005 + 0.003 * np.cos(105 * u)) * np.exp(-((r / 0.05) ** 4))
            )
        )


def clods(arena, work, roughness):
    """Break up the grid with clods and partly embedded gravel, fewer where the
    crew's work levelled the bed."""
    rng = np.random.default_rng([arena.seed, SURFACE_CLOD_STREAM])
    left = 1 - 0.75 * work.scraped - 0.4 * work.raked
    rows, cols = arena.X.shape
    for _ in range(NUM_CLODS):
        j, i = rng.integers([6, 6], [rows - 6, cols - 6])
        patch = np.s_[j - 5 : j + 6, i - 5 : i + 6]
        r = rng.uniform(0.009, 0.034)
        d2 = ((arena.X[patch] - i * CELL) ** 2 + 1.4 * (arena.Y[patch] - j * CELL) ** 2) / r**2
        height = roughness * left[j, i] * rng.uniform(0.003, 0.016)
        arena.z[patch] += height * np.maximum(0, 1 - d2) ** 0.65
