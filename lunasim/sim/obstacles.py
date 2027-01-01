"""What is placed on a new bed: craters, trenches, loose patches and rocks, from a
plan, a layout, from scans or by chance."""

import numpy as np
from scipy.ndimage import distance_transform_edt, gaussian_filter
from scipy.spatial import ConvexHull
from scipy.spatial.distance import pdist

from ..parameters import value
from ..terrain import bed as beds
from ..terrain import divider
from .chassis import NO_ROCK
from .geology import weather
from .ground import CELL, local, rotation
from .rocks import inside

CRATER_WALL_SLOPE = value('soil', 'crater_wall_slope')
CRATER_RIM_FRACTION = value('soil', 'crater_rim_fraction')
CRATER_RADIUS = np.divide(value('soil', 'crater_width_m'), 2)
CRATER_DEPTH = value('soil', 'crater_depth_m')
CRATER_POWER = value('soil', 'crater_roundness')
CRATER_RIM_WIDTH = value('soil', 'crater_rim_width')
# Gaussian sigma that rounds a crater's lip (a modelling choice, not a soil property).
CRATER_LIP_SMOOTHING_M = 0.02
CRATER_BRINK = 1.7  # half widths from its middle, where its side meets the bed
CRATER_STREAM = 702
ROCK_EXPOSED = value('rocks', 'exposed_height_m')
ROCK_SEAT_PERCENT = 30  # of the ground under a placed rock that it stands on or above
DIVIDER_STREAM = 704  # the shapes of its stones; terrain/divider.py places them


def place(arena, rng, features=None):
    """Put the features on the bed, or without any those of its layout, of the
    scans it comes from or, on the default bed, some at random."""
    if features is None and arena.layout is not None:
        features = of_layout(arena.layout)
        for divot in arena.layout.divots:
            arena.craters |= divot.out(arena.X, arena.Y) < 1
    if arena.measured is not None:
        arena.craters |= beds.pits(arena.z, CELL)
        features = []
        for stone in beds.read(arena.measured)['boulders']:
            rock(arena, rng, **stone)
    if features is None:
        features = scatter(rng)
    crater_rng = np.random.default_rng([arena.seed, CRATER_STREAM])
    for kind, x, y, *args in features:
        if kind == 'loose':
            loose_patch(arena, x, y, *args)
        elif kind == 'pit':
            pit(arena, rng, crater_rng, x, y, *args)
        elif kind == 'trench':
            trench(arena, x, y, *args)
        elif kind == 'rock':
            shape = args.pop() if args and isinstance(args[-1], dict) else {}
            rock(arena, rng, x, y, *args, **shape)
        else:
            raise ValueError(kind)


def of_layout(layout):
    """The layout's trenches, craters and rocks as features: irregular pits and
    weathered rocks, at the places and in the sizes it gives."""
    features = [['trench', t.x, t.y, t.length, t.width, t.depth, t.yaw] for t in layout.trenches]
    features += [['pit', c.x, c.y, c.diameter / 2, c.depth, c.rim_height] for c in layout.craters]
    for r in layout.rocks:
        shape = dict(yaw=r.yaw, embed=r.embed, radius=r.radius)
        features.append(['rock', r.x, r.y, r.diameter, None, r.height, None, shape])
    return features


def loose_patch(arena, x, y, radius, thickness):
    r = np.hypot(arena.X - x, arena.Y - y)
    arena.loose = np.maximum(arena.loose, thickness * np.clip((radius - r) / 0.15, 0, 1))


def trench(arena, x, y, length, width, depth, yaw):
    """A trench with its middle at (x, y): length along its axis, width from lip to
    lip."""
    if min(length, width, depth) <= 0 or depth > 0.35:
        raise ValueError('invalid trench dimensions')
    u, v = local(arena.X - x, arena.Y - y, yaw)
    margin = np.minimum(length / 2 - abs(u), width / 2 - abs(v))
    bank = min(1.15 * depth, 0.45 * min(width, length))
    arena.z -= depth * np.clip(margin / bank, 0.0, 1.0)
    arena.trenches |= margin > 0


def pit(arena, rng, crater_rng, x, y, radius=None, depth=None, rim_height=None):
    """A crater as the crew digs it: a round-bottomed bowl whose sides run out
    gently, as deep as depth in the middle and half that at radius. Its side is
    no steeper than CRATER_WALL_SLOPE, so a crater too deep for its width is
    made shallower. A little spoil may lie around it."""
    if radius is None:
        radius, depth = (rng.uniform(*limits) for limits in (CRATER_RADIUS, CRATER_DEPTH))
    # --- Outline: an irregular, slightly oval edge ---
    u, v = local(arena.X - x, arena.Y - y, rng.uniform(0, 6.28))
    angle = np.arctan2(v, u)
    aspect = rng.uniform(0.74, 1.08)
    phases = crater_rng.uniform(0, 2 * np.pi, 4)
    edge = radius * (
        1 + 0.06 * np.sin(3 * angle + phases[0]) + 0.04 * np.cos(5 * angle + phases[1])
    )
    r = np.hypot(u, v / aspect) / edge
    # --- Bowl: rounder or with a flatter floor and steeper sides ---
    power = crater_rng.uniform(*CRATER_POWER)
    steepest = 0.35 * power + 0.1  # of 0.5 ** r**power, where it falls fastest
    depth = min(depth, CRATER_WALL_SLOPE * radius / steepest)
    bowl = depth * 0.5 ** (r**power)
    # One side slumps a little lower.
    bowl *= 1 + 0.12 * np.clip(u / radius, -1, 1)
    # --- Rim: spoil thrown out of the bowl, lumpy around the edge ---
    if rim_height is None:
        rim_height = depth * crater_rng.uniform(*CRATER_RIM_FRACTION)
    lumps = (
        1
        + 0.3 * np.sin(2 * angle + phases[2])
        + 0.2 * np.sin(5 * angle + phases[3])
        + 0.25 * arena.field(crater_rng, 0.06)
    )
    rim = (
        rim_height
        * np.clip(lumps, 0.2, None)
        * np.exp(-(((r - CRATER_BRINK) / CRATER_RIM_WIDTH) ** 2))
    )
    # A shovelled lip is rounded, not a crease: smooth the cut a little.
    change = gaussian_filter(rim - bowl, CRATER_LIP_SMOOTHING_M / CELL)
    arena.z += change
    arena.loose += np.maximum(change, 0)
    arena.craters |= r < 1
    arena.pits.append(dict(x=x, y=y, diameter=radius * 2, depth=depth))
    ring = (r < 1) & (r > 0.92)
    points = np.c_[arena.X[ring], arena.Y[ring]]
    arena.outlines.append(dict(x=x, y=y, vertices=points[ConvexHull(points).vertices].tolist()))


def barrier_rocks(arena, barrier):
    """The venue's rock barrier (KSC's divider) as ordinary rocks, drawn
    for this seed (terrain/divider.py) or where the scans have them."""
    row = divider.stones(barrier, arena.seed) if barrier else []
    if arena.measured is not None:
        row = beds.read(arena.measured)['divider']
    arena.num_barrier_rocks = len(row)
    rng = arena.stream(DIVIDER_STREAM)
    for stone in row:
        rock(arena, rng, style=rng.choice(['block', 'rounded', 'split']), **stone)


def rock(
    arena, rng, x, y, length=None, width=None, height=None, style=None,
    yaw=None, embed=None, radius=None,
):  # fmt: skip
    """A weathered rock at (x, y). A layout gives its yaw, the fraction of
    its height buried below the lowest ground under it (embed), and the
    radius its plan must stay within (the generator's clearance)."""
    style = style or rng.choice(['slab', 'block', 'split', 'rounded'])
    automatic = length is None and width is None and height is None
    length = length or rng.uniform(0.29, 0.435)
    width = width or length * rng.uniform(0.57, 1.0)
    height = height or length * rng.uniform(*((0.22, 0.42) if style == 'slab' else (0.46, 0.78)))
    if yaw is None:
        yaw = rng.uniform(-np.pi, np.pi)
    if embed is None:
        z = arena.z[round(y / CELL), round(x / CELL)] - height * rng.uniform(0.06, 0.32)
    else:
        under = np.hypot(arena.X - x, arena.Y - y) <= (radius or length / 2)
        # The lowest corner of uneven ground would sink the rock into it.
        z = np.percentile(arena.z[under], ROCK_SEAT_PERCENT) - embed * height
    parts = []
    for side in [-1, 1] if style == 'split' else [0]:
        n = {'rounded': 52, 'split': 14, 'block': 17, 'slab': 22}[style]
        p = rng.normal(size=(n, 3))
        p /= np.linalg.norm(p, ord=2 if style == 'rounded' else 5, axis=1)[:, None]
        p *= rng.uniform(0.79, 1.12, (n, 1))
        p = (p - p.min(0)) / np.ptp(p, axis=0)
        p[:, :2] -= 0.5
        if side:
            p[:, 0] = 0.61 * p[:, 0] + side * 0.20
            p[:, 1] += side * 0.09
            p[:, 2] *= rng.uniform(0.7, 1.1)
        p[:, 2] += 0.22 * p[:, 0] - 0.12 * p[:, 1]
        detail_rng = np.random.default_rng([arena.seed, len(arena.rocks), side + 1, 392])
        p, faces = weather(p, detail_rng, style)
        v = p * [length, width, height] @ rotation(yaw).T + [x, y, z]
        parts.append((v, faces))
    # A tilted or split stone can extend past its nominal dimensions.
    # Bound the complete mesh before building collision and sensor data.
    if automatic:
        vertices = np.vstack([v for v, _ in parts])
        footprint = vertices[ConvexHull(vertices[:, :2]).vertices, :2]
        span = pdist(footprint).max()
        floor = arena.z[round(y / CELL), round(x / CELL)]
        exposed = vertices[:, 2].max() - floor
        plan_scale = min(1.0, 0.445 / span)
        height_rng = np.random.default_rng([*np.atleast_1d(arena.seed), len(arena.rocks), 393])
        vertical_scale = height_rng.uniform(*ROCK_EXPOSED) / max(0.02, exposed)
        for v, _ in parts:
            v[:, :2] = [x, y] + (v[:, :2] - [x, y]) * plan_scale
            v[:, 2] = floor + (v[:, 2] - floor) * vertical_scale
    if radius is not None:
        reach = max(np.hypot(*(v[:, :2] - [x, y]).T).max() for v, _ in parts)
        for v, _ in parts:
            v[:, :2] = [x, y] + (v[:, :2] - [x, y]) * min(1.0, radius / reach)
    for v, _ in parts:
        poly = v[ConvexHull(v[:, :2]).vertices, :2]
        arena.barriers.append(poly)
        x0, y0 = np.floor(poly.min(0) / CELL).astype(int).clip(0)
        x1, y1 = np.ceil(poly.max(0) / CELL).astype(int)
        patch = np.s_[y0 : y1 + 1, x0 : x1 + 1]
        footprint = inside(poly, arena.X[patch], arena.Y[patch])
        arena.fixed[patch] |= footprint
        top = top_surface(v, arena.X[patch], arena.Y[patch], footprint)
        higher = top > arena.rock_top[patch]
        arena.rock_id[patch][higher] = len(arena.rocks)
        np.maximum(arena.rock_top[patch], top, out=arena.rock_top[patch])
    arena.barrier_slots.append(list(range(len(arena.barriers) - len(parts), len(arena.barriers))))
    arena.rocks.append((style, parts))


def top_surface(vertices, x, y, footprint):
    """A rock's top height over each footprint cell of the patch whose cell
    centres are x, y: its highest vertex in the cell, or the nearest such cell's
    where none falls in it. The weathered meshes have several vertices per
    1 cm cell. NO_ROCK off the footprint."""
    top = np.full(x.shape, NO_ROCK)
    col = np.rint((vertices[:, 0] - x[0, 0]) / CELL).astype(int)
    row = np.rint((vertices[:, 1] - y[0, 0]) / CELL).astype(int)
    keep = (row >= 0) & (row < x.shape[0]) & (col >= 0) & (col < x.shape[1])
    np.maximum.at(top, (row[keep], col[keep]), vertices[keep, 2])
    covered = top > NO_ROCK
    if covered.any() and (footprint & ~covered).any():
        nearest = distance_transform_edt(~covered, return_distances=False, return_indices=True)
        top = top[tuple(nearest)]
    return np.where(footprint, top, NO_ROCK)


def scatter(rng):
    """Rocks and craters for the default arena, each clear of the others."""
    for _ in range(20):
        features = []
        for kind in ['rock', 'pit', 'rock', 'pit', 'rock', 'pit', 'rock', 'rock']:
            for _ in range(500):
                x, y = rng.uniform([2.92, 0.5], [6.38, 4.5])
                if x < 4.12 and y < 3.14 or x > 4 and y < 1.9:
                    continue
                if any(np.hypot(x - f[1], y - f[2]) < 0.86 for f in features):
                    continue
                features.append([kind, x, y])
                break
            else:
                break  # no room left for this one: start over
        else:
            return features
    raise RuntimeError('layout placement failed')
