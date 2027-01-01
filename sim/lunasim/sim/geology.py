"""Watertight weathered rock meshes and the tree of boxes that finds their triangles."""

import ctypes
from functools import cache

import numpy as np
from scipy.spatial import ConvexHull, HalfspaceIntersection

from .. import native

GROUND_ID = 1  # the ray tracer's material for the bed
LIP_M = 0.3  # deeper than soil at the bed's edge ever sinks


@cache
def sphere(levels=5):
    phi = (1 + np.sqrt(5)) / 2
    v = np.array(
        [np.roll([0.0, i, j * phi], k) for i in [-1, 1] for j in [-1, 1] for k in range(3)]
    )
    v /= np.linalg.norm(v, axis=1, keepdims=True)
    f = ConvexHull(v).simplices
    a, b, c = v[f].transpose(1, 0, 2)
    back = (np.cross(b - a, c - a) * a).sum(1) < 0
    f[back] = f[back, ::-1]
    for _ in range(5):
        edges = np.stack((f, np.roll(f, -1, axis=1)), axis=-1).reshape(-1, 2)
        pairs, ids = np.unique(np.sort(edges, axis=1), axis=0, return_inverse=True)
        mid = v[pairs].mean(1)
        d, e, g = ids.reshape(-1, 3).T + len(v)
        v = np.vstack([v, mid / np.linalg.norm(mid, axis=1, keepdims=True)])
        a, b, c = f.T
        f = np.vstack([np.c_[a, d, g], np.c_[d, b, e], np.c_[g, e, c], np.c_[d, e, g]])
    return v, f


def weather(vertices, rng, style):
    # Retain each coarse stone's fracture planes, round the joins and erode
    # inward at progressively finer scales. Radial sampling avoids UV seams.
    u, faces = sphere()
    center = vertices.mean(0)
    planes = ConvexHull(vertices - center).equations
    # Keep broad, nearly planar cleavage faces. A soft maximum restricted
    # to nearby faces bevels the edges without rounding off the whole stone.
    power = dict(rounded=26, block=70, slab=80, split=60)[style]
    inv = np.maximum(0, u @ planes[:, :3].T / -planes[:, 3])
    peak = inv.max(axis=1)
    r = np.sum((inv / peak[:, None]) ** power, axis=1) ** (-1 / power) / peak
    relief = np.zeros(len(u))
    # Fracture steps with broken edges instead of circumferential grooves.
    axis = rng.normal(size=3)
    axis[2] += 2
    axis /= np.linalg.norm(axis)
    for _ in range(rng.integers(2, 5)):
        normal = axis + rng.normal(0, 0.14, 3)
        offset = u @ normal - rng.uniform(-0.6, 0.65)
        offset += 0.021 * np.sin(u @ rng.normal(0, 13, 3))
        relief += rng.uniform(-0.03, 0.03) * np.tanh(offset / 0.024)
    # Spalls remove small wedges along exposed ridges.
    for _ in range(32):
        direction = rng.normal(size=3)
        direction /= np.linalg.norm(direction)
        size = rng.uniform(0.06, 0.34)
        dist = np.sqrt(np.maximum(0, 2 - 2 * (u @ direction)))
        relief -= rng.uniform(0.12, 0.35) * np.maximum(0, size - dist)
    for freq, amp in [(9, 0.015), (25, 0.007), (56, 0.004), (96, 0.002)]:
        directions = rng.normal(size=(3, 8))
        directions /= np.linalg.norm(directions, axis=0)
        relief += amp * np.sin(freq * (u @ directions) + rng.uniform(0, 6.28, 8)).sum(1) / 2
    # The broken faces are nearly flat: the cameras add their fine grain.
    relief *= 0.45
    # Break off several oblique faces. Intersect in ray space so the
    # fracture remains watertight and is visible in the depth returns.
    cuts = rng.normal(size=(rng.integers(3, 7), 3))
    cuts[:, 2] = rng.uniform(0.08, 0.85, len(cuts))
    cuts /= np.linalg.norm(cuts, axis=1, keepdims=True)
    reach = u @ cuts.T
    support = np.max(r[:, None] * reach, axis=0)
    plane = support * rng.uniform(0.62, 0.89, len(cuts))
    r = np.minimum(r, np.min(plane / np.maximum(0.01, reach), axis=1))
    p = u * (grounded(u, r) * (1 + relief))[:, None]
    # Widen the base a little relative to the crown.
    p[:, :2] *= 1 - 0.10 * p[:, 2:3]
    p = (p - p.min(0)) / np.ptp(p, axis=0)
    return vertices.min(0) + p * np.ptp(vertices, axis=0), faces


def unique_rows(rows):
    """np.unique by rows, with where each row went, sooner."""
    order = np.lexsort(rows.T[::-1])
    rows = rows[order]
    new = np.r_[True, (rows[1:] != rows[:-1]).any(axis=1)]
    went = np.empty(len(rows), int)
    went[order] = np.cumsum(new) - 1
    return rows[new], went


def fragment(rng, levels):
    """A piece of broken rock that just fits in the cube from -1 to 1: a skewed
    block with corners knocked off. Each face has vertices of its own, so its
    edges stay sharp; levels is how often its triangles are divided."""
    sides = np.vstack([np.eye(3), -np.eye(3)]) + rng.normal(0, 0.16, (6, 3))
    corners = rng.choice([-1, 1], (rng.integers(3, 7), 3)) * rng.uniform(0.35, 1, (1, 3))
    corners = corners + rng.normal(0, 0.25, corners.shape)
    normals = np.vstack([sides, corners])
    normals /= np.linalg.norm(normals, axis=1, keepdims=True)
    reach = np.r_[rng.uniform(0.8, 1.0, 6), rng.uniform(0.95, 1.25, len(corners))]
    solid = HalfspaceIntersection(np.column_stack([normals, -reach]), np.zeros(3))
    hull = ConvexHull(solid.intersections)
    a, b, c = hull.points[hull.simplices].transpose(1, 0, 2)
    back = (np.cross(b - a, c - a) * hull.equations[:, :3]).sum(axis=1) < 0
    b[back], c[back] = c[back], b[back].copy()
    triangles = np.stack([a, b, c], axis=1)
    faces = unique_rows(np.round(hull.equations, 6))[1]
    for _ in range(levels):
        a, b, c = triangles.transpose(1, 0, 2)
        d, e, g = (a + b) / 2, (b + c) / 2, (c + a) / 2
        quarters = (a, d, g), (d, b, e), (g, e, c), (d, e, g)
        triangles = np.concatenate([np.stack(corner, axis=1) for corner in quarters])
        faces = np.tile(faces, 4)
    # The same point moves alike in every face it belongs to: no gaps.
    keys = np.column_stack([np.repeat(faces, 3), np.round(triangles.reshape(-1, 3), 9)])
    keys, index = unique_rows(keys)
    points = keys[:, 1:]
    for frequency, height in ((3, 0.035), (9, 0.02), (24, 0.012))[:levels]:
        waves = np.sin(points @ rng.normal(0, frequency, (3, 5)) + rng.uniform(0, 6.28, 5))
        points = points * (1 + height * waves.sum(axis=1, keepdims=True) / 2)
    points = 2 * (points - points.min(axis=0)) / np.ptp(points, axis=0) - 1
    return points, index.reshape(-1, 3)


def grounded(u, r):
    """Fill out the stone below its widest level. One tossed on a bed comes to
    rest on a broad side: it does not balance on a narrow foot."""
    level = np.hypot(u[:, 0], u[:, 1])
    turn = np.arctan2(u[:, 1], u[:, 0])
    sectors = np.linspace(-np.pi, np.pi, 37)
    sector = np.clip(np.digitize(turn, sectors) - 1, 0, 35)
    widest = [np.argmax(np.where(sector == k, r * level, 0)) for k in range(36)]
    middle = (sectors[1:] + sectors[:-1]) / 2
    girth = np.interp(turn, middle, (r * level)[widest], period=2 * np.pi)
    start = np.interp(turn, middle, u[widest, 2], period=2 * np.pi)
    height = np.interp(turn, middle, (r * u[:, 2])[widest], period=2 * np.pi)
    lowest = (u[:, 2] * r).min()
    # A foot that hardly narrows at first, then draws in to the lowest point:
    # find where each ray leaves it.
    near, far = np.zeros(len(u)), np.full(len(u), 4 * r.max())
    for _ in range(24):
        at = (near + far) / 2
        depth = (height - at * u[:, 2]) / (height - lowest)
        width = girth * (0.97 - 0.55 * np.clip(depth, 0, 1) ** 2)
        within = (at * level < width) & (depth < 1)
        near, far = np.where(within, at, near), np.where(within, far, at)
    share = np.clip((start - u[:, 2]) / 0.2, 0, 1)
    return np.maximum(r, r + share * (near - r))


def apron(z, extent, cell=0.01, step=4):
    """Triangles of the soil between the bed's edge and the walls of the venue,
    whose soil covers the rectangle extent (x0, y0, x1, y1): under the pipes
    behind the edge, and the half of the arena the robot doesn't use. It starts
    as high as the edge and levels out within a metre. A lip hangs from its
    inner edge, so that no ray slips between the two when the soil there moves."""
    rows, cols = z.shape
    across, up = (np.unique(np.r_[np.arange(0, n - 1, step), n - 1]) for n in (cols, rows))
    ring = np.vstack(
        [
            np.column_stack([np.zeros(len(across) - 1, int), across[:-1]]),
            np.column_stack([up[:-1], np.full(len(up) - 1, cols - 1)]),
            np.column_stack([np.full(len(across) - 1, rows - 1), across[:0:-1]]),
            np.column_stack([up[:0:-1], np.zeros(len(up) - 1, int)]),
        ]
    )
    row, col = ring.T
    inner = np.column_stack([col * cell, row * cell, z[row, col]])
    x0, y0, x1, y1 = extent
    outer, foot = inner.copy(), inner.copy()
    outer[:, 0] = np.select([col == 0, col == cols - 1], [x0, x1], outer[:, 0])
    outer[:, 1] = np.select([row == 0, row == rows - 1], [y0, y1], outer[:, 1])
    reach = np.abs(outer - inner).max(axis=1)
    outer[:, 2] *= np.maximum(0, 1 - reach)
    foot[:, 2] -= LIP_M
    chunks = []
    for near, far in ((inner, outer), (foot, inner)):
        a, b, c, d = near, far, np.roll(far, -1, axis=0), np.roll(near, -1, axis=0)
        for corners in ((a, b, c), (a, c, d)):
            u, v = corners[1] - corners[0], corners[2] - corners[0]
            normal = np.cross(u, v)
            normal /= np.linalg.norm(normal, axis=1, keepdims=True)
            chunks.append(np.c_[corners[0], u, v, np.full(len(u), GROUND_ID), np.tile(normal, 3)])
    return np.vstack(chunks)


def tree(rocks, ground=None):
    """The rocks' triangles, and any of the ground's, for the ray tracer."""
    if not rocks and ground is None:
        return np.zeros((1, 8)), np.empty((0, 19))
    chunks = [] if ground is None else [ground]
    for i, (_, parts) in enumerate(rocks):
        for v, f in parts:
            a, b, c = v[f].transpose(1, 0, 2)
            normals = np.zeros_like(v)
            area = np.cross(b - a, c - a)
            for column in f.T:
                np.add.at(normals, column, area)
            normals /= np.maximum(np.linalg.norm(normals, axis=1, keepdims=True), 1e-14)
            chunks.append(
                np.c_[a, b - a, c - a, np.full(len(f), 100 + i), normals[f].reshape(len(f), 9)]
            )
    return triangle_tree(np.vstack(chunks))


def triangle_tree(tris):
    """A tree of boxes that finds the triangles a ray meets, and the triangles in
    its order (native/meshes.cpp)."""
    tris = np.ascontiguousarray(tris, float)
    nodes, order = np.empty((2 * len(tris), 8)), np.empty(len(tris), np.int32)
    pointers = (ctypes.c_void_p(array.ctypes.data) for array in (tris, nodes, order))
    count = native.load().buildTree(len(tris), *pointers, native.THREADS)
    return nodes[:count].copy(), tris[order]


def tree_links(nodes):
    """For refit: the parent of each node of a triangle_tree and the leaf that
    holds each triangle."""
    boxes, leaves = np.flatnonzero(nodes[:, 7] == 0), np.flatnonzero(nodes[:, 7])
    parents = np.zeros(len(nodes), np.int32)
    children = nodes[boxes, 6].astype(int)
    parents[children] = parents[children + 1] = boxes
    leaves = leaves[np.argsort(nodes[leaves, 6])]
    return parents, np.repeat(leaves, nodes[leaves, 7].astype(int)).astype(np.int32)


def refit(nodes, tris, links, rows):
    """Recompute a triangle_tree's boxes in place after the triangles in rows
    moved, and return which nodes those are. links are its tree_links. The tree
    keeps its shape: a pushed rock moves a few centimetres a tick."""
    parents, leaves = links
    touched, changed = np.unique(leaves[rows]), np.empty(len(nodes), np.int32)
    count = native.load().refitTree(
        *(ctypes.c_void_p(array.ctypes.data) for array in (nodes, tris, parents, touched)),
        len(touched),
        ctypes.c_void_p(changed.ctypes.data),
    )
    return changed[:count]


def pigments(rng, n):
    """Grey to tan field stone, with correlated mineral colours. The KSC rocks
    are as pale as the soil that dusts them."""
    value = rng.uniform(0.20, 0.31, (n, 1))
    warmth = rng.uniform(0.0, 0.14, n)
    return value * np.column_stack((1 + warmth, 1 - 0.15 * warmth, 0.95 - warmth))
