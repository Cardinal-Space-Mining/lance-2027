"""The ray tracer's trees find the hits a search of every triangle finds."""

import ctypes as ct
import unittest

import numpy as np

from lunasim import native
from lunasim.sim.geology import refit, tree_links, triangle_tree

LIB = native.load()
LIMIT_M = 20.0


def triangles(rng, count):
    """Small triangles in a 4 m cube, as the ray tracer takes them."""
    corner = rng.uniform(-2, 2, (count, 3))
    edges = rng.normal(0, 0.3, (count, 6))
    normal = np.cross(edges[:, :3], edges[:, 3:])
    normal /= np.linalg.norm(normal, axis=1, keepdims=True)
    return np.c_[corner, edges, 100 + np.arange(count), np.tile(normal, 3)]


def nearest(tris, origins, rays):
    """Distance and id of each ray's nearest hit, trying every triangle."""
    a, u, v = tris[:, :3], tris[:, 3:6], tris[:, 6:9]
    best = np.full(len(rays), LIMIT_M)
    ids = np.zeros(len(rays))
    for k, (o, d) in enumerate(zip(origins, rays)):
        h = np.cross(d, v)
        det = (u * h).sum(1)
        s = o - a
        q = np.cross(s, u)
        with np.errstate(divide='ignore', invalid='ignore'):
            along_u, along_v = (s * h).sum(1) / det, (q @ d) / det
            t = (v * q).sum(1) / det
        hit = (along_u >= 0) & (along_v >= 0) & (along_u + along_v <= 1) & (t > 1e-6)
        if hit.any():
            t = np.where(hit, t, np.inf)
            best[k], ids[k] = t.min(), tris[t.argmin(), 9]
    return best, ids


def trace(origins, rays, tree=None, structure=None):
    """Hits over a flat bed far below the triangles."""
    bed = np.full((3, 3), -50, np.float32)
    empty = np.zeros((1, 9))
    hits = np.empty((len(rays), 5))
    lit = np.zeros((len(rays), 3), np.float32)

    def pointers(pair):
        return [ct.c_void_p(x.ctypes.data) for x in pair] if pair else [None, None]

    data = [ct.c_void_p(x.ctypes.data) for x in (bed, empty, empty)]
    LIB.trace(
        *(3, 3, 0, ct.c_double(0.01), ct.c_double(-49.9), *data, len(rays)),
        *(ct.c_void_p(x.ctypes.data) for x in (origins, rays, hits)),
        *(None, ct.c_void_p(lit.ctypes.data), 1),
        *(*pointers(tree), *[None] * 5, *pointers(structure), 3),
    )
    return hits


class RayTreesTest(unittest.TestCase):
    def setUp(self):
        self.rng = np.random.default_rng(12)
        self.tris = triangles(self.rng, 700)
        self.origins = self.rng.uniform(-3, 3, (400, 3))
        rays = self.rng.normal(size=(400, 3))
        self.rays = rays / np.linalg.norm(rays, axis=1, keepdims=True)

    def check(self, hits, tris):
        distance, ids = nearest(tris, self.origins, self.rays)
        self.assertGreater((ids > 0).sum(), 50)
        np.testing.assert_array_equal(hits[:, 4], ids)
        np.testing.assert_allclose(hits[:, 0], distance, rtol=1e-12)

    def test_rays_find_the_nearest_hit(self):
        for hits in (
            trace(self.origins, self.rays, tree=triangle_tree(self.tris)),
            trace(self.origins, self.rays, structure=triangle_tree(self.tris)),
        ):
            self.check(hits, self.tris)

    def test_refit_after_triangles_move(self):
        nodes, tris = triangle_tree(self.tris)
        tris[:, :3] += self.rng.normal(0, 0.2, (1, 3))
        refit(nodes, tris, tree_links(nodes), np.arange(len(tris)))
        self.check(trace(self.origins, self.rays, tree=(nodes, tris)), tris)


if __name__ == '__main__':
    unittest.main()
