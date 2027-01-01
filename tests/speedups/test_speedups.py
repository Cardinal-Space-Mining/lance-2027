"""What makes the simulator fast must not change what it simulates: each short cut
against the plain way of working it out."""

import itertools
import subprocess
import sys
import unittest
from unittest import mock

import numpy as np
from scipy.ndimage import gaussian_filter, maximum_filter, minimum_filter

from lunasim.robot import drawing, envelope
from lunasim.sensors.scene import SELF_OCCLUSION_BOXES, robot_boxes
from lunasim.sim import fields, geology
from lunasim.sim.arena import Arena
from lunasim.sim.chassis import underside
from lunasim.sim.ground import local
from lunasim.sim.nearby import window


def boxes_by_hand(nodes, tris, i=0):
    """The least box around the triangles below each node, for all nodes from i."""
    first, count = nodes[i, 6:].astype(int)
    if count:
        a, u, v = tris[first : first + count, :9].reshape(-1, 3, 3).transpose(1, 0, 2)
        corners = np.vstack([a, a + u, a + v])
        return {i: np.r_[corners.min(0), corners.max(0)]}
    found = boxes_by_hand(nodes, tris, first) | boxes_by_hand(nodes, tris, first + 1)
    a, b = found[first], found[first + 1]
    return found | {i: np.r_[np.minimum(a[:3], b[:3]), np.maximum(a[3:], b[3:])]}


class FieldsTest(unittest.TestCase):
    def setUp(self):
        self.rng = np.random.default_rng(3)

    def test_blur_is_scipys(self):
        for shape in ((60, 90), (90, 31), (5, 7)):
            field = self.rng.random(shape) * (self.rng.random(shape) < 0.1)
            field[: shape[0] // 3] = 0  # it works only around what isn't zero
            for sigma, radius in ((6, None), (2.5, 4)):
                size = {} if radius is None else dict(radius=radius)
                expected = gaussian_filter(field, sigma, mode='constant', **size)
                np.testing.assert_allclose(
                    fields.blur(field, sigma, radius), expected, rtol=1e-12, atol=1e-300
                )

    def test_open_squares_are_free_throughout(self):
        for shape in ((60, 90), (8, 40)):
            free = self.rng.random(shape) < 0.985
            centers = minimum_filter(free.view(np.uint8), 11, mode='constant', cval=1)
            expected = maximum_filter(centers, 11, mode='constant').astype(bool) & free
            np.testing.assert_array_equal(fields.in_open_squares(free, 11), expected)

    def test_add_at_adds_every_value(self):
        beds = self.rng.random((2, 50, 70))
        expected = beds.copy()
        rows, cols = self.rng.integers(0, 20, (2, 40, 3))
        amounts = self.rng.random((2, 40, 1)), self.rng.random((40, 3))
        amounts = [np.broadcast_to(amounts[0][0], (40, 3)), amounts[1]]
        for bed, amount in zip(expected, amounts, strict=True):
            np.add.at(bed[5:30, 9:40], (rows, cols), amount)
        fields.add_at([bed[5:30, 9:40] for bed in beds], rows, cols, amounts)
        np.testing.assert_array_equal(beds, expected)
        with self.assertRaises(IndexError):
            fields.add_at([beds[0]], np.array([50]), np.array([0]), [np.ones(1)])


class TreeTest(unittest.TestCase):
    def setUp(self):
        rng = np.random.default_rng(5)
        count = 3000
        tris = np.c_[rng.random((count, 3)) * 3, rng.normal(0, 0.05, (count, 6)), np.arange(count)]
        self.tris = np.c_[tris, np.tile([0.0, 0.0, 1.0], (count, 3))]

    def test_every_triangle_is_in_one_leaf_and_every_box_fits(self):
        nodes, tris = geology.triangle_tree(self.tris)
        self.assertEqual(sorted(tris[:, 9]), list(range(len(tris))))
        self.assertEqual(nodes[:, 7].sum(), len(tris))
        for i, box in boxes_by_hand(nodes, tris).items():
            np.testing.assert_array_equal(nodes[i, :6], box)

    def test_threads_grow_the_same_tree(self):
        many = np.vstack([self.tris + [0.1 * i, *[0] * 18] for i in range(6)])
        trees = []
        for threads in (1, 2, 5):
            with mock.patch('lunasim.native.THREADS', threads):
                trees.append(geology.triangle_tree(many))
        for nodes, tris in trees[1:]:
            np.testing.assert_array_equal(nodes, trees[0][0])
            np.testing.assert_array_equal(tris, trees[0][1])

    def test_refit_follows_moved_triangles(self):
        nodes, tris = geology.triangle_tree(self.tris)
        links = geology.tree_links(nodes)
        rows = np.arange(40, 900, 7)
        tris[rows, :3] += [0.3, -0.2, 0.1]
        geology.refit(nodes, tris, links, rows)
        for i, box in boxes_by_hand(nodes, tris).items():
            np.testing.assert_array_equal(nodes[i, :6], box)


class DrawingTest(unittest.TestCase):
    def setUp(self):
        self.rng = np.random.default_rng(8)

    def test_triangles_are_packed_with_their_normals(self):
        flat, hazy, smooth = self.rng.random((3, 20, 3, 3))
        normals = self.rng.random((20, 3, 3))
        drawn = drawing.TriangleList()
        drawn.append(flat, np.arange(20))
        drawn.append(hazy, 14, hazy=True)
        drawn.append(smooth, 14, normals=normals)
        rows = drawn.packed()
        faces = np.concatenate([flat, hazy, smooth])
        sides = faces[:, 1] - faces[:, 0], faces[:, 2] - faces[:, 0]
        np.testing.assert_array_equal(rows[:, :9], np.c_[faces[:, 0], sides[0], sides[1]])
        np.testing.assert_array_equal(rows[:, 9], np.r_[np.arange(20), np.full(40, 14)])
        level = np.cross(*sides)
        level /= np.linalg.norm(level, axis=1, keepdims=True)
        level[20:40] = 0.35 * level[20:40] + [0, 0, 1]
        level /= np.linalg.norm(level, axis=1, keepdims=True)
        np.testing.assert_allclose(rows[:40, 10:], np.tile(level[:40], 3), atol=1e-12)
        np.testing.assert_array_equal(rows[40:, 10:], normals.reshape(20, 9))

    def test_soil_is_shared_between_the_cells_around_it(self):
        points, volumes = self.rng.uniform(1, 6, (200, 3)), self.rng.random(200)
        corners = np.array(list(itertools.product([0, 1], repeat=3)))
        cells = np.floor(points).astype(int)[:, None] + corners
        shares = (1 - abs(points[:, None] - cells)).prod(axis=2)
        expected = np.zeros((9, 8, 10))
        np.add.at(expected, tuple(cells.transpose(2, 0, 1)), shares * volumes[:, None])
        filled, around = drawing.fill_cells(points, volumes, expected.shape)
        np.testing.assert_allclose(filled, expected, atol=1e-13)
        there = expected[tuple(cells.transpose(2, 0, 1))]
        np.testing.assert_allclose(around, (there * shares).sum(axis=1), atol=1e-13)

    def test_a_surface_is_closed_around_what_is_above_the_level(self):
        field = np.pad(gaussian_filter(self.rng.random((14, 9, 11)), 1), 2)
        faces = drawing.surface_nets(field, 0.5)
        x, y, z = np.meshgrid(*(np.arange(n) for n in field.shape), indexing='ij')
        # A sphere's corners lie on it, and its normals point out.
        ball = 3.2 - np.sqrt((x - 8) ** 2 + (y - 6) ** 2 + (z - 7) ** 2)
        sphere = drawing.surface_nets(ball, 0.0)
        out = sphere - [8, 6, 7]
        self.assertLess(abs(np.linalg.norm(out, axis=2) - 3.2).max(), 0.35)
        normals = np.cross(out[:, 1] - out[:, 0], out[:, 2] - out[:, 0])
        self.assertGreater((normals * out.mean(axis=1)).sum(axis=1).min(), 0)
        for surface in (faces, sphere):
            # Every side of a triangle is one of another's, the other way round.
            sides = np.stack([surface, np.roll(surface, -1, axis=1)], axis=2).reshape(-1, 6)
            back = np.roll(sides, 3, axis=1)
            self.assertEqual(sorted(map(tuple, sides.tolist())), sorted(map(tuple, back.tolist())))

    def test_a_picture_is_enlarged_smoothly(self):
        across, down = np.meshgrid(np.arange(40), np.arange(30))
        picture = np.stack([5 * across, 7 * down, 100 + 0 * down], axis=2).astype(np.uint8)
        large = drawing.enlarge(picture, 160, 90).astype(float)
        x = np.clip((np.arange(160) + 0.5) / 4 - 0.5, 0, 39)
        y = np.clip((np.arange(90) + 0.5) / 3 - 0.5, 0, 29)
        self.assertLess(np.abs(large[..., 0] - 5 * x).max(), 0.6)
        self.assertLess(np.abs(large[..., 1] - 7 * y[:, None]).max(), 0.6)
        self.assertTrue((large[..., 2] == 100).all())


class SamplesTest(unittest.TestCase):
    def setUp(self):
        rng = np.random.default_rng(9)
        corners = rng.uniform(-0.2, 0.5, (300, 1, 3)) + rng.normal(0, 0.03, (300, 3, 3))
        self.faces = corners.reshape(-1, 9)
        self.points = envelope.sample_points(self.faces)

    def test_first_point_in_each_voxel(self):
        np.testing.assert_array_equal(
            envelope.thinned_samples(self.faces), envelope.thinned(self.points)
        )

    def test_slabs_above_each_cell(self):
        slabs, expected = np.zeros((2, 40, 50), np.int64)
        envelope.mark_slabs(self.faces, slabs, 0.1, 0.01, -0.1, 0.4, 0.05, 8)
        x, y, z = self.points[(self.points[:, 2] > -0.1) & (self.points[:, 2] < 0.4)].T
        cols, rows = (np.floor((at + 0.1) / 0.01 + 0.5).astype(int) for at in (x, y))
        inside = (rows >= 0) & (rows < 40) & (cols >= 0) & (cols < 50)
        slab = np.clip(np.floor((z + 0.1) / 0.05), 0, 7).astype(int)
        np.bitwise_or.at(expected, (rows[inside], cols[inside]), 1 << slab[inside])
        np.testing.assert_array_equal(slabs, expected)

    def test_unique_rows_are_numpys(self):
        rows = np.random.default_rng(2).integers(0, 4, (200, 3)).astype(float)
        unique, went = geology.unique_rows(rows)
        np.testing.assert_array_equal(unique, np.unique(rows, axis=0))
        np.testing.assert_array_equal(unique[went], rows)


class NearbyTest(unittest.TestCase):
    def test_it_follows_the_robot(self):
        a = Arena(seed=3)
        for _ in range(3):
            a.step(0.4, 0.2)
        for patch in (window(a.pose), window(a.pose, 40), np.s_[10:90, 20:300]):
            x, y, yaw = a.pose
            u, v = local(a.X[patch] - x, a.Y[patch] - y, yaw)
            np.testing.assert_array_equal(a.nearby.coordinates(a, patch), (u, v))
            np.testing.assert_array_equal(
                a.nearby.underside(a, patch), underside(u, v, a.active_cut, a.rig.angle)
            )
            np.testing.assert_array_equal(a.nearby.belts(a, patch), a.belts(u, v))
            rows, cols, along, across = a.nearby.around_belts(a, patch)
            np.testing.assert_array_equal((along, across), (u[rows, cols], v[rows, cols]))
            self.assertLessEqual(np.count_nonzero(a.belts(u, v)), len(rows))

    def test_what_it_shares_cannot_be_changed(self):
        a = Arena(seed=3)
        a.pose[0] += 0.1  # so that it computes them anew
        with self.assertRaises(ValueError):
            a.nearby.coordinates(a, window(a.pose))[0][0, 0] = 1


class RobotShapeTest(unittest.TestCase):
    def test_boxes_hold_the_points_within_them(self):
        a = Arena(seed=3)
        a.pose[2] = 0.7
        a.attitude()
        objects, planes = robot_boxes(a, 10)
        rng = np.random.default_rng(2)
        for shape, row in zip(SELF_OCCLUSION_BOXES, objects, strict=True):
            place = rng.uniform(-0.8, 0.8, (500, 3))  # in box widths from the middle
            inside = (abs(place) < 0.5).all(1)
            points = (shape[:3] + place * shape[3:]) @ a.R.T + a.base
            faces = planes[int(row[6]) - 10 : int(row[7]) - 10]
            within = (points @ faces[:, :3].T + faces[:, 3] < 0).all(1)
            np.testing.assert_array_equal(within, inside)
            self.assertTrue((points[inside] > row[:3]).all() and (points[inside] < row[3:6]).all())

    @unittest.skipUnless(envelope.available(), 'needs the robot CAD')
    def test_nothing_that_could_touch_is_passed_over(self):
        rng = np.random.default_rng(1)
        u, v = rng.uniform(-1.5, 1.7, 5000), rng.uniform(-0.8, 0.8, 5000)
        height = rng.uniform(-0.3, 0.8, 5000)
        for angle in (-0.2, 0.0, 0.4):
            touching = height > envelope.envelope(u, v, angle)
            self.assertTrue(envelope.may_reach(u, v, height, angle)[touching].all())


class BenchTest(unittest.TestCase):
    def test_the_same_run_gives_the_same_digest(self):
        command = [sys.executable, '-m', 'lunasim', 'bench', '--cpu', '--digest', '--seconds', '1']
        runs = [
            subprocess.run(command, capture_output=True, text=True, check=True).stdout
            for _ in range(2)
        ]
        digests = [run.split('digest ')[1].strip() for run in runs]
        self.assertEqual(*digests)
        self.assertIn('real-time factor', runs[0])


if __name__ == '__main__':
    unittest.main()
