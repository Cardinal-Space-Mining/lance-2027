"""How people place the reflective boards, and what perception's map gets from it."""

import json
import tempfile
import unittest
from pathlib import Path

import numpy as np

from lunasim.output.record import environment
from lunasim.sensors.scene import LIDAR, LR, Scene, scan
from lunasim.sim import arena_cad, boards
from lunasim.sim.arena import REFLECTOR_ID, Arena

VENUE = arena_cad.read_venue('ksc')
SIDE = VENUE['fiducial_side_m']
START = 1.0, 1.1, np.pi * 1.25  # facing the corner


def placed(seed, condition=boards.KSC):
    return boards.place(VENUE, np.random.default_rng([seed, boards.STREAM]), condition)


class PlacingTest(unittest.TestCase):
    def test_exact_boards_stand_on_the_axes(self):
        for board, thin in zip(placed(1, boards.EXACT), (0, 1), strict=True):
            size = np.full(3, SIDE)
            size[thin] = VENUE['fiducial_thickness_m']
            np.testing.assert_allclose(board.corners.min(0), 0, atol=1e-12)
            np.testing.assert_allclose(board.corners.max(0), size, atol=1e-12)
        tilt, heading, _ = boards.map_errors(*boards.seen_map(placed(1, boards.EXACT)))
        self.assertAlmostEqual(tilt, 0, 6)
        self.assertAlmostEqual(heading, 0, 6)

    def test_same_seed_same_boards_and_others_differ(self):
        one, again, other = (np.array([b.corners for b in placed(s)]) for s in (3, 3, 4))
        np.testing.assert_array_equal(one, again)
        self.assertGreater(abs(one - other).max(), 0.002)

    def test_spreads_are_those_of_ksc_and_twice_that(self):
        lean, heading, opening, off = VENUE['fiducial_placing']
        for condition, times in boards.TIMES.items():
            seams = [placed(seed, condition)[0].seam for seed in range(400)]
            found = np.degrees([(*s.lean, s.heading, s.opening) for s in seams]) - [0, 0, 0, 90]
            wanted = np.multiply([lean, lean, heading, opening], times)
            np.testing.assert_allclose(found.std(0), wanted, rtol=0.12)
            self.assertLess(abs(found.mean(0) / wanted).max(), 0.15)
            # Off the walls as far as people leave them, or farther if the boards need it.
            typical = np.sqrt(np.square([s.foot[:2] for s in seams]).mean(0))
            self.assertTrue((typical > off * times).all() and (typical < 2 * off * times).all())

    def test_share_the_seam_and_fold_about_it(self):
        for seed in range(100):
            west, south = pair = placed(seed, boards.CARELESS)
            self.assertIs(west.seam, south.seam)
            up = west.rotation[:, 2]
            np.testing.assert_allclose(up, south.rotation[:, 2], atol=1e-12)  # no twist
            x, y = np.tan(west.seam.lean)
            np.testing.assert_allclose(up / up[2], [x, y, 1], atol=1e-12)
            edge = west.seam.foot + np.outer([0, SIDE], up)
            for board in pair:
                away = np.linalg.norm(board.corners[:, None] - edge, axis=2)
                np.testing.assert_allclose(away.min(0), 0, atol=1e-12)
            between = np.arccos(west.rotation[:, 0] @ south.rotation[:, 0])
            self.assertAlmostEqual(between, west.seam.opening)

    def test_are_rigid_and_stand_on_the_floor_clear_of_the_walls(self):
        for seed in range(200):
            pair = placed(seed, boards.CARELESS)
            corners = np.concatenate([board.corners for board in pair])
            self.assertAlmostEqual(corners[:, 2].min(), 0)
            self.assertGreater(corners.min(), -1e-9)
            for board in pair:
                np.testing.assert_allclose(board.rotation.T @ board.rotation, np.eye(3), atol=1e-12)
                self.assertAlmostEqual(np.linalg.det(board.pose[:3, :3]), 1)
                np.testing.assert_allclose(board.pose[:3, 3], board.foot)
                edges = np.linalg.norm(board.corners[:, None] - board.corners[None], axis=2)
                self.assertAlmostEqual(edges.max(), np.linalg.norm(board.size))

    def test_the_measured_seams_give_the_measured_boards(self):
        """KSC 2026 (docs/calibration.md): lean, turn and roll of the west and the south board,
        each fitted on its own but for the roll."""
        size = np.array([SIDE, 0.004, SIDE])
        for seam, measured in (
            ((1.21, -2.82, 0.57, 92.5), ((-1.1, -1.8, 3.4), (2.8, -0.7, -2.0))),
            ((0.72, -2.75, 0.99, 89.6), ((-0.7, -0.8, 3.1), (2.8, 1.2, -2.1))),
        ):
            x, y, heading, opening = np.radians(seam)
            pair = boards.hang(size, boards.Seam((0, 0, 0), (x, y), heading, opening))
            for board, values in zip(pair, measured, strict=True):
                told = board.record()
                found = [told[name] for name in ('lean_deg', 'turn_deg', 'roll_deg')]
                np.testing.assert_allclose(found[:2], values[:2], atol=0.1)
                np.testing.assert_allclose(found[2], values[2], atol=1.5)

    def test_an_unknown_condition_is_refused(self):
        with self.assertRaisesRegex(ValueError, 'boards'):
            placed(1, 'glued')


def fitted_map(sweep, a):
    """The arena as perception finds it: planes through the returns of both boards."""
    points = (sweep['pts_mm'][sweep['reflective']] / 1000) @ LR.T + LIDAR
    points = points @ a.R.T + a.base
    west = points[:, 0] < points[:, 1]
    planes = []
    for side in (points[west], points[~west]):
        middle = side.mean(0)
        normal = np.linalg.svd(side - middle)[2][2]
        normal *= np.sign(normal @ (a.base - middle))
        planes.append((normal, normal @ middle))
    return boards.frame_of(*planes)


class SeenTest(unittest.TestCase):
    """A detector over several seeds: how far its map is off, against the boards' record."""

    def errors(self, condition, seeds=6):
        """Tilt, heading (degrees) and corner (m) of its map, and of the recorded one."""
        found, told = [], []
        for seed in range(seeds):
            a = Arena.from_plan(
                seed, dict(start=START, features=[]), boards_placed=condition, camera_marks=False
            )
            a.add_fiducial_boards()
            a.attitude()
            sweep = scan(Scene(a), (a.R, a.base), np.random.default_rng(seed))
            self.assertGreater(sweep['reflective'].sum(), 300)  # that lance's detector asks for
            found.append(boards.map_errors(*fitted_map(sweep, a)))
            told.append(boards.map_errors(*boards.seen_map(a.boards)))
        return np.array(found), np.array(told)

    def test_the_map_is_as_far_off_as_the_boards_say(self):
        typical = {}
        for condition in boards.CONDITIONS:
            found, told = self.errors(condition)
            np.testing.assert_allclose(found[:, :2], told[:, :2], atol=0.8)
            np.testing.assert_allclose(found[:, 2], told[:, 2], atol=0.015)
            typical[condition] = np.sqrt((told**2).mean(0))
        self.assertLess(typical[boards.EXACT][:2].max(), 1e-3)
        # KSC's maps leaned by 2.0 and 4.3 degrees; the boards explain part of that.
        self.assertTrue(1 < typical[boards.KSC][0] < 4, typical)
        self.assertGreater(typical[boards.CARELESS][0], 1.5 * typical[boards.KSC][0])


class ArenaTest(unittest.TestCase):
    def arena(self, **options):
        a = Arena.from_plan(5, dict(start=START, features=[]), camera_marks=False, **options)
        a.add_fiducial_boards()
        return a

    def test_exact_is_what_it_was(self):
        """The boxes that stood there before boards could be crooked."""
        from lunasim.sim.arena import Geometry
        from lunasim.sim.ground import box

        before = Geometry()
        for size in ((0.004, SIDE, SIDE), (SIDE, 0.004, SIDE)):
            before.add(box(np.array(size) / 2, size), REFLECTOR_ID)
        for options in ({}, dict(boards_placed='exact')):
            a = self.arena(**options)
            solids = np.array([s for s in a.geom.solids if s[-1] == REFLECTOR_ID])
            np.testing.assert_array_equal(solids[:, :6], np.array(before.solids)[:, :6])
            planes = np.vstack([a.geom.planes[int(s[6]) : int(s[7])] for s in solids])
            np.testing.assert_array_equal(planes, before.planes)

    def test_nothing_but_the_boards_changes(self):
        plain, crooked = self.arena(), self.arena(boards_placed='careless')
        np.testing.assert_array_equal(plain.z, crooked.z)
        np.testing.assert_array_equal(plain.structure, crooked.structure)
        self.assertEqual(plain.zones, crooked.zones)
        for a in (plain, crooked):
            a.attitude()
        first, second = (
            scan(Scene(a), (a.R, a.base), np.random.default_rng(1), clean=True)
            for a in (plain, crooked)
        )
        _, i, j = np.intersect1d(first['beam'], second['beam'], return_indices=True)
        elsewhere = ~(first['reflective'][i] | second['reflective'][j])
        behind = np.hypot(*first['truth_xyz'][i][:, :2].T) < 1.2  # beams that pass a board's edge
        still = elsewhere & ~behind
        self.assertGreater(still.sum(), 1500)
        np.testing.assert_array_equal(first['truth_xyz'][i][still], second['truth_xyz'][j][still])

    def test_terrain_json_tells_how_they_stand(self):
        with tempfile.TemporaryDirectory() as folder:
            a = self.arena(boards_placed='ksc')
            environment(a, Path(folder))
            told = json.loads((Path(folder) / 'env/terrain.json').read_text())['reflectors']
        self.assertEqual(told['placed'], 'ksc')
        np.testing.assert_allclose(told['seam']['foot_m'], a.boards[0].seam.foot)
        for board, record in zip(a.boards, told['boards'], strict=True):
            self.assertEqual(record['name'], board.name)
            np.testing.assert_allclose(record['T_world_board'], board.pose)
        rotation, origin = boards.seen_map(a.boards)
        np.testing.assert_allclose(told['seen_map']['T_world_map'][0], [*rotation[0], origin[0]])


if __name__ == '__main__':
    unittest.main()
