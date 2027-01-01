"""Soil in flight from an offload: sim/stream.py and its drawing."""

import unittest
from unittest import mock

import numpy as np

from lunasim.robot import falling_soil
from lunasim.sim import stream
from lunasim.sim.arena import Arena
from lunasim.sim.hopper import AREA, CEILING, SETTLED


def loaded_arena(kg=20.0):
    a = Arena(11, 0, [])
    a.pose[:] = [1.9, 3.55, 0]
    a.z.fill(0)
    a.loose.fill(0)
    a.attitude()
    weights = CEILING * AREA
    a.rig.bin.kg[:] = kg * weights / weights.sum()
    a.rig.bin.volume[:] = a.rig.bin.kg / SETTLED
    return a


def dump_until(a, condition, ticks=60):
    for _ in range(ticks):
        a.step(0, 0, 0, True)
        if condition(a.rig.stream):
            return
    raise AssertionError('the dump never got there')


class StreamTests(unittest.TestCase):
    def test_load_hangs_from_the_lip_in_one_piece(self):
        a = loaded_arena()

        def hangs(falling):
            if not len(falling):
                return False
            return falling.lip.to_local(falling.positions)[:, 0].min() < -0.08

        dump_until(a, hangs)
        falling = a.rig.stream
        self.assertTrue(falling.held.any())
        self.assertGreater(falling.grains['bond'].mean(), 0.5)
        self.assertEqual(a.rig.delivered, 0)

    def test_soil_above_the_usual_ceiling_falls_back(self):
        a = loaded_arena()
        falling = a.rig.stream
        dump_until(a, lambda soil: (~soil.held).sum() > 200)
        mass = a.mass()
        # As it did at KSC's start wall, where a dump had nowhere else to go.
        free = np.flatnonzero(~falling.held)[:20]
        falling.grains['position'][free, 2] += 1.8
        top = falling.positions[free, 2].copy()
        self.assertGreater(top.max(), a.z.min() + stream.CEILING_CELLS * stream.CELL_M)
        a.step(0, 0, 0, True)
        self.assertLess(np.abs(falling.positions[free, 2] - top).max(), 0.3)
        for _ in range(60):
            a.step(0, 0, 0, True)
        self.assertFalse(len(falling))
        self.assertAlmostEqual(a.mass(), mass, places=8)

    def test_the_native_code_keeps_stray_grains_in_its_grid(self):
        a = loaded_arena()
        falling = a.rig.stream
        dump_until(a, lambda soil: len(soil) > 200)
        shape = falling.place_grid(a, 0.05)
        step = falling.step_values(shape, 1e-4, False)
        size = (shape * stream.CELL_M).astype('f4')
        strays = ([-1, 0.2, 0.2], [0.2, 0.2, 5], size + 1, [np.nan] * 3)
        for i, at in enumerate(strays):
            falling.grains['position'][i] = at
        stream.move_grains(falling.grains, step, falling.ground_columns(a, shape), 1)
        at = falling.grains['position'][: len(strays)]
        self.assertTrue(((at >= 0) & (at <= size)).all(), at)

    def test_a_dump_pours_loose_and_firms_up_a_little_on_the_ground(self):
        a = loaded_arena(35.0)
        falling = a.rig.stream
        rested = []
        sliding_kg = 0.0
        deposit = falling.deposit

        def record(arena, world, resting):
            rested.append((falling.kg[resting], falling.grains['bond'][resting].copy()))
            deposit(arena, world, resting)

        with mock.patch.object(falling, 'deposit', record):
            for _ in range(130):
                a.step(0, 0, 0, True)
                if not len(falling):
                    continue
                height = falling.positions[:, 2]
                bond = falling.grains['bond']
                speed = np.linalg.norm(falling.grains['velocity'], axis=1)
                low = (height < 0.1) & ~falling.held
                sliding_kg = max(sliding_kg, falling.kg[low & (speed > 0.2) & (bond > 0.5)].sum())
        kg, bond = (np.concatenate(values) for values in zip(*rested, strict=True))
        self.assertAlmostEqual(kg.sum(), 35.0)
        # No block of the load slides over the ground in one piece.
        self.assertLess(sliding_kg, 3.0)
        self.assertGreater(kg @ bond / kg.sum(), 0.03)
        self.assertLess(kg @ bond / kg.sum(), 0.3)

    def test_soil_sticks_again_under_its_own_weight(self):
        a = loaded_arena()
        falling = a.rig.stream
        dump_until(a, lambda falling: (~falling.held).sum() > 2000)
        grains = falling.grains
        grains['bond'] = 0
        grains['velocity'] = 0
        grains['affine'] = 0
        # A layer 20 cm deep in a box, and nothing on the belt.
        rng = np.random.default_rng(1)
        n = len(grains)
        side = np.sqrt(falling.volume.sum() / 0.2)
        place = rng.uniform(0, 1, (n, 3)) * [side, side, 0.2] + [3.0, 3.0, 0.0]
        grains['position'] = place - falling.corner * stream.CELL_M
        falling.held[:] = False
        end = 300 + round(side / stream.CELL) + 1
        a.fixed[:] = True
        a.fixed[299:end, 299:end] = False
        with mock.patch.object(falling, 'settle', lambda arena: (0.0, 0.0)):
            for _ in range(10):
                falling.move(a, 0.05)
        deep = falling.positions[:, 2] < 0.05
        self.assertGreater(falling.grains['bond'][deep].mean(), 0.2)
        self.assertLess(falling.grains['bond'][deep].mean(), 0.8)

    def test_driving_off_mid_dump_leaves_no_soil_behind_in_the_air(self):
        a = loaded_arena()
        before = a.mass()
        dump_until(a, lambda falling: (~falling.held).sum() > 2000)
        for _ in range(100):
            a.step(0.3, 0.3)
            self.assertAlmostEqual(a.mass(), before, places=7)
        self.assertEqual(len(a.rig.stream), 0)
        # The ride shakes a little more off the open end.
        self.assertLess(a.rig.rear_spill_kg, 2.0)
        self.assertAlmostEqual(a.hopper + a.rig.delivered + a.rig.rear_spill_kg, 20.0)

    def test_soil_stops_at_a_wall(self):
        a = loaded_arena()
        a.fixed[:, 60:62] = True
        a.z[:, 60:62] = 0.5
        before = a.z[:, :60].copy()
        for _ in range(130):
            a.step(0, 0, 0, True)
        self.assertAlmostEqual(np.abs(a.z[:, :58] - before[:, :58]).max(), 0, places=6)

    def test_a_grain_settles_without_a_spike(self):
        a = loaded_arena()
        row, col, share = stream.nearest_cells(a, np.array([[2.0, 3.0, 0], [0.0, 0.0, 0]]))
        np.testing.assert_allclose(share.sum(axis=1), 1)
        self.assertLess(share[0].max(), 0.3)
        self.assertFalse(a.fixed[row[share > 0], col[share > 0]].any())

    def test_drawn_surface_encloses_the_soil(self):
        rng = np.random.default_rng(0)
        block = stream.SoilStream()
        block.grains = np.zeros(8000, stream.GRAIN)
        block.grains['position'] = rng.uniform(-0.1, 0.1, (8000, 3))
        block.volume = np.full(8000, 1.0e-6)
        block.lump = np.ones(8000)  # none of them stands out
        p, q, r = falling_soil.triangles(block)[0].transpose(1, 0, 2)
        enclosed = np.einsum('ij,ij->i', p, np.cross(q, r)).sum() / 6
        # It lies up to half a cell outside the soil. Positive: normals out.
        self.assertGreater(enclosed, 0.008)
        self.assertLess(enclosed, 0.22**3 * 1.05)

    def test_crumbs_in_flight_are_drawn_out_along_their_way(self):
        rng = np.random.default_rng(1)
        points, volumes = rng.uniform(-1, 1, (40, 3)), rng.uniform(1e-6, 4e-6, 40)
        velocities = np.tile([0.0, 0.0, -2.0], (40, 1))
        crumbs = falling_soil.crumble(points, volumes, velocities)
        self.assertAlmostEqual(crumbs[1].sum(), volumes.sum())
        faces = falling_soil.streaks(*crumbs)
        p, q, r = faces.transpose(1, 0, 2)
        drawn = np.einsum('ij,ij->i', p, np.cross(q, r)).sum() / 6
        self.assertAlmostEqual(drawn, volumes.sum(), delta=1e-3 * volumes.sum())
        size = np.ptp(faces.reshape(len(crumbs[1]), -1, 3), axis=1)
        still = np.ptp(falling_soil.clods(*crumbs[:2]).reshape(len(size), -1, 3), axis=1)
        self.assertGreater((size - still)[:, 2].min(), 0.5 * 2.0 * falling_soil.EXPOSURE_S)
        self.assertLess(size[:, 0].mean(), 0.8 * still[:, 0].mean())


if __name__ == '__main__':
    unittest.main()
