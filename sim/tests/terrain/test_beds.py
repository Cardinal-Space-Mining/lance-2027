"""The beds measured at KSC 2026 and the looseness drawn for generated ones."""

import json
import tempfile
import unittest
from pathlib import Path

import numpy as np

from lunasim import SCENARIO_DIR
from lunasim.output import record
from lunasim.sim.arena import Arena
from lunasim.sim.competition import KSC_ZONES
from lunasim.sim.relief import field
from lunasim.terrain import bed as beds
from lunasim.terrain import looseness

PLAN = json.loads((SCENARIO_DIR / 'ksc27.json').read_text())


class MeasuredBed(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.name = 'ksc26_run1'
        cls.arena = Arena.from_plan(7, PLAN, layout=cls.name)

    def test_robot_starts_where_it_did(self):
        np.testing.assert_allclose(self.arena.pose, beds.read(self.name)['start'])

    def test_stones_are_those_scanned(self):
        bed = beds.read(self.name)
        placed = bed['boulders'] + bed['divider']
        self.assertEqual(len(self.arena.rocks), len(placed))
        self.assertEqual(self.arena.num_barrier_rocks, len(bed['divider']))
        for stone in placed:
            column, row = round(100 * stone['x']), round(100 * stone['y'])
            self.assertGreaterEqual(self.arena.rock_id[row, column], 0, stone)

    def test_surface_is_the_scans(self):
        a = self.arena
        height = beds.surface(self.name, a.X, a.Y)
        clear = a.rock_id < 0
        self.assertLess(np.abs(a.initial - height)[clear].mean(), 0.006)

    def test_looseness_is_the_run_s_own(self):
        a, rated = self.arena, beds.read(self.name)['looseness']['ratings']
        hard, soft = a.loose[50:100, 50:150].mean(), a.loose[325:375, 50:100].mean()
        self.assertEqual(rated[1][1], 1.0)
        self.assertGreater(rated[6][1], 4.0)
        self.assertGreater(soft, 4 * hard)

    def test_recording_names_it(self):
        with tempfile.TemporaryDirectory() as folder:
            record.environment(self.arena, Path(folder))
            terrain = json.loads((Path(folder) / 'env' / 'terrain.json').read_text())
        self.assertEqual(terrain['bed'], self.name)

    def test_seed_changes_only_the_detail(self):
        other = Arena.from_plan(8, PLAN, layout=self.name)
        self.assertEqual(len(other.rocks), len(self.arena.rocks))
        np.testing.assert_allclose(other.pose, self.arena.pose)
        self.assertGreater(np.abs(other.initial - self.arena.initial).max(), 0.002)

    def test_has_no_settings_to_change(self):
        with self.assertRaises(ValueError):
            Arena.from_plan(7, PLAN, layout=self.name, overrides={'rocks': {'height': [0.1, 0.1]}})


class EveryBed(unittest.TestCase):
    def test_files_are_complete(self):
        self.assertEqual(beds.names(), ['ksc26_run1', 'ksc26_run2'])
        venue = dict(cell_m=0.5, ratings=[[3.0] * 14] * 10)
        for name in beds.names():
            bed = beds.read(name)
            self.assertEqual(bed['name'], name)
            ratings = np.array(beds.looseness(name, venue)['ratings'])
            self.assertTrue(((ratings >= 1) & (ratings <= 5)).all())
            heights = beds.surface(name, *np.meshgrid([0.0, 3.4, 6.88], [0.0, 2.5, 5.0]))
            self.assertLess(np.abs(heights).max(), 0.25)


class DrawnLooseness(unittest.TestCase):
    def draw(self, seed):
        y, x = np.mgrid[:101, :138] * 0.05
        noise = field(np.random.default_rng(seed), looseness.PATCH_M, shape=x.shape)
        return x, y, looseness.drawn(KSC_ZONES, x, y, noise, 0.05)

    def test_like_the_rated_beds(self):
        mine, start = [], []
        for seed in range(40):
            x, y, rating = self.draw(seed)
            self.assertGreaterEqual(rating.min(), 1.0)
            self.assertLessEqual(rating.max(), 5.0)
            mine.append(rating[(x < 2.5) & (y > 2.25)].mean())
            start.append(rating[(x < 1.5) & (y < 1.5)].mean())
        self.assertAlmostEqual(np.mean(mine), 2.3, delta=0.3)
        self.assertLess(np.max(start), 1.2)
        self.assertGreater(np.std(mine), 0.1)

    def test_cover_grows_with_the_rating(self):
        self.assertTrue((np.diff(looseness.cover(np.linspace(1, 5, 9))) > 0).all())

    def test_generated_beds_use_it(self):
        a, b = (Arena.from_plan(seed, PLAN, layout='ksc') for seed in (3, 4))
        self.assertGreater(np.abs(a.loose - b.loose).max(), 0.03)
        self.assertLess(a.loose[50:120, 50:120].mean(), 0.03)


if __name__ == '__main__':
    unittest.main()
