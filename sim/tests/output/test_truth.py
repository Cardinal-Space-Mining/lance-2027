"""output/truth.py and output/run_folder.py: what a run scored, hit and dug."""

import json
import shutil
import tempfile
import unittest
from pathlib import Path

import numpy as np

from lunasim.output.run_folder import RunFolder
from lunasim.output.truth import TICK_S, Scorecard
from lunasim.parameters import value
from lunasim.sim.arena import Arena
from lunasim.sim.competition import CLEAR_S, TARGET

ROCK = 3  # any index
# Backed up to the middle of the berm's box, to unload into it.
AT_BERM = (TARGET[0] + TARGET[2]) / 2, (TARGET[1] + TARGET[3]) / 2 + 0.85, np.pi / 2


def place(arena, x, y, yaw=0.0):
    arena.pose[:] = [x, y, yaw]


def put_rock(arena, x, y, index=ROCK, height_m=0.2):
    """A 10 cm square rock, in the grids that hold every rock."""
    patch = np.s_[round(100 * y) - 5 : round(100 * y) + 5, round(100 * x) - 5 : round(100 * x) + 5]
    arena.rock_id[patch] = index
    arena.rock_top[patch] = arena.z[patch] + height_m


class ObstacleTests(unittest.TestCase):
    """Hand-placed poses."""

    def setUp(self):
        self.arena = Arena(7, 0, [])
        self.arena.pits = []
        self.truth = Scorecard(self.arena)

    def stay(self, seconds):
        for _ in range(round(seconds / TICK_S)):
            self.truth.update()

    def counts(self):
        counts = self.truth.counts()
        return counts['rock_contacts'], counts['crater_crossings']

    def test_a_rock_under_the_outline_is_one_contact(self):
        put_rock(self.arena, 4.4, 3.5)
        place(self.arena, 3.5, 3.5)
        self.stay(0.5)
        self.assertEqual(self.counts(), (0, 0))
        place(self.arena, 4.0, 3.5)
        self.stay(3)
        self.assertEqual(self.counts(), (1, 0))
        self.assertEqual(self.truth.report()['obstacle_penalty'], 50)

    def test_turning_brings_a_rock_beside_the_robot_into_the_outline(self):
        put_rock(self.arena, 4.0, 3.95)
        place(self.arena, 4.0, 3.5)
        self.stay(0.5)
        self.assertEqual(self.counts(), (0, 0))
        place(self.arena, 4.0, 3.5, np.pi / 2)
        self.stay(0.5)
        self.assertEqual(self.counts(), (1, 0))

    def test_it_counts_again_only_once_the_robot_was_clear_of_it(self):
        put_rock(self.arena, 4.4, 3.5)
        for clear_s, contacts in ((CLEAR_S / 2, 1), (CLEAR_S + 0.2, 2)):
            place(self.arena, 4.0, 3.5)
            self.stay(0.5)
            place(self.arena, 3.5, 3.5)
            self.stay(clear_s)
            place(self.arena, 4.0, 3.5)
            self.stay(0.5)
            self.assertEqual(self.counts()[0], contacts)

    def test_only_the_obstacle_zone_counts(self):
        put_rock(self.arena, 1.4, 3.5)
        put_rock(self.arena, 5.4, 0.8, index=5)
        for x, y in ((1.0, 3.5), (5.0, 0.8)):
            place(self.arena, x, y)
            self.stay(0.5)
        self.assertEqual(self.counts(), (0, 0))

    def test_a_buried_rock_is_not_touched(self):
        put_rock(self.arena, 4.4, 3.5, height_m=-0.05)
        place(self.arena, 4.0, 3.5)
        self.stay(0.5)
        self.assertEqual(self.counts(), (0, 0))

    def test_a_belt_on_a_crater_crosses_it_and_straddling_does_not(self):
        self.arena.pits = [dict(x=4.0, y=3.5, diameter=0.4)]
        place(self.arena, 4.0, 3.5)  # between the belts
        self.stay(0.5)
        self.assertEqual(self.counts(), (0, 0))
        place(self.arena, 4.0, 3.5 - 0.316)
        self.stay(0.5)
        self.assertEqual(self.counts(), (0, 1))

    def test_standing_still(self):
        place(self.arena, 4.0, 3.5)
        self.stay(1)
        for x in (4.1, 4.2):
            place(self.arena, x, 3.5)
            self.truth.update()
        self.stay(6)
        report = self.truth.report()
        self.assertAlmostEqual(report['longest_standstill_s'], 6, delta=0.11)


class DumpTests(unittest.TestCase):
    def setUp(self):
        self.arena = Arena(7, 0, [])
        self.truth = Scorecard(self.arena)

    def step(self, seconds, *command):
        for _ in range(round(seconds / TICK_S)):
            self.truth.update(self.arena.step(*command))

    def dump(self, kg):
        self.arena.hopper = kg
        self.step(6, 0, 0, 0, True)

    def test_volume_matches_the_mass_unloaded(self):
        place(self.arena, *AT_BERM)
        self.arena.attitude()
        self.dump(37.7)
        report = self.truth.report()
        self.assertAlmostEqual(report['dumped_kg'], 37.7, places=6)
        litres = report['dumped_kg'] / value('soil', 'loose_density_kg_per_m3') * 1000
        # Some of it stays denser than loose soil.
        self.assertAlmostEqual(report['berm_volume_l'] / litres, 0.95, delta=0.06)

    def test_cycles(self):
        # Dig, unload in the zone, dig again, unload outside it.
        for x, y, yaw, completed in ((*AT_BERM, 1), (3.6, 3.6, 0.0, 1)):
            place(self.arena, 1.6, 3.0 if completed else 4.0, 0.0)
            self.arena.attitude()
            self.step(4, 0.08, 0.08, 0.103)
            loaded = self.arena.hopper
            self.assertGreater(loaded, 0.5)
            place(self.arena, x, y, yaw)
            self.arena.attitude()
            self.arena.hopper = loaded + 5
            self.step(6, 0, 0, 0, True)
            self.assertEqual(self.truth.counts()['cycles_completed'], completed)
        first, second = self.truth.report()['cycles']
        self.assertTrue(first['completed'])
        self.assertFalse(second['completed'])
        self.assertLess(first['dig_s'][1], first['dump_s'][0])
        self.assertEqual(first['end_s'], second['start_s'])
        self.assertEqual(second['dig_s'][0], second['start_s'])
        self.assertGreater(first['berm_volume_l'], 2)
        self.assertAlmostEqual(
            first['dumped_kg'] + second['dumped_kg'], self.truth.report()['dumped_kg'], places=6
        )

    def test_watching_changes_nothing(self):
        other = Arena(7, 0, [])
        for command in ((0.1, 0.1, 0.103), (0.2, -0.2), (0, 0, 0, True)):
            self.step(1, *command)
            for _ in range(20):
                other.step(*command)
        np.testing.assert_array_equal(other.z, self.arena.z)
        np.testing.assert_array_equal(other.pose, self.arena.pose)


class RunFolderTests(unittest.TestCase):
    def test_files_of_a_run(self):
        root = Path(tempfile.mkdtemp())
        self.addCleanup(shutil.rmtree, root)
        arena = Arena(7, 1, [])
        truth = Scorecard(arena)
        folder = RunFolder(root / 'run', arena, truth, seed=7, snapshot_s=0.5)
        for _ in range(24):
            truth.update(arena.step(0.2, 0.2))
            folder.update()
        # Readable while the run goes on.
        info = json.loads((root / 'run/run.json').read_text())
        self.assertFalse(info['finished'])
        self.assertEqual(info['snapshots_ms'], [0, 500, 1000])
        folder.close()
        moved = root / 'moved'
        (root / 'run').rename(moved)
        info = json.loads((moved / 'run.json').read_text())
        self.assertTrue(info['finished'])
        self.assertEqual(info['snapshots_ms'], [0, 500, 1000, 1200])
        self.assertNotIn(str(root), json.dumps(info))
        self.assertTrue((moved / info['env_dir'] / 'terrain.json').exists())
        shape = arena.z.shape
        last = np.fromfile(moved / 'dump/z_1200.f32', '<f4').reshape(shape)
        np.testing.assert_allclose(last, arena.z, atol=1e-6)
        with np.load(moved / 'dump/soil_1200.npz') as soil:
            self.assertEqual(soil['loose'].shape, shape)
            self.assertTrue(soil['driven'].any())
        report = json.loads((moved / 'truth.json').read_text())
        self.assertEqual(report['time_s'], 1.2)


if __name__ == '__main__':
    unittest.main()
