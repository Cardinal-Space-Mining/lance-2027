"""What differs between two KSC matches: the divider's stones and how the crew
left the bed. Each seed draws both; the generator must know the divider."""

import json
import unittest

import numpy as np

from lunasim import SCENARIO_DIR
from lunasim.sim import arena_cad, finish
from lunasim.sim.arena import Arena
from lunasim.terrain import divider, layout

ROBOT_WIDTH_M = 0.70  # over LANCE-2's tracks
BARRIER = arena_cad.read_venue('ksc')['barrier_rocks']


class DividerTest(unittest.TestCase):
    def test_every_seed_lays_its_own_row(self):
        rows = [divider.stones(BARRIER, seed) for seed in range(300)]
        self.assertEqual({len(row) for row in rows}, {3, 4, 5})
        middles = [np.mean([stone['x'] for stone in row]) for row in rows]
        self.assertGreater(np.ptp(middles), 0.4)
        self.assertEqual(divider.stones(BARRIER, 5), rows[5])

    def test_the_robot_never_fits_between_the_stones(self):
        for seed in range(300):
            x0, y0, x1, y1 = divider.rectangle(BARRIER, seed)
            self.assertTrue(2.5 < x0 < x1 < 4.0, seed)  # clear of the mine and the berm
            edges = [y0]
            for stone in sorted(divider.stones(BARRIER, seed), key=lambda s: s['y']):
                # However the stone is turned, this much of it blocks the way.
                half = stone['width'] / 2
                edges += [stone['y'] - half, stone['y'] + half]
            gaps = np.diff([*edges, y1])[::2]
            self.assertLess(gaps.max(), ROBOT_WIDTH_M, seed)

    def test_the_stones_lie_apart(self):
        for seed in range(6):
            a = Arena(seed, features=[])
            covered = np.zeros(a.z.shape, int)
            for body in a.bodies:
                patch, footprint, _, _ = body.raster
                covered[patch] += footprint
            self.assertEqual(covered.max(), 1, seed)

    def test_the_generator_keeps_clear_of_it(self):
        for seed in range(12):
            arena = layout.generate('ksc', seed, layout.robot_footprint())
            rect = divider.rectangle(BARRIER, seed)
            self.assertIn(rect, arena.config['fixed_obstacles'])
            self.assertEqual(len(arena.config['fixed_obstacles']), 2)  # and the column
            for thing in [*arena.rocks, *arena.craters]:
                near = np.clip([thing.x, thing.y], rect[:2], rect[2:])
                self.assertGreater(np.hypot(*(near - [thing.x, thing.y])), thing.radius, seed)

    def test_a_given_divider_is_left_alone(self):
        own = [[3.0, 0.0, 3.3, 2.0]]
        config = layout.configure('ksc', 1, dict(fixed_obstacles=own))
        self.assertEqual(config['fixed_obstacles'][0], own[0])


class GroundworkTest(unittest.TestCase):
    def test_seeds_differ_in_how_trampled_they_are(self):
        shares = [Arena(seed, features=[]).groundwork['trampled'] for seed in range(8)]
        self.assertGreater(np.ptp(shares), 0.4)

    def test_trampled_beds_are_rougher(self):
        raked, trampled = (Arena(7, features=[], trampled=share) for share in (0.0, 1.0))
        self.assertGreater(trampled.groundwork['boot_prints'], 300)
        self.assertLess(raked.groundwork['boot_prints'], 60)
        open_soil = ~(raked.fixed | trampled.fixed)
        rough = [np.std(np.diff(a.z, axis=1)[open_soil[:, 1:]]) for a in (raked, trampled)]
        self.assertGreater(rough[1], 1.4 * rough[0])
        for a in (raked, trampled):
            self.assertGreaterEqual(a.loose.min(), 0.0)
            boots = a.finish.cells[..., finish.PRINT] < 0
            self.assertFalse((boots & a.fixed).any())

    def test_a_smooth_bed_stays_smooth(self):
        # Calibration runs ask for no relief (roughness 0).
        a = Arena(7, 0, [], trampled=1.0)
        away = ~a.fixed
        self.assertLess(np.abs(a.z[away] - np.median(a.z[away])).max(), 1e-9)

    def test_a_plan_can_choose(self):
        plan = json.loads((SCENARIO_DIR / 'cycle.json').read_text())
        a = Arena.from_plan(3, plan | dict(trampled=0.25), layout='ksc')
        self.assertAlmostEqual(a.groundwork['trampled'], 0.25, delta=0.03)


if __name__ == '__main__':
    unittest.main()
