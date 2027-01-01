"""Arenas drawn from a layout and a seed (terrain/layout.py)."""

import contextlib
import io
import json
import tempfile
import unittest
from pathlib import Path

import numpy as np

from lunasim.terrain import layout, settings

# KSC's berm box as our arena frame has it (#63).
TARGET = (4.12, 0.29, 6.32, 1.19)


class SettingsTest(unittest.TestCase):
    def test_a_search_can_be_abandoned(self):
        asked = []

        def go_on(attempt):
            asked.append(attempt)
            return False

        with self.assertRaises(layout.AbandonedError):
            layout.generate('ksc', 1, layout.robot_footprint(), go_on=go_on)
        self.assertEqual(asked, [1])

    def test_changes_reach_the_arena(self):
        changes = layout.parse_overrides(['rocks.height=[0.10,0.15]', 'loose_patches.count=1'])
        config = settings.load('ksc', changes)
        self.assertEqual(config['rocks']['height'], [0.10, 0.15])
        self.assertEqual(config['rocks']['diameter'], [0.3, 0.4])

    def test_refuses_what_it_does_not_know(self):
        for changes in (dict(rock=1), dict(rocks=dict(hight=[0.1, 0.2]))):
            with self.assertRaisesRegex(ValueError, 'no setting'):
                settings.load('ksc', changes)
        with self.assertRaisesRegex(ValueError, 'no layout'):
            settings.load('mars')
        with self.assertRaisesRegex(ValueError, 'no case'):
            layout.generate('ksc', 0, layout.robot_footprint(), dict(cases=['swamp']))


class SeedTest(unittest.TestCase):
    def test_a_seed_gives_one_arena(self):
        first, again, other = (
            layout.terrain_record(layout.generate('ksc', seed, layout.robot_footprint()))
            for seed in (42, 42, 43)
        )
        self.assertEqual(first, again)
        self.assertNotEqual(first['rocks'], other['rocks'])


class BermTest(unittest.TestCase):
    # Where the rods at the corners of KSC's berm stood in the LiDAR of 2026 (#63):
    # run 1, then run 2 (docs/calibration.md, The berm's box).
    RODS = (((4.07, 0.29), (4.17, 1.23), (6.33, 0.27), (6.31, 1.10)),
            ((4.09, 0.27), (4.15, 1.10), (6.33, 0.22), (6.31, 1.11)))  # fmt: skip

    def test_kscs_box_is_where_the_rods_stood(self):
        x0, y0, x1, y1 = settings.load('ksc')['zones']['berm']
        self.assertEqual((x0, y0, x1, y1), TARGET)
        for run in self.RODS:
            np.testing.assert_allclose(
                np.mean(run, axis=0), [(x0 + x1) / 2, (y0 + y1) / 2], atol=0.07
            )
            corners = [(x0, y0), (x0, y1), (x1, y0), (x1, y1)]
            np.testing.assert_allclose(run, corners, atol=0.10)


class ArenaFromLayoutTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        from lunasim import SCENARIO_DIR
        from lunasim.sim.arena import Arena

        cls.Arena = Arena
        cls.plan = json.loads((SCENARIO_DIR / 'cycle.json').read_text())
        cls.arena = Arena.from_plan(42, cls.plan, layout='ksc')

    def test_obstacles_where_the_generator_put_them(self):
        a, generated = self.arena, self.arena.layout
        self.assertEqual(len(a.rocks), len(generated.rocks) + a.num_barrier_rocks)
        self.assertEqual(len(a.pits), len(generated.craters))
        for (_, parts), rock in zip(a.rocks, generated.rocks):
            points = np.vstack([v for v, _ in parts])
            reach = np.hypot(points[:, 0] - rock.x, points[:, 1] - rock.y).max()
            self.assertLessEqual(reach, rock.radius + 1e-9)
            self.assertTrue(a.fixed[round(rock.y / 0.01), round(rock.x / 0.01)])
        for pit, crater in zip(a.pits, generated.craters):
            self.assertEqual((pit['x'], pit['y']), (crater.x, crater.y))
            self.assertAlmostEqual(pit['diameter'], crater.diameter)

    def test_layout_command_writes_the_arena_that_is_driven(self):
        with tempfile.TemporaryDirectory() as folder:
            with contextlib.redirect_stdout(io.StringIO()):
                layout.main([folder, '--seed', '42'])
            written = json.loads((Path(folder) / 'terrain.json').read_text())
        driven = [[rock.x, rock.y, rock.height] for rock in self.arena.layout.rocks]
        self.assertTrue(
            np.allclose(
                [[r['x'], r['y'], r['height']] for r in written['rocks']], driven, atol=1e-3
            )
        )

    def test_starts_at_the_spawn(self):
        np.testing.assert_allclose(self.arena.pose, self.arena.layout.spawn)
        self.assertFalse(self.arena.blocked(self.arena.pose))

    def test_each_heading_starts_in_the_start_zone(self):
        footprint = self.arena.layout.footprint
        x0, y0, x1, y1 = self.arena.layout.zones['start']
        for heading in (0, 90, 180, 270):
            a = self.Arena.from_plan(42, self.plan, layout='ksc', heading_deg=heading)
            self.assertAlmostEqual(a.pose[2], np.radians(heading))
            for cx, cy in footprint.corners(*a.pose):
                self.assertTrue(x0 <= cx <= x1 and y0 <= cy <= y1)
            self.assertFalse(a.blocked(a.pose))

    def test_venue_walls_frame_each_bed(self):
        # Wrong frames would put walls across the bed: nothing of the venue
        # stands inside a layout's bed but its fixed obstacles.
        for name in settings.names():
            a = self.Arena.from_plan(42, self.plan, layout=name)
            tris = a.env['inside'][1]
            corners = np.stack([tris[:, 0:3], tris[:, 0:3] + tris[:, 3:6],
                                tris[:, 0:3] + tris[:, 6:9]], 1)  # fmt: skip
            low, high = corners.min(1), corners.max(1)
            # Robot height, 0.2 m in from the walls (KSC's ledge and brackets),
            # and wider than UCF's berm marker poles.
            thin = (high[:, :2] - low[:, :2]).max(1) < 0.05
            inside = ~thin & (
                (low[:, 0] > 0.2) & (high[:, 0] < a.width_m - 0.2)
                & (low[:, 1] > 0.2) & (high[:, 1] < a.height_m - 0.2)
                & (high[:, 2] > 0.1) & (low[:, 2] < 1.0)
            )  # fmt: skip
            for x0, y0, x1, y1 in a.layout.config.get('fixed_obstacles', []):
                inside &= ~((low[:, 0] > x0 - 0.1) & (high[:, 0] < x1 + 0.1)
                            & (low[:, 1] > y0 - 0.1) & (high[:, 1] < y1 + 0.1))  # fmt: skip
            self.assertEqual(int(inside.sum()), 0, name)
            self.assertEqual(a.z.shape, (round(a.height_m / 0.01) + 1, round(a.width_m / 0.01) + 1))

    def test_explicit_start(self):
        a = self.Arena.from_plan(42, self.plan, layout='ksc', start=[1.0, 1.0], heading_deg=180)
        np.testing.assert_allclose(a.pose, [1.0, 1.0, np.pi])


if __name__ == '__main__':
    unittest.main()
