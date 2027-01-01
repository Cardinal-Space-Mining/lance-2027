"""Generated layouts follow the rules over 100 seeds (LS-08, #8), the hard cases have
what they promise, and the zones match lance's shared.json (LS-07, #7)."""

import json
import math
import unittest

import numpy as np
from scipy.spatial import ConvexHull

from lunasim import parameters
from lunasim.sim.rocks import inside as inside_polygon
from lunasim.terrain import cases, layout, settings
from lunasim.terrain.placing import circle_hits_rect
from lunasim.terrain.routes import joined

SEEDS = range(100)
# Guidebook 2027 §11.3: boulders about 30-40 cm.
BOULDER_DIAMETER_M = (0.30, 0.40)
# lance's names for the generator's zones (lance/config/actions/shared.json).
LANCE_ZONES = {'arena': 'bounds', 'mining': 'excavation', 'offload': 'berm',
               'construction': 'construction'}  # fmt: skip


def within(value, bounds):
    return bounds[0] - 1e-9 <= value <= bounds[1] + 1e-9


class RulesTest(unittest.TestCase):
    # One worker generates the 100 layouts once (tests/conftest.py).
    keep_together = True

    @classmethod
    def setUpClass(cls):
        footprint = layout.robot_footprint()
        cls.layouts = {
            name: [layout.generate(name, seed, footprint) for seed in SEEDS]
            for name in settings.names()
        }

    def test_counts_per_zone(self):
        for name, arenas in self.layouts.items():
            for arena in arenas:
                for zone, counts in arena.config['obstacles'].items():
                    craters = sum(c.zone == zone for c in arena.craters)
                    rocks = sum(r.zone == zone for r in arena.rocks)
                    self.assertTrue(within(craters, counts['craters']), (name, arena.seed, zone))
                    self.assertTrue(within(rocks, counts['rocks']), (name, arena.seed, zone))

    def test_sizes_follow_the_rules(self):
        for name, arenas in self.layouts.items():
            for arena in arenas:
                rocks, craters = arena.config['rocks'], arena.config['craters']
                for c in arena.craters:
                    self.assertTrue(within(c.diameter, craters['diameter']))
                    self.assertLessEqual(c.depth, c.diameter)
                for r in arena.rocks:
                    self.assertTrue(within(r.diameter, BOULDER_DIAMETER_M), (name, arena.seed))
                    self.assertTrue(within(r.height, rocks['height']))
                    self.assertTrue(within(r.embed, rocks['embed']))

    def test_obstacles_clear_of_keepouts_and_each_other(self):
        for name, arenas in self.layouts.items():
            for arena in arenas:
                config, gap = arena.config, arena.config['obstacle_gap']
                placed = list(arena.craters) + list(arena.rocks)
                for o in placed:
                    zone = config['zones'][o.zone]
                    self.assertTrue(zone[0] <= o.x <= zone[2] and zone[1] <= o.y <= zone[3])
                    for rect in config.get('keepout', []):
                        self.assertFalse(circle_hits_rect(o.x, o.y, o.radius, rect))
                    for rect in config.get('fixed_obstacles', []):
                        self.assertFalse(circle_hits_rect(o.x, o.y, o.radius + gap, rect))
                for i, a in enumerate(placed):
                    for b in placed[i + 1 :]:
                        gap_m = math.hypot(a.x - b.x, a.y - b.y) - a.radius - b.radius
                        self.assertGreaterEqual(gap_m, gap - 1e-9, (name, arena.seed))

    def test_reachable_with_a_route_from_the_start_zone(self):
        for arenas in self.layouts.values():
            for arena in arenas:
                self.assert_can_be_driven(arena)
                x0, y0, x1, y1 = arena.zones['start']
                for x, y in arena.footprint.corners(*arena.spawn):
                    self.assertTrue(x0 <= x <= x1 and y0 <= y <= y1)

    def assert_can_be_driven(self, arena):
        config, about = arena.config['traversal'], (arena.name, arena.seed, arena.cases)
        for share in arena.routes.open_share.values():
            self.assertGreaterEqual(share, config['min_reachable_fraction'], about)
        self.assertEqual(arena.routes.start_cut_off, 0, about)
        self.assertGreater(len(arena.route), 1)
        width = 2 * (arena.footprint.half_width + config['clearance_margin'])
        self.assertGreaterEqual(arena.difficulty['narrowest_m'], width - 0.001, about)
        self.assertGreaterEqual(arena.difficulty['detour'], config['min_detour_ratio'])

    def test_asked_for_a_detour(self):
        changes = layout.parse_overrides(['traversal.min_detour_ratio=1.2'])
        for seed in range(5):
            arena = layout.generate('ucf_left', seed, layout.robot_footprint(), changes)
            self.assertGreaterEqual(arena.difficulty['detour'], 1.2)
            self.assert_can_be_driven(arena)

    def test_the_ground_is_never_too_steep(self):
        for amplitude, steepest in ((0.0, 1.0), (0.6, 20.5)):
            changes = dict(surface=dict(amplitude=amplitude, roughness_amplitude=0.0))
            arena = layout.generate('ksc', 5, layout.robot_footprint(), changes)
            self.assertLess(arena.difficulty['steepest_deg'], steepest)
            self.assert_can_be_driven(arena)

    def test_low_rock_seeds(self):
        # H0.6 asks for seeds with 10-15 cm rocks.
        overrides = layout.parse_overrides(['rocks.height=[0.10,0.15]'])
        for seed in range(5):
            arena = layout.generate('ksc', seed, layout.robot_footprint(), overrides)
            self.assertTrue(all(within(r.height, (0.10, 0.15)) for r in arena.rocks))


class CasesTest(unittest.TestCase):
    keep_together = True

    @classmethod
    def setUpClass(cls):
        footprint = layout.robot_footprint()
        cls.arenas = {
            case: [
                layout.generate(name, seed, footprint, dict(cases=[case]))
                for name in settings.names()
                for seed in range(8)
            ]
            for case in cases.CASES
        }

    def each(self, case):
        for arena in self.arenas[case]:
            with self.subTest(arena.name, seed=arena.seed):
                self.assertEqual(arena.cases, [case])
                yield arena

    def test_keep_to_the_rules(self):
        for case in cases.CASES:
            for arena in self.each(case):
                RulesTest.assert_can_be_driven(self, arena)
                for zone, counts in arena.config['obstacles'].items():
                    for kind, found in (('craters', arena.craters), ('rocks', arena.rocks)):
                        self.assertEqual(sum(o.zone == zone for o in found), counts[kind][1])
                for o in arena.craters + arena.rocks:
                    for rect in arena.config['keepout']:
                        self.assertFalse(circle_hits_rect(o.x, o.y, o.radius, rect))

    def test_ground(self):
        for arena in self.each('low_rocks'):
            self.assertLess(max(rock.exposed for rock in arena.rocks), 0.11)
        for arena in self.each('humps'):
            self.assertGreaterEqual(len(arena.humps), 2)
            self.assertTrue(12 < arena.difficulty['steepest_deg'] < 22)
        for arena in self.each('slopes'):
            self.assertTrue(7 < arena.difficulty['steepest_deg'] < 20)
        for arena in self.each('soft_ground'):
            usual = layout.generate(arena.name, arena.seed, arena.footprint)
            self.assertGreater((arena.loose > 0.05).mean(), 3 * (usual.loose > 0.05).mean())

    def test_divots_are_wide_and_can_be_driven_through(self):
        for arena in self.each('divots'):
            self.assertGreaterEqual(len(arena.divots), 1)
            largest = arena.divots[0]
            self.assertGreater(largest.length * largest.width, 2.0)
            self.assertTrue(cases.hits(largest.x, largest.y, 0.01, arena.zones['excavation']))
            self.assertLess(arena.difficulty['steepest_deg'], 22)
            for divot in arena.divots:
                edge = divot.outline()
                middle = arena.grid.sample(arena.base, divot.x, divot.y)
                around = np.median(arena.grid.sample(arena.base, *edge.T))
                self.assertGreater(around - middle, 0.35 * divot.depth)
                for crater in arena.craters:
                    self.assertGreaterEqual(divot.out(crater.x, crater.y), 1)
                for rect in arena.config['keepout'] + arena.config['fixed_obstacles']:
                    self.assertFalse(any(cases.hits(x, y, 0.01, rect) for x, y in edge))

    def test_old_trenches_are_kept_clear(self):
        for arena in self.each('old_trenches'):
            self.assertGreaterEqual(len(arena.trenches), 1)
            for trench in arena.trenches:
                for o in arena.craters + arena.rocks:
                    u, v = trench.local(o.x, o.y)
                    along = max(abs(u) - trench.length / 2, 0)
                    across = max(abs(v) - trench.width / 2, 0)
                    self.assertGreater(math.hypot(along, across), o.radius)

    def test_routes(self):
        for arena in self.each('narrow_gap'):
            self.assertLess(arena.difficulty['narrowest_m'], 2 * arena.footprint.half_width + 0.2)
        for arena in self.each('detour'):
            least = arena.config['traversal']['long_detour']
            self.assertGreaterEqual(arena.difficulty['detour'], least)

    def test_a_pocket_has_one_way_out(self):
        for arena in self.each('pocket'):
            pinned = [o for o in arena.craters + arena.rocks if o.pinned]
            self.assertEqual(len(pinned), 3)
            # Two of them face each other across it, and the third closes its far end.
            pairs = [(a, b) for i, a in enumerate(pinned) for b in pinned[i + 1 :]]
            sides = max(pairs, key=lambda two: math.dist(*((o.x, o.y) for o in two)))
            far_end = next(o for o in pinned if o not in sides)
            middle = np.mean([(o.x, o.y) for o in sides], axis=0)
            way_out = math.atan2(middle[1] - far_end.y, middle[0] - far_end.x)
            free, res, (x0, y0) = arena.routes.reachable, 0.05, arena.bounds[:2]
            start = np.zeros_like(free)
            start[round((middle[1] - y0) / res), round((middle[0] - x0) / res)] = True
            self.assertTrue(free[start].all())
            y, x = np.mgrid[: free.shape[0], : free.shape[1]] * res
            away = np.hypot(x + x0 - middle[0], y + y0 - middle[1])
            leaving = joined(free & (away < 0.8), start) & (away > 0.7)
            self.assertTrue(leaving.any())
            angles = np.arctan2(y + y0 - middle[1], x + x0 - middle[0])[leaving] - way_out
            self.assertLess(np.abs(np.angle(np.exp(1j * angles))).max(), np.radians(90))

    def test_a_hidden_crater_lies_behind_its_rock(self):
        for arena in self.each('hidden_crater'):
            crater = next(c for c in arena.craters if c.pinned)
            rock = next(r for r in arena.rocks if r.pinned)
            x0, y0, x1, y1 = arena.zones['start']
            away = [(o.x - (x0 + x1) / 2, o.y - (y0 + y1) / 2) for o in (rock, crater)]
            bearings = [math.atan2(y, x) for x, y in away]
            self.assertAlmostEqual(*bearings, places=6)
            self.assertLess(math.hypot(*away[0]), math.hypot(*away[1]))

    def test_obstacles_beside_the_zones(self):
        for case, zone in (('berm_approach', 'construction'), ('start_exit', 'start')):
            for arena in self.each(case):
                near = [o for o in arena.craters + arena.rocks if o.pinned]
                self.assertGreaterEqual(len(near), 1)
                for o in near:
                    self.assertTrue(circle_hits_rect(o.x, o.y, o.radius + 0.03, arena.zones[zone]))

    def test_mixed_draws_one_to_three(self):
        footprint, drawn = layout.robot_footprint(), []
        for seed in range(30):
            arena = layout.generate('ksc', seed, footprint, dict(cases='mixed'))
            self.assertTrue(1 <= len(arena.cases) <= 3)
            drawn += arena.cases
        self.assertGreater(len(set(drawn)), 8)


class LanceZonesTest(unittest.TestCase):
    def test_zones_match_shared_json(self):
        shared = parameters.REPO_DIR.parent / 'lance' / 'config' / 'actions' / 'shared.json'
        if not shared.is_file():
            self.skipTest('no lance checkout next to LunaSIM')
        zones = json.loads(shared.read_text())['pragma:constants']['zone']
        for name in settings.names():
            config = settings.load(name)
            for lance_name, ours in LANCE_ZONES.items():
                box = zones[name][lance_name]
                rect = config['bounds'] if ours == 'bounds' else config['zones'][ours]
                np.testing.assert_allclose(rect, [*box['min'][:2], *box['max'][:2]], err_msg=name)


class FixedObstaclesTest(unittest.TestCase):
    def test_fixed_obstacles_match_the_venue_meshes(self):
        # The layout's fixed obstacles (the KSC column and divider) are where
        # the venue's collision meshes and the barrier rocks block the bed,
        # and nothing else is.
        from lunasim import SCENARIO_DIR
        from lunasim.sim.arena import Arena

        plan = json.loads((SCENARIO_DIR / 'cycle.json').read_text())
        for name in settings.names():
            a = Arena.from_plan(0, plan, layout=name)
            barrier = np.zeros_like(a.fixed)
            for _, parts in a.rocks[len(a.rocks) - a.num_barrier_rocks :]:
                for vertices, _ in parts:
                    barrier |= inside_polygon(
                        vertices[ConvexHull(vertices[:, :2]).vertices, :2], a.X, a.Y
                    )
            blocked, rects = a.env['fixed'] | barrier, a.layout.config.get('fixed_obstacles', [])
            covered = np.zeros_like(blocked)
            for x0, y0, x1, y1 in rects:
                inside = (a.X >= x0) & (a.X <= x1) & (a.Y >= y0) & (a.Y <= y1)
                # The KSC divider is a row of rocks with gaps, most of it open.
                self.assertGreater(blocked[inside].mean(), 0.15, (name, x0, y0))
                grown = (a.X >= x0 - 0.05) & (a.X <= x1 + 0.05)
                covered |= grown & (a.Y >= y0 - 0.05) & (a.Y <= y1 + 0.05)
            # Thin markers (UCF's berm poles) are a few cells each.
            self.assertLess(int((blocked & ~covered).sum()), 50, name)


if __name__ == '__main__':
    unittest.main()
