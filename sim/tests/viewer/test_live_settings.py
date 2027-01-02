"""The live window's settings, run statistics and command line, without a window."""

import io
import json
import math
import tempfile
import unittest
from contextlib import redirect_stderr
from pathlib import Path
from unittest.mock import patch

import numpy as np

from lunasim import SCENARIO_DIR, progress
from lunasim.sim.arena import Arena
from lunasim.sim.competition import Match
from lunasim.sim.mechanism import Tools
from lunasim.terrain.layout import generate, parse_overrides, robot_footprint
from lunasim.viewer import settings, stats
from lunasim.viewer.settings import Settings


class SettingsTest(unittest.TestCase):
    def test_saved_and_loaded(self):
        chosen = Settings(
            mode='test', scene='Dig', bed='ksc26_run2', venue='ucf_left', cases=['humps'],
            terrain={'rocks': 'tall'}, layout_set={'rocks': {'height': [0.1, 0.15]}}, seed=3,
            start=[1.0, 2.0], heading_deg=90.0, load_kg=20.0, timed=False, resolution='75',
            lidar_errors='heavy',
        )  # fmt: skip
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'new' / 'live.json'
            settings.save(chosen, path)
            self.assertEqual(settings.load(path), chosen)

    def test_unreadable_files_give_the_defaults(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'live.json'
            self.assertEqual(settings.load(path), Settings())
            for words in ('{', '[]', '{"unknown": 1}'):
                path.write_text(words)
                self.assertEqual(settings.load(path), Settings())

    def test_unusable_values_go_back_to_their_defaults(self):
        broken = Settings(
            mode='race', scene='Moon', venue='mars', bed='mars', terrain={'rocks': 'soft'},
            cases=['ghosts'], plan_file=4, layout_set=3, seed=-1, start=[1.0], minutes='long',
            load_kg=900.0, resolution='110', detail=None, timed=1, view=None, lidar_errors='fog',
        )  # fmt: skip
        cleaned = broken.cleaned()
        self.assertEqual(cleaned, Settings(load_kg=settings.MAX_LOAD_KG))

    def test_files_from_before_the_modes_keep_what_ran(self):
        def loaded(**saved):
            with tempfile.TemporaryDirectory() as folder:
                path = Path(folder) / 'live.json'
                path.write_text(json.dumps(saved))
                return settings.load(path)

        self.assertEqual(loaded(scene='KSC', layout='ucf_right'), Settings(venue='ucf_right'))
        self.assertEqual(loaded(layout='ksc26_run2'), Settings(mode='bed', bed='ksc26_run2'))
        found = loaded(scene='Dig', layout=None, load_kg=5.0)
        self.assertEqual(found, Settings(mode='test', scene='Dig', load_kg=5.0))

    def test_a_mode_leaves_out_what_belongs_to_the_others(self):
        everything = dict(
            venue='ucf_left', terrain={'relief': 'flat'}, cases='mixed', bed='ksc26_run2',
            scene='Rocks', autoplay=True, start=[1.0, 1.0],
        )  # fmt: skip
        arena, bed, test = (Settings(mode=m, **everything).cleaned() for m in settings.MODES)
        self.assertEqual(arena.layout, 'ucf_left')
        self.assertEqual(arena.overrides, {'surface': {'amplitude': 0.0}, 'cases': 'mixed'})
        self.assertEqual((bed.layout, bed.overrides), ('ksc26_run2', {}))
        self.assertEqual((test.layout, test.overrides), (None, {}))
        self.assertEqual([s.scenario[0].name for s in (arena, bed, test)],
                         ['ksc27.json', 'ksc27.json', 'survey.json'])  # fmt: skip
        # Only a test scene has a scripted drive, and that knows one start.
        self.assertEqual([s.autoplay for s in (arena, bed, test)], [False, False, True])
        self.assertEqual([s.start for s in (arena, bed, test)], [[1.0, 1.0], [1.0, 1.0], None])

    def test_every_choice_of_terrain_makes_an_arena(self):
        for name, choices in settings.TERRAIN.items():
            for picked in choices:
                with self.subTest(name=name, picked=picked):
                    chosen = Settings(terrain={name: picked})
                    made = generate('ksc', 5, robot_footprint(), chosen.overrides)
                    self.assertEqual(made.name, 'ksc')

    def test_what_was_set_by_hand_counts_more_than_a_choice(self):
        by_hand = {'rocks': {'height': [0.12, 0.13]}}
        chosen = Settings(terrain={'rocks': 'tall'}, layout_set=by_hand)
        self.assertEqual(chosen.overrides, by_hand)

    def test_robot_code_gets_only_what_it_is_set_up_for(self):
        asked = Settings(mode='bed', venue='ksc', seed=3)
        self.assertEqual(settings.modes(('ksc',)), settings.MODES)
        self.assertEqual(settings.for_robot_code(asked, ('ksc', 'ucf_left')), asked)
        confined = settings.for_robot_code(asked, ('ucf_left',))
        self.assertEqual((confined.mode, confined.venue, confined.seed), ('arena', 'ucf_left', 3))
        # It drives, so no script does.
        watched = Settings(mode='test', scene='Dig', autoplay=True)
        self.assertFalse(settings.for_robot_code(watched, ('ksc',)).autoplay)

    def test_each_mode_builds_its_arena(self):
        options = dict(cases=['humps'], bed='ksc26_run1', scene='Dump')
        arena, bed, test = (
            settings.build(Settings(mode=mode, **options))[0] for mode in settings.MODES
        )
        self.assertEqual(arena.layout.cases, ['humps'])
        self.assertEqual((bed.layout, bed.measured), (None, 'ksc26_run1'))
        self.assertEqual((test.layout, test.measured, test.match), (None, None, None))

    def test_a_plan_file_runs(self):
        path = SCENARIO_DIR / 'crossing.json'
        chosen = Settings(mode='test', scene='Trace', plan_file=str(path)).cleaned()
        self.assertEqual(chosen.scenario, (path, 11))
        self.assertEqual(Settings(mode='test', scene='Trace').cleaned().scene, 'KSC')

    def test_resolution_and_detail(self):
        self.assertIsNone(Settings().fixed_scale)
        self.assertEqual(Settings(resolution='75').fixed_scale, 0.75)
        self.assertIsNone(Settings().pinned_level)
        self.assertEqual(Settings(detail='full').pinned_level, 0)

    def test_rules_reach_the_arena(self):
        chosen = Settings(timed=False, thermal_cutoff=False, load_kg=20.0, loose_cm=5.0)
        arena, commands = settings.build(chosen)
        self.assertGreater(len(commands), 0)
        self.assertEqual(arena.match.duration, math.inf)
        self.assertFalse(arena.power.thermal_cutoff)
        self.assertAlmostEqual(arena.hopper, 20.0)
        self.assertAlmostEqual(arena.mass(), arena.original_mass)
        settings.apply_rules(arena, Settings(minutes=2.0))
        self.assertEqual(arena.match.duration, 120.0)
        self.assertTrue(arena.power.thermal_cutoff)

    def test_layout_changes_are_spelled_as_they_are_read(self):
        try:
            from lunasim.viewer.launcher import spelled
        except ImportError as error:  # no Tk here
            self.skipTest(str(error))
        words = ['rocks.height=[0.1,0.15]', 'traversal.min_detour_ratio=1.2']
        self.assertEqual(spelled(parse_overrides(words)), words)


class RunStatsTest(unittest.TestCase):
    def test_totals(self):
        a = Arena(7, 0, [])
        a.hopper = 30.0
        run = stats.RunStats(a)
        for _ in range(40):
            a.step(0.4, 0.4)
            run.observe(a, 0.05)
        self.assertAlmostEqual(run.elapsed_s, 2.0)
        self.assertGreater(run.distance_m, 0.2)
        self.assertGreater(run.energy_wh, 0.0)
        self.assertEqual(run.loads, 0)
        for _ in range(160):
            a.step(0, 0, Tools(0.12, 0, 160))
            run.observe(a, 0.05)
        self.assertEqual(run.loads, 1)

    def test_a_load_is_what_was_dug_since_the_last_one(self):
        run = stats.RunStats(Arena(7, 0, []))
        # (unloaded so far, still aboard) in kg. The first load goes in two parts.
        steps = [(0, 40), (15, 25), (15, 25), (39, 1), (40, 0), (40, 30), (41, 60), (90, 11)]
        counts = []
        for delivered, aboard in steps:
            run.count_load(delivered, aboard)
            counts.append(run.loads)
        self.assertEqual(counts, [0, 1, 1, 1, 1, 1, 1, 2])

    def test_every_scene_state_has_rows(self):
        a = Arena(7, 0, [])
        run = stats.RunStats(a)
        self.assertNotIn('MATCH', [title for title, _ in stats.sections(a, run)])
        a.match = Match(duration_s=np.inf)
        sections = stats.sections(a, run)
        self.assertIn('MATCH', [title for title, _ in sections])
        for _, rows in sections:
            for row in rows:
                self.assertTrue(row.label and row.text)
                self.assertTrue(row.fill is None or 0 <= row.fill <= 1)
        self.assertTrue(all(len(row) == 2 for row in stats.summary(a, run)))

    def test_clock(self):
        self.assertEqual(stats.clock(899.2), '15:00')
        self.assertEqual(stats.clock(-1), '00:00')
        self.assertEqual(stats.clock(math.inf), '--:--')


class CommandLineTest(unittest.TestCase):
    def setUp(self):
        try:
            from lunasim.viewer import live
        except ImportError as error:  # no Tk here
            self.skipTest(str(error))
        self.live = live

    def chosen(self, *argv, saved=None):
        with patch.object(self.live.config, 'load', return_value=saved or Settings()):
            return self.live.chosen(*self.live.parse(list(argv)))

    def test_no_options_open_the_menu_with_the_last_settings(self):
        saved = Settings(mode='test', scene='Rocks', timed=False)
        found, straight_in = self.chosen(saved=saved)
        self.assertEqual((found, straight_in), (saved, False))
        self.assertTrue(self.chosen('--last', saved=saved)[1])
        self.assertEqual(self.chosen('--cpu'), (Settings(cpu=True), False))

    def test_scene_options_start_a_fresh_scene(self):
        saved = Settings(scene='Rocks', load_kg=30.0, resolution='100')
        found, straight_in = self.chosen(
            *('--layout', 'ksc', '--seed', '0', '--untimed', '--view', 'far_ptz'),
            *('--lidar-errors', 'none'),
            saved=saved,
        )
        self.assertTrue(straight_in)
        expected = Settings(
            seed=0,
            timed=False,
            view='camera:far_ptz',
            resolution='100',
            lidar_errors='none',
        )
        self.assertEqual(found, expected)

    def test_scene_options_choose_the_mode(self):
        def mode(*argv):
            found, straight_in = self.chosen(*argv)
            self.assertTrue(straight_in)
            return found.mode, found.layout, found.scenario[0].name, found.autoplay

        self.assertEqual(mode('--seed', '3'), ('arena', 'ksc', 'ksc27.json', False))
        self.assertEqual(mode('--layout', 'ksc26_run2'), ('bed', 'ksc26_run2', 'ksc27.json', False))
        self.assertEqual(mode('--scene', 'Dig'), ('test', None, 'cycle.json', False))
        self.assertEqual(mode('--autoplay'), ('test', None, 'ksc27.json', True))
        plan = str(SCENARIO_DIR / 'survey.json')
        self.assertEqual(mode('--plan', plan), ('test', None, 'survey.json', True))

    def test_arena_options_reach_the_layout(self):
        found, _ = self.chosen('--cases', 'humps,detour', '--set', 'rocks.height=[0.1,0.15]')
        self.assertEqual(set(found.cases), {'humps', 'detour'})
        self.assertEqual(found.layout_set, {'rocks': {'height': [0.1, 0.15]}})

    def test_modes_do_not_mix(self):
        for argv in (
            ('--scene', 'Dig', '--layout', 'ksc'),
            ('--scene', 'Dig', '--cases', 'humps'),
            ('--layout', 'ksc26_run1', '--set', 'rocks.height=[0.1,0.15]'),
            ('--autoplay', '--layout', 'ksc'),
        ):
            with self.subTest(argv=argv), redirect_stderr(io.StringIO()):
                self.assertRaises(SystemExit, self.live.parse, list(argv))


class ProgressTest(unittest.TestCase):
    def test_an_arena_names_its_steps_in_order(self):
        heard = []
        with progress.heard_by(heard.append):
            settings.build(Settings(seed=1234))  # an arena no other test has built
        self.assertEqual(['gpu', *heard], list(progress.STEPS))
        settings.build(Settings(mode='bed'))
        self.assertEqual(len(heard), len(progress.STEPS) - 1)  # nobody listens any more

    def test_the_bar_only_grows(self):
        for first in (True, False):
            shares = [progress.share_done(step, first) for step in progress.STEPS]
            self.assertEqual(shares[0], 0.0)
            self.assertEqual(shares, sorted(shares))
            self.assertLess(shares[-1], 1.0)


if __name__ == '__main__':
    unittest.main()
