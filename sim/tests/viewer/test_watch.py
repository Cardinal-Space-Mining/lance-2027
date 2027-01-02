"""The window over a run that the robot code drives. It opens one, so it only runs when
asked: LUNASIM_WINDOW_TESTS=1, best on a virtual display."""

import math
import os
import tempfile
import time
import tkinter as tk
import unittest
from unittest.mock import patch

from lunasim.environment import setting
from lunasim.viewer import settings


@unittest.skipUnless(setting('WINDOW_TESTS'), 'opens a window')
class WatchTest(unittest.TestCase):
    def setUp(self):
        from lunasim.viewer import watch

        self.watch = watch
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        home = patch.dict(os.environ, XDG_CONFIG_HOME=folder.name)
        home.start()
        self.addCleanup(home.stop)
        try:
            self.window = tk.Tk()
        except tk.TclError as error:
            self.skipTest(str(error))
        self.addCleanup(self.destroy)
        self.window.geometry('1200x800')
        self.chosen = settings.Settings(mode='test', scene='Dig', cpu=True, volume=0)

    def destroy(self):
        try:
            self.window.destroy()
        except tk.TclError:
            pass  # closed by the test

    def choosing(self, venues):
        return self.watch.Choosing(self.window, self.chosen, venues)

    def test_the_menu_offers_what_the_robot_code_is_set_up_for(self):
        menu = self.choosing(('ucf_left',)).menu
        self.assertEqual(list(menu.mode.tabs), ['arena'])
        self.assertEqual(list(menu.venue.titles), ['ucf_left'])
        menu.reset()
        self.assertEqual((menu.venue.value, menu.timed.on), ('ucf_left', False))

    def test_headless_builds_the_arena_and_keeps_the_choice(self):
        choosing = self.choosing(('ksc',))
        choosing.menu.watch.set(False)
        choosing.menu.start()
        choosing.wait()
        self.assertIsNotNone(choosing.arena)
        self.assertIsNone(choosing.watcher)
        self.assertEqual(self.watch.last(('ksc',)), choosing.settings)
        self.assertFalse(settings.config_path().exists())  # lunasim live has its own

    def test_closing_the_menu_runs_nothing(self):
        choosing = self.choosing(('ksc',))
        choosing.close()
        choosing.wait()
        self.assertIsNone(choosing.arena)

    def test_shows_a_run_without_changing_it(self):
        arena, watcher = self.watch.build(self.window, self.chosen)
        for _ in range(3):
            watcher.observe(arena.step(0.2, 0.2))
            watcher.show(math.inf)
        self.assertEqual(watcher.frame, 3)
        self.assertIsNotNone(watcher.shown)
        pose, speed = arena.pose.copy(), arena.chassis.speed
        for key in ('w', 'e', 'space', 'r', '9', 'Escape'):
            watcher.keydown(type('Event', (), {'keysym': key}))
        watcher.focus_lost()
        watcher.show(math.inf)
        self.assertIs(watcher.a, arena)
        self.assertEqual((arena.pose.tolist(), arena.chassis.speed), (pose.tolist(), speed))
        self.assertFalse(watcher.keys & self.watch.RUN_KEYS)
        self.assertFalse(watcher.paused or watcher.menu)

    def test_draws_late_rather_than_hold_up_the_run(self):
        arena, watcher = self.watch.build(self.window, self.chosen)
        watcher.show(math.inf)
        drawn_at = watcher.drawn_at
        watcher.draw_s = 0.03
        watcher.show(time.monotonic())
        self.assertEqual(watcher.drawn_at, drawn_at)
        watcher.drawn_at -= self.watch.LONGEST_S
        watcher.show(time.monotonic())
        self.assertGreater(watcher.drawn_at, drawn_at)
        watcher.close()
        watcher.show(math.inf)  # nothing is left to draw on
        self.assertTrue(watcher.closed)
