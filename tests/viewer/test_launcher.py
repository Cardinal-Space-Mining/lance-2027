"""The launch menu's plan. It opens a window, so it only runs when asked:
LUNASIM_WINDOW_TESTS=1, best on a virtual display."""

import time
import tkinter as tk
import unittest

from lunasim.environment import setting
from lunasim.terrain import cases
from lunasim.viewer import launcher, settings

# These are at odds with each other for this seed: 200 attempts take half a minute.
SEED = 21
IMPOSSIBLE = list(cases.CASES)[:10]


@unittest.skipUnless(setting('WINDOW_TESTS'), 'opens a window')
class PlanTest(unittest.TestCase):
    def setUp(self):
        try:
            self.window = tk.Tk()
        except tk.TclError as error:
            self.skipTest(str(error))
        self.addCleanup(self.window.destroy)
        self.window.geometry('1500x1100')
        chosen = settings.Settings(seed=SEED)
        self.menu = launcher.Launcher(self.window, chosen, [('Orbit', 'Chase')], print)
        self.menu.pack(fill='both', expand=True)

    def drawn(self, limit_s=10.0):
        """Wait for the arena, and say how long it took."""
        start = time.perf_counter()
        while self.menu.drawing and time.perf_counter() - start < limit_s:
            self.window.update()
            time.sleep(0.01)
        return time.perf_counter() - start

    def test_a_search_nobody_wants_any_more_does_not_hold_up_the_next(self):
        self.drawn()
        shown = self.menu.shown
        self.menu.hard.choose(launcher.OWN_CASES)
        for name in IMPOSSIBLE:
            self.menu.cases.flip(name)
        self.drawn(1.5)
        self.assertIsNotNone(self.menu.drawing)
        self.menu.show_plan()
        self.assertGreater(len(self.menu.plan.find_all()), 15)  # the last arena, faint
        self.menu.hard.choose(cases.NONE)
        self.assertLess(self.drawn(), 3.0)
        self.assertEqual(self.menu.shown.rocks, shown.rocks)

    def test_says_on_the_plan_that_there_is_no_such_arena(self):
        self.drawn()
        self.menu.drawing = launcher.Drawing(self.menu.collected(), SEED)
        self.menu.drawing.work.result()
        self.menu.drawing.work = launcher.DRAWERS.submit(self.fail_to_find)
        self.menu.look()
        self.drawn()
        plan = self.menu.plan
        words = [plan.itemcget(i, 'text') for i in plan.find_all() if plan.type(i) == 'text']
        self.assertIn(launcher.NO_ARENA, words)

    @staticmethod
    def fail_to_find():
        raise RuntimeError('no ksc arena')
