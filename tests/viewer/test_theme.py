"""The live window's own widgets. They open a window, so they only run when asked:
LUNASIM_WINDOW_TESTS=1, best on a virtual display."""

import tkinter as tk
import unittest

from lunasim.environment import setting
from lunasim.viewer import theme


@unittest.skipUnless(setting('WINDOW_TESTS'), 'opens a window')
class MenuTest(unittest.TestCase):
    def setUp(self):
        try:
            self.window = tk.Tk()
        except tk.TclError as error:
            self.skipTest(str(error))
        self.addCleanup(self.window.destroy)
        self.window.geometry('400x300')
        self.picked, self.keys = [], []
        self.window.bind('<KeyPress>', lambda e: self.keys.append(e.keysym))
        items = [('One', lambda: self.picked.append(1)), ('Two', lambda: self.picked.append(2))]
        bar = tk.Frame(self.window, bg=theme.BG)
        bar.pack(fill='x')
        self.menu = theme.Menu(bar, 'Cameras', lambda: items)
        self.menu.pack(side='left')
        self.view = tk.Canvas(self.window)
        self.view.pack(fill='both', expand=True)
        self.window.update()
        self.window.focus_force()
        self.window.update()

    def click(self, widget):
        widget.event_generate('<ButtonPress-1>', x=3, y=3)
        widget.event_generate('<ButtonRelease-1>', x=3, y=3)
        self.window.update()

    def rows(self):
        return self.menu.list.winfo_children()[0].winfo_children()

    def test_a_click_beside_the_list_closes_it(self):
        self.click(self.menu)
        self.assertEqual([row['text'] for row in self.rows()], ['One', 'Two'])
        self.click(self.view)
        self.assertIsNone(self.menu.list)
        self.assertEqual(self.picked, [])

    def test_its_button_closes_it_again(self):
        self.click(self.menu)
        self.click(self.menu)
        self.assertIsNone(self.menu.list)

    def test_an_item_is_picked_once_and_closes_it(self):
        self.click(self.menu)
        self.click(self.rows()[1])
        self.assertIsNone(self.menu.list)
        self.assertEqual(self.picked, [2])

    def test_the_window_keeps_the_keyboard(self):
        self.click(self.menu)
        self.assertIsNone(self.window.grab_current())
        self.window.event_generate('<KeyPress-space>')
        self.window.update()
        self.assertEqual(self.keys, ['space'])
        self.assertIsNotNone(self.menu.list)


@unittest.skipUnless(setting('WINDOW_TESTS'), 'opens a window')
class RedrawTest(unittest.TestCase):
    def test_every_widget_is_told_to_draw_all_of_itself(self):
        try:
            window = tk.Tk()
        except tk.TclError as error:
            self.skipTest(str(error))
        self.addCleanup(window.destroy)
        switch = theme.Switch(window, 'Match clock', True)
        switch.pack()
        window.update()
        told = {}
        for widget in (switch.knob, switch.title):
            widget.bind('<Expose>', lambda e: told.update({e.widget: (e.width, e.height)}))
        theme.redraw(window)
        window.update()
        for widget in (switch.knob, switch.title):
            self.assertEqual(told[widget], (widget.winfo_width(), widget.winfo_height()))


if __name__ == '__main__':
    unittest.main()
