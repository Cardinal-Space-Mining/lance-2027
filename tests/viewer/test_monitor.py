"""A new window opens on one monitor of the desktop, not across them all."""

import unittest

from lunasim.viewer.monitor import monitors, under

TWO = """Monitors: 2
 0: +*DP-3 2560/700x1440/400+0+0  DP-3
 1: +DP-2 1920/530x1080/300+2560+360  DP-2
"""


class MonitorTest(unittest.TestCase):
    def test_the_one_under_the_pointer(self):
        found = monitors(TWO)
        self.assertEqual(under((100, 100), found, (4480, 1440)), (0, 0, 2560, 1440))
        self.assertEqual(under((3000, 700), found, (4480, 1440)), (2560, 360, 1920, 1080))
        # In the corner that no monitor shows.
        self.assertEqual(under((3000, 10), found, (4480, 1440)), (0, 0, 2560, 1440))

    def test_without_a_list_of_monitors(self):
        self.assertEqual(monitors('xrandr: not found'), [])
        self.assertEqual(under((0, 0), [], (1920, 1080)), (0, 0, 1920, 1080))
        self.assertEqual(under((0, 0), [], (3440, 1440)), (0, 0, 3440, 1440))
        self.assertEqual(under((0, 0), [], (4480, 1440)), (0, 0, 2560, 1440))


if __name__ == '__main__':
    unittest.main()
