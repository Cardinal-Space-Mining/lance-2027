"""Which monitor a new window belongs on. Tk only knows the whole desktop,
which spans every monitor."""

import re
import subprocess

# "0: +*DP-3 2560/700x1440/400+0+0  DP-3": pixels, with millimetres after /
ACTIVE = re.compile(r'\d+: \S+ (\d+)/\d+x(\d+)/\d+\+(\d+)\+(\d+)')
WIDEST = 2.4  # a desktop wider than this is taken for monitors side by side


def monitors(listing):
    """(x, y, width, height) of each monitor in xrandr --listactivemonitors."""
    return [(int(x), int(y), int(w), int(h)) for w, h, x, y in ACTIVE.findall(listing)]


def under(point, found, desktop):
    """The monitor of found that holds point, else the first; without any, the
    part of a (width, height) desktop that one monitor could be."""
    for x, y, width, height in found:
        if x <= point[0] < x + width and y <= point[1] < y + height:
            return x, y, width, height
    if found:
        return found[0]
    width, height = desktop
    return 0, 0, width if width <= WIDEST * height else round(height * 16 / 9), height


def current(window):
    """The monitor the pointer is on: (x, y, width, height)."""
    listing = ''
    if window.tk.call('tk', 'windowingsystem') == 'x11':
        try:
            command = ['xrandr', '--listactivemonitors']
            listing = subprocess.run(command, capture_output=True, text=True, timeout=2).stdout
        except (OSError, subprocess.SubprocessError):
            pass  # no xrandr: make do with the desktop's size
    desktop = window.winfo_screenwidth(), window.winfo_screenheight()
    return under(window.winfo_pointerxy(), monitors(listing), desktop)
