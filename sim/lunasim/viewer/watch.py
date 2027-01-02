"""The launch menu and the live window for a run that the robot's program drives
(`pixi run launch source:=sim with:=menu`).

choose() opens the menu and builds the arena that it is left with. Watcher is the live
window over that arena: the bridge steps it, and the window only shows it. Its settings
are remembered apart from those of `lunasim live`, in ~/.config/lunasim/bridge.json.
"""

import time
import tkinter as tk

from ..gpu import cuda_backend
from ..sensors import arena_cameras
from ..sim import boards as reflectors
from . import hud
from . import settings as config
from .controls import DRIVE_KEYS
from .launcher import Launcher
from .live import Simulator, open_window, view_choices
from .loading import Loading
from .pacing import STEP_S

POLL_S = 0.02  # between looks at the menu
LONGEST_S = 0.5  # without a new picture, however little time there is for one
BORROWED_S = STEP_S / 2  # that a picture may take from the next step, which catches up
# Keys of the live window that change the run.
RUN_KEYS = DRIVE_KEYS | {'9', '0', 'p', 'h', 'r', 'space'}
# What the live window's start() puts on the menu instead of failing with it.
UNUSABLE = SystemExit, RuntimeError, ValueError, KeyError, TypeError


def defaults():
    """A bed, a robot and a crew as at KSC, and no clock: when one runs out, the robot
    stops for good."""
    return config.Settings(boards=reflectors.KSC, timed=False)


def settings_path():
    return config.config_path('bridge.json')


def last(venues):
    """The settings that the robot code ran with last, where it is set up for venues."""
    path = settings_path()
    saved = config.load(path) if path.exists() else defaults()
    return config.for_robot_code(saved, venues)


class Watcher(Simulator):
    """The live window on a run that somebody else steps."""

    drives = False
    help_keys = (*hud.VIEW_KEYS, ('F1', 'these keys'))
    session = None
    closed = False
    draw_s = 0.0  # what a picture takes, by the last ones
    drawn_at = 0.0

    def __init__(self, window, settings):
        self.settings_path = settings_path()
        super().__init__(window, settings)
        self.pad = None  # the robot code has the controller
        window.title('LunaSIM  /  driven by the robot code')
        window.protocol('WM_DELETE_WINDOW', self.close)

    def load(self, settings):
        super().load(settings)
        self.manual, self.paused = True, False
        self.before = self.pose = self.a.R, self.a.base

    # --- For the bridge -------------------------------------------------------

    def observe(self, blocked):
        """Take in the step that the session has just made."""
        self.before, self.pose = self.pose, (self.a.R, self.a.base)
        self.blocked = blocked
        self.run.observe(self.a, STEP_S)
        self.sound.hear(*self.listener.observe(self.a, STEP_S, blocked))
        self.frame += 1
        self.sim_rate.add(time.monotonic(), self.frame * STEP_S)
        self.dirty = True

    def show(self, deadline):
        """Handle the window's events, and draw if that fits before deadline (on the
        monotonic clock), or nearly, or has not for LONGEST_S."""
        self.win.update()
        now = time.monotonic()
        late = now + self.draw_s > deadline + BORROWED_S
        if self.closed or (late and now - self.drawn_at < LONGEST_S):
            return
        self.take_turn(now)
        self.win.update_idletasks()
        self.drawn_at = time.monotonic()
        self.draw_s += 0.2 * (self.drawn_at - now - self.draw_s)

    def close(self):
        """Put the window away. The run goes on."""
        if not self.closed:
            self.closed = True
            self.sound.close()
            self.win.destroy()

    # --- What the live window does to a run, and this one doesn't ---------------

    def tick(self):
        """The bridge calls show() when it has the time."""

    def advance(self, now):
        return self.before

    def sweep(self, previous):
        """The one that the robot code got: another would draw on the arena's random
        numbers, and change the run."""
        scanned = self.session and self.session.scanned
        return scanned or super().sweep(previous)

    def keydown(self, event):
        return 'break' if event.keysym.lower() in RUN_KEYS else super().keydown(event)

    def focus_lost(self):
        if self.win.focus_get() is None:
            self.controls.clear()
            self.drag = None

    def brake(self):
        pass

    def open_menu(self):
        pass


class Choosing:
    """The launch menu before a run of the robot code, until it has built an arena or
    its window is closed."""

    def __init__(self, window, settings, venues):
        self.window = window
        self.arena = self.watcher = self.settings = None
        self.closed = False
        window.protocol('WM_DELETE_WINDOW', self.close)
        self.menu = Launcher(
            window,
            settings,
            view_choices(arena_cameras.known()),
            self.start,
            venues=venues,
            defaults=config.for_robot_code(defaults(), venues),
        )
        self.menu.place(x=0, y=0, relwidth=1, relheight=1)

    def close(self):
        self.closed = True

    def wait(self):
        while self.arena is None and not self.closed:
            self.window.update()
            time.sleep(POLL_S)

    def start(self, settings):
        config.save(settings, settings_path())
        try:
            self.arena, self.watcher = build(self.window, settings)
        except UNUSABLE as error:
            self.menu.lift()
            self.menu.fail(str(error).splitlines()[0])
            return
        self.settings = settings
        self.menu.destroy()


def build(window, settings):
    """The arena of the settings, and the Watcher of it unless it runs headless."""
    if settings.watch:
        watcher = Watcher(window, settings)
        return watcher.a, watcher
    with Loading(window, first=True):
        cuda_backend.configure(settings.cpu)
        return config.build(settings)[0], None


def choose(venues, cpu=False, headless=False):
    """(settings, arena, watcher) as chosen in the launch menu, or None when it was closed.
    Without a window afterwards, watcher is None."""
    settings = last(venues)
    settings.cpu |= cpu
    settings.watch &= not headless
    choosing = Choosing(window_or_exit('--menu'), settings, venues)
    choosing.wait()
    if choosing.watcher is None:
        choosing.window.destroy()
    if choosing.arena is None:
        return None
    return choosing.settings, choosing.arena, choosing.watcher


def repeat(venues, cpu=False, headless=False):
    """choose(), with what was chosen last and without the menu."""
    settings = last(venues)
    settings.cpu |= cpu
    settings.watch &= not headless
    if settings.watch:
        return settings, *build(window_or_exit('The window'), settings)
    cuda_backend.configure(settings.cpu)
    return settings, config.build(settings)[0], None


def window_or_exit(what):
    try:
        return open_window()
    except tk.TclError as error:
        raise SystemExit(
            f'lunasim bridge: {what} needs a desktop ({error}). Without one, `--last --headless` '
            "runs the menu's last choice, and --layout and --seed name an arena."
        ) from None
