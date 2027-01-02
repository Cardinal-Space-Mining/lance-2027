"""Interactive local simulator: drive LANCE by hand in the same Arena the
recorder and the ROS bridge run. Without scene options it opens the launch
menu; with any, or --last, it starts driving at once."""

import argparse
import dataclasses
import os
import sys
import time
import tkinter as tk
from pathlib import Path

import numpy as np
from PIL import Image

from ..gpu import cuda_backend
from ..robot import robot_cad
from ..robot.drawing import enlarge
from ..sensors import arena_cameras
from ..sensors.observer import observe, preset
from ..sensors.scene import CAM, CR, Scene, reported, scan
from ..terrain import layout
from . import gamepad, hud, monitor, stats
from . import settings as config
from .assist import Assist
from .controls import CONTINUOUS_KEYS, DRIVE_KEYS, MOTION_KEYS, KeyProbe, ManualInput
from .launcher import Launcher
from .loading import Loading
from .navigation import Orbit, pick, project
from .pacing import (
    CPU_FRAME_BUDGET_S,
    FRAME_BUDGET_S,
    LAST_RESORT_SCALE,
    LEVELS,
    MIN_SCALE,
    STEP_S,
    Fidelity,
    RenderScale,
    SimRate,
    StepClock,
)
from .panel import WIDTH as PANEL_WIDTH
from .panel import Panel, picture, put
from .sound.cues import Listener
from .sound.player import Sound
from .theme import BG, GOLD, INK, MUTED, PANEL, RED, TEAL, Button, Menu, text

MAX_RENDER_WIDTH = 2560  # widest the CUDA preview renders; wider canvases upscale
CPU_MOVING_WIDTH = 800  # widest a moving CPU view renders (RenderScale's share of it)
STILL_WIDTH = 960  # and a still one
CAMERA_ASPECT = 16 / 9  # of the arena's and the robot's cameras
ROBOT_CAMERA_FOV_DEG = 90.0
NUMBERS_S = 0.1  # the panel's numbers and map change this often
MESSAGE_S = 2.5
# Settings of the window that a scene on the command line leaves as they were.
KEPT = ('view', 'resolution', 'detail', 'panel', 'volume', 'cloud')
# The views before the arena's own cameras. 'camera:NAME' is one of those.
VIEWS = (('chase', 'Chase', '1'), ('overhead', 'Overhead', '2'), ('robot', 'Robot', '3'),
         ('arena', 'Whole arena', '4'))  # fmt: skip


def view_choices(cameras):
    """(view, title) of every view, the arena's cameras last."""
    choices = [(name, title) for name, title, _ in VIEWS]
    return choices + [(f'camera:{c.name}', c.label) for c in cameras]


class Simulator:
    # Set by render: whether the last frame was a moving view, which the next
    # tick feeds to RenderScale and Fidelity.
    moving_frame = False
    adapted_mode = None  # the view mode Fidelity last judged
    menu = None  # the launch menu while it is open
    settings_path = None  # where its settings are remembered; None is live.json
    drives = True  # whether this window runs the simulation, or only shows it
    help_keys = hud.KEYS
    camera = None  # the arena camera in use
    run = panel = pad = None
    sound = Sound(0)  # until there is a scene to hear
    loud = config.DEFAULT_VOLUME  # what Y turns the sound back on to
    drag = None
    message, message_until = '', 0.0
    help_shown = False
    rendered = (0, 0)
    fps = 0.0

    def __init__(self, window, settings):
        self.win = window
        self.settings = settings
        window.title('LunaSIM  /  LANCE')
        window.configure(bg=BG)
        self.controls = ManualInput()
        self.probe = KeyProbe()
        self.pad = gamepad.Gamepad()
        self.sound = Sound(settings.volume)
        self.pivot_shown = 0.0
        self.keys = self.controls.held
        self.releases = {}
        self.expanded = False
        self.camera_time = time.monotonic()
        self.numbers_time = 0.0
        self.refine = 0.0
        self.manual = False
        self.mode, self.view = 'Orbit', settings.view
        self.span = 3.0
        self.drawn = 0
        self.has_cad = robot_cad.model() is not None
        self.build_widgets()
        try:
            self.load(settings)
        except BaseException:
            # Back to the menu, which can try again with a window of its own.
            self.page.destroy()
            self.full.destroy()
            raise
        window.bind('<KeyPress>', self.keydown)
        window.bind('<KeyRelease>', self.keyup)
        window.bind('<FocusOut>', lambda e: window.after_idle(self.focus_lost))
        window.after(100, window.focus_set)
        window.after(20, self.tick)

    # --- The window -----------------------------------------------------------

    def build_widgets(self):
        self.page = tk.Frame(self.win, bg=BG)
        self.page.pack(fill='both', expand=True)
        bar = tk.Frame(self.page, bg=PANEL)
        bar.pack(side='top', fill='x')
        if self.drives:
            menu = Button(bar, '☰  Menu', self.open_menu, pady=7)
            menu.pack(side='left', padx=(10, 14), pady=6)
        self.view_buttons = {}
        for name, title, key in VIEWS:
            button = Button(bar, f'{title}  {key}', lambda name=name: self.look(name), pady=7)
            button.pack(side='left', padx=1, pady=6)
            self.view_buttons[name] = button
        self.camera_menu = Menu(bar, 'Arena cameras  V', self.camera_items)
        self.camera_menu.config(pady=7)
        self.camera_menu.pack(side='left', padx=1)
        self.panel_button = Button(bar, 'Stats', self.toggle_panel, pady=7)
        self.panel_button.pack(side='right', padx=(1, 10))
        if self.drives:
            Button(bar, 'Restart  R', self.restart, pady=7).pack(side='right', padx=1)
            Button(bar, 'New terrain', self.new_terrain, pady=7).pack(side='right', padx=1)
        Button(bar, 'Keys  F1', self.toggle_help, pady=7).pack(side='right', padx=(1, 14))

        foot = tk.Frame(self.page, bg=BG)
        foot.pack(side='bottom', fill='x')
        self.info = text(foot, '', MUTED, 9)
        self.info.pack(side='left', padx=12, pady=3)

        self.columns = tk.Frame(self.page, bg=BG)
        self.columns.pack(fill='both', expand=True)
        self.main = self.make_view(self.columns)
        self.main.pack(side='left', fill='both', expand=True)
        self.full = self.make_view(self.win)
        self.panel = Panel(self.columns, self.settings, self.set_option)
        if self.settings.panel:
            self.panel.pack(side='right', fill='y', before=self.main)
        self.panel_button.set(self.settings.panel)

    def make_view(self, parent):
        canvas = picture(parent, 10, 10)
        canvas.config(bg=BG)
        canvas.bind('<Configure>', self.resized)
        for button in (1, 2, 3):
            canvas.bind(f'<ButtonPress-{button}>', self.drag_start)
            canvas.bind(f'<B{button}-Motion>', self.drag_move)
            canvas.bind(f'<ButtonRelease-{button}>', self.drag_end)
        canvas.bind('<Double-Button-1>', self.pick_focus)
        canvas.bind('<Double-Button-2>', lambda e: self.follow_robot())
        for kind in ('<MouseWheel>', '<Button-4>', '<Button-5>'):
            canvas.bind(kind, self.wheel)
        return canvas

    def resized(self, _event):
        if hasattr(self, 'render_scale'):
            self.render_scale.forget()
        self.changed_camera()

    @property
    def canvas(self):
        return self.full if self.expanded else self.main

    def expand(self):
        self.camera_menu.close()
        self.expanded = not self.expanded
        self.win.attributes('-fullscreen', self.expanded)
        if self.expanded:
            self.full.place(x=0, y=0, relwidth=1, relheight=1)
            self.full.tk.call('raise', self.full._w)
        else:
            self.full.place_forget()
        self.win.update_idletasks()
        self.drag = None
        self.win.focus_set()
        self.dirty = True
        return 'break'

    def toggle_panel(self):
        self.settings.panel = not self.settings.panel
        self.fidelity.forget()  # the panel changes what a frame costs
        if self.settings.panel:
            self.panel.pack(side='right', fill='y', before=self.main)
        else:
            self.panel.pack_forget()
        self.panel_button.set(self.settings.panel)
        config.save(self.settings, self.settings_path)
        self.changed_camera()

    def toggle_help(self):
        self.help_shown = not self.help_shown
        self.dirty = True

    def say(self, words):
        self.message, self.message_until = words, time.monotonic() + MESSAGE_S
        self.win.after(int(1000 * MESSAGE_S) + 50, self.redraw)
        self.dirty = True

    def redraw(self):
        self.dirty = True

    # --- Scenes and settings --------------------------------------------------

    def load(self, settings):
        """Start settings' scene from the beginning."""
        with Loading(self.win, first=self.run is None):
            cuda_backend.configure(settings.cpu)
            self.a, self.commands = config.build(settings)
        self.settings = settings
        self.run = stats.RunStats(self.a)
        self.listener = Listener(self.a)
        self.sound.set_volume(settings.volume)
        self.frame = 0
        self.span = 3.0
        self.blocked = False
        self.manual = not settings.autoplay
        # The practice clock waits for Space or a drive key.
        self.paused = self.manual and self.a.match is not None
        self.controls.clear()
        self.controls.assist = Assist()
        self.nav = Orbit()
        self.cameras = arena_cameras.cameras(self.a)
        self.drag = self.shown = None
        self.look(self.view)
        self.dirty = True
        self.last_render = time.monotonic()
        self.clock = StepClock(self.last_render)
        self.size_view()
        self.sim_rate = SimRate()
        self.fps = 0.0
        self.panel.follow(settings)

    def size_view(self):
        """Start judging the picture's size and detail afresh."""
        budget = FRAME_BUDGET_S if cuda_backend.current() else CPU_FRAME_BUDGET_S
        self.render_scale = RenderScale(budget, self.settings.fixed_scale)
        self.fidelity = Fidelity(self.settings.pinned_level)

    def restart(self):
        self.load(dataclasses.replace(self.settings, seed=self.a.seed))
        self.win.focus_set()

    def new_terrain(self):
        self.load(dataclasses.replace(self.settings, seed=self.a.seed + 1))
        self.say(f'Seed {self.a.seed}')
        self.win.focus_set()

    def set_option(self, name, value):
        """Change a setting mid-run, from the panel."""
        setattr(self.settings, name, value)
        if name == 'resolution':
            self.size_view()
        elif name == 'volume':
            self.sound.set_volume(value)
        elif name == 'cloud':
            pass  # the next picture shows it
        else:
            config.apply_rules(self.a, self.settings)
            if name == 'timed' and self.a.match and self.a.match.finished:
                self.say('Time is up: restart to drive on')
        config.save(self.settings, self.settings_path)
        self.win.focus_set()
        self.dirty = True

    def toggle_sound(self):
        """Off, or back to how loud it was."""
        volume = self.settings.volume
        self.loud = volume or self.loud
        self.set_option('volume', 0 if volume else self.loud)
        self.panel.follow(self.settings)
        self.say('Sound off' if volume else 'Sound on')

    def open_menu(self):
        if self.menu:
            return 'break'
        self.camera_menu.close()
        if self.expanded:
            self.expand()
        self.controls.clear()
        self.brake()
        self.paused = True
        self.menu = Launcher(
            self.win,
            dataclasses.replace(self.settings, seed=self.a.seed, view=self.view),
            view_choices(self.cameras),
            self.start,
            self.close_menu,
        )
        self.menu.place(x=0, y=0, relwidth=1, relheight=1)
        return 'break'

    def close_menu(self):
        if self.menu:
            self.menu.destroy()
            self.menu = None
        self.win.focus_set()
        self.clock.reset(time.monotonic())
        self.dirty = True

    def start(self, settings):
        """Run what the menu chose."""
        config.save(settings)
        if settings.robot != config.loaded_robot():
            relaunch(settings.robot)
        self.view = settings.view
        try:
            self.load(settings)
        except (SystemExit, RuntimeError, ValueError, KeyError, TypeError) as error:
            self.menu.fail(str(error).splitlines()[0])
            return
        self.close_menu()

    # --- Driving --------------------------------------------------------------

    def brake(self):
        self.a.chassis.speed = self.a.chassis.turn = 0.0

    def pause(self):
        if self.a.match and self.a.match.finished:
            return
        if self.paused and not self.manual and self.frame >= len(self.commands):
            self.restart()
            return
        self.paused = not self.paused
        if self.manual and self.paused:
            self.brake()
        self.dirty = True

    def drive(self):
        if not self.manual:
            self.brake()
            self.clock.reset(time.monotonic() - STEP_S)
        self.manual = True
        self.paused = False

    def command(self):
        if not self.manual:
            return self.commands[self.frame]
        pad = self.pad
        assist = self.controls.assist
        connected = pad is not None and pad.connected
        if (connected and pad.buttons[gamepad.A]) or (
            assist.phase and assist.gamepad and not connected
        ):
            assist.cancel()
            self.brake()
            return 0.0, 0.0, gamepad.Tools(), False
        if assist.phase:
            source = pad if connected and not self.keys & DRIVE_KEYS else self.controls
            return assist.sample(self.a, STEP_S, *source.adjustments())
        if connected and not self.keys & DRIVE_KEYS:
            self.controls.independent = True
            return pad.sample(self.a.chassis)
        return self.controls.sample(self.a.chassis)

    # --- Cameras --------------------------------------------------------------

    def look(self, view):
        """Switch to a view by name (VIEWS, or camera:NAME)."""
        self.camera_menu.close()
        self.camera = None
        self.nav.zoom_goal = None
        self.drag = None
        if view.startswith('camera:'):
            found = [c for c in self.cameras if f'camera:{c.name}' == view]
            if found:
                self.camera = found[0]
                self.camera.follow()
                self.mode = 'Camera'
            else:
                view = 'chase'  # this arena has no such camera
        if view == 'overhead':
            self.mode, self.span = 'Overhead', 3.0
        elif view == 'robot':
            self.mode = 'Robot'
        elif view == 'arena':
            self.mode = 'Orbit'
            canvas = self.canvas
            width, height = max(2, canvas.winfo_width()), max(2, canvas.winfo_height())
            self.nav.arena(width, height, (self.a.width_m, self.a.height_m))
        elif view == 'chase' or self.camera is None:
            view, self.mode = 'chase', 'Orbit'
            self.nav.behind(self.a)
        self.view = view
        for name, button in self.view_buttons.items():
            button.set(name == view)
        self.camera_menu.set(self.camera is not None)
        self.changed_camera()

    def chase_cam(self):
        self.look('chase')

    def next_camera(self):
        """The arena's next camera, or the first from any other view."""
        if not self.cameras:
            self.say('No cameras are known for this arena')
            return
        k = self.cameras.index(self.camera) + 1 if self.camera else 0
        self.look(f'camera:{self.cameras[k % len(self.cameras)].name}')

    def camera_items(self):
        if not self.cameras:
            return [('None known for this arena', lambda: None)]
        return [(c.label, lambda c=c: self.look(f'camera:{c.name}')) for c in self.cameras]

    @property
    def free(self):
        """Whether the view is one that can be moved about the scene."""
        return self.mode in ('Overhead', 'Orbit')

    def take_camera(self):
        """Start moving the view from where the overhead preset has it."""
        if self.mode == 'Overhead':
            self.nav.adopt(self.a, preset(self.a, False, self.span))
            self.mode = 'Orbit'

    def changed_camera(self):
        self.refine = time.monotonic() + 0.22
        self.dirty = True

    def follow_robot(self):
        if self.camera:
            self.camera.follow()
        elif self.free:
            self.take_camera()
            self.nav.follow(self.a)
        self.changed_camera()

    def top_down(self):
        if not self.free:
            return
        self.take_camera()
        self.nav.top_down(self.a)
        self.pivot_shown = time.monotonic() + 0.8
        self.win.after(900, self.changed_camera)
        self.changed_camera()

    def turn_view(self, right_px, down_px=0.0):
        """Orbit, or pan and tilt the arena's PTZ camera, by so many pixels of
        drag."""
        if self.camera:
            self.camera.steer(-0.0025 * right_px, -0.0025 * down_px)
        elif self.free:
            self.take_camera()
            self.nav.rotate(self.a, right_px, down_px)
        self.changed_camera()

    def zoom_view(self, factor, anchor=None, smooth=True):
        if self.camera:
            self.camera.zoom(factor)
        elif self.free:
            self.take_camera()
            if smooth:
                self.nav.request_zoom(factor, anchor)
            else:
                self.nav.zoom(self.a, factor)
        self.changed_camera()

    def move_view(self, delta):
        if self.free:
            self.take_camera()
            self.nav.move(self.a, self.keys, delta)
            self.changed_camera()

    # --- Mouse ----------------------------------------------------------------

    def drag_start(self, event):
        self.win.focus_set()
        if self.camera and not self.camera.follows:
            self.say('A fixed camera. 1 goes back to the chase view')
            return
        # Same as the Rocklabel labeler: left orbits, right/middle (or a
        # modified left) pans.
        action = 'pan' if event.num in (2, 3) or event.state & (1 | 4) else 'orbit'
        self.drag = (event.x, event.y, action)
        event.widget.configure(cursor='fleur' if action == 'pan' else 'exchange')

    def drag_move(self, event):
        if self.drag is None:
            return
        x, y, action = self.drag
        dx, dy = event.x - x, event.y - y
        self.drag = (event.x, event.y, action)
        if action == 'pan' and self.free:
            self.take_camera()
            self.nav.pan(self.a, dx, dy, event.widget.winfo_width())
            self.changed_camera()
        else:
            self.turn_view(dx, dy)

    def drag_end(self, event):
        self.drag = None
        event.widget.configure(cursor='')
        self.changed_camera()

    def point(self, event):
        """The world point under the cursor, in a view that can move to it."""
        if self.shown is None or not self.free:
            return None
        return pick(
            self.shown, event.x, event.y, event.widget.winfo_width(), event.widget.winfo_height()
        )

    def pick_focus(self, event):
        point = self.point(event)
        if point is None:
            return
        self.take_camera()
        self.nav.focus(self.a, point)
        self.pivot_shown = time.monotonic() + 1.2
        self.win.after(1300, self.changed_camera)
        self.changed_camera()

    def wheel(self, event):
        steps = 1 if event.num == 4 else -1 if event.num == 5 else np.clip(event.delta / 120, -4, 4)
        self.zoom_view(0.84**steps, self.point(event))
        return 'break'

    # --- Keyboard -------------------------------------------------------------

    def focus_lost(self):
        if self.win.focus_get() is not None:
            return
        self.controls.clear()
        self.drag = None
        for canvas in (self.main, self.full):
            canvas.configure(cursor='')
        self.clock.reset(time.monotonic())
        if self.manual:
            self.brake()
            self.paused = True
            self.dirty = True

    def keyup(self, event):
        if self.menu:
            return None
        # X11 auto-repeat emits a release/press pair in a single event batch.
        k = event.keysym.lower()
        if k in CONTINUOUS_KEYS:
            # During a pause keep a held drive key latched across synthetic
            # release/press pairs so keyboard repeat cannot resume the sim.
            if self.paused and k in DRIVE_KEYS and self.probe.down({k}, set()):
                return 'break'
            self.controls.release(k)
            return 'break'
        if k not in self.releases:
            self.releases[k] = self.win.after(1, self.finish_release, k)
        return None

    def finish_release(self, k):
        self.releases.pop(k, None)
        self.controls.release(k)

    def keydown(self, event):
        if self.menu:
            # The menu's fields take the keys; Escape goes back to the run.
            if event.keysym == 'Escape':
                self.close_menu()
            return None
        k = event.keysym.lower()
        if k in self.releases:
            self.win.after_cancel(self.releases.pop(k))
        if k in self.keys:
            return 'break'
        if k in CONTINUOUS_KEYS:
            # Discard delayed repeat events, especially after a focus switch.
            if self.win.focus_get() is None or not self.probe.down({k}, {k}):
                return 'break'
        self.controls.press(k)
        self.act(k)
        return 'break'

    def act(self, k):
        """What a key press does besides being held."""
        assist = self.controls.assist
        views = {key: name for name, _, key in VIEWS} | {'home': 'arena', 'f': 'robot'}
        if k in ('9', '0'):
            self.controls.independent = True
            assist.toggle(k == '9')
            self.drive()
        elif k == 'p':
            assist.limit_fill = not assist.limit_fill
            self.say(f'Assisted mining: hopper limit {"on" if assist.limit_fill else "off"}')
        elif k == 'escape':
            self.leave(assist)
        elif k == 'space':
            self.pause()
        elif k in ('tab', 'f11'):
            self.expand()
        elif k == 'f1':
            self.toggle_help()
        elif k in views:
            self.look(views[k])
        elif k == 'y':
            self.toggle_sound()
        elif k == 'l':
            self.set_option('cloud', not self.settings.cloud)
            self.panel.follow(self.settings)
        elif k == 'v':
            self.next_camera()
        elif k in ('equal', 'plus', 'kp_add'):
            self.zoom_view(0.84)
        elif k in ('minus', 'kp_subtract'):
            self.zoom_view(1 / 0.84)
        elif k == 'h':
            self.a.rig.cover = not self.a.rig.cover
            self.dirty = True
        elif k == 'g':
            self.follow_robot()
        elif k == 't':
            self.top_down()
        elif k == 'r':
            self.restart()
        elif k in DRIVE_KEYS and not (self.a.match and self.a.match.finished):
            self.drive()

    def leave(self, assist):
        """Escape: out of whatever is in front, and then to the menu."""
        if self.camera_menu.close():
            return
        if assist.phase:
            assist.cancel()
        elif self.help_shown:
            self.toggle_help()
        elif self.expanded:
            self.expand()
        else:
            self.open_menu()

    # --- Drawing --------------------------------------------------------------

    def state(self):
        """What the robot is doing, in a word or two, and its colour."""
        a, assist = self.a, self.controls.assist
        if a.match and a.match.finished:
            return 'TIME', GOLD
        if self.paused:
            return 'PAUSED', GOLD
        if a.power.out:
            return 'BATTERY DEAD', RED
        if any(m.tripped for m in a.power.shafts):
            return 'THERMAL CUTOFF', RED
        if a.ladder.off_drive:
            return 'CHAIN OFF ITS DRIVE', RED
        if a.ladder.wedged:
            return 'LOOSE SCOOP JAMS THE CHAIN, REVERSE IT', RED
        if a.ladder.load.stalled:
            return 'CHAIN STALL', RED
        if self.blocked:
            return 'CONTACT  ' + str(a.contact).upper(), RED
        if a.match and a.match.warning:
            return a.match.warning, RED
        if self.manual and assist.phase:
            return f'{assist.phase.upper()}   about {assist.collection.liters:.0f} L', TEAL
        if a.rig.lifting:
            return 'LIFTING', TEAL
        if a.rig.spilling:
            return 'LOAD SPILLING OUT', RED
        if a.power.belt_stuck:
            return 'BELT STUCK UNDER THE LOAD', RED
        if a.rig.unloading and a.rig.held_back:
            return 'PILE AT THE LIP, DRIVE ON', GOLD
        if a.rig.unloading:
            return (
                'MINING, BELT ON' if a.cut_depth else 'UNLOADING' if a.hopper else 'EMPTY'
            ), TEAL
        if a.requested_cut and a.rig.chain_speed > 0:
            return ('MINING, FULL' if stats.hopper_full(a) else 'MINING'), TEAL
        if not self.manual:
            return 'SCRIPTED DRIVE', GOLD
        held = ' '.join(sorted(self.keys & DRIVE_KEYS)).upper()
        moving = held or a.chassis.speed or a.chassis.turn
        words = 'DRIVING' if moving else 'READY', held or gamepad.label(self.pad)
        return '  '.join(word for word in words if word), TEAL

    def picture_size(self, w, h, moving):
        """The size the view renders at on a w x h canvas."""
        scale = self.render_scale.scale if moving or self.render_scale.fixed else 1.0
        if cuda_backend.current() and self.has_cad:
            # The CUDA preview renders at the canvas's own size, so it needs no
            # upscaling; a moving view shrinks if drawing runs slow.
            width = min(MAX_RENDER_WIDTH, round(w * scale))
        elif self.render_scale.fixed:
            width = round(w * scale)
        else:
            cap = round(CPU_MOVING_WIDTH * scale) if moving else STILL_WIDTH
            width = min(w, cap, round(cap * 1.78 * w / h))
        width = max(2, width)
        return width, max(1, round(width * h / w))

    def capture(self, width, height, level, moving):
        """The current view's picture and its depth, pose and lens."""
        a = self.a
        gpu = cuda_backend.current()
        # The CUDA preview rasterizes the CAD cheaply, so only the CPU swaps it
        # for the box stand-in.
        cad = self.has_cad and bool(level.cad or gpu)
        options = dict(preview=bool(gpu and cad) or moving, shadows=level.shadows, cad=cad)
        if self.camera:
            return self.camera.capture(a, width, height, **options)
        if self.mode == 'Robot':
            view = a.R @ CR, a.base + a.R @ CAM, ROBOT_CAMERA_FOV_DEG
            return observe(a, width, height, view=view, **options)
        view = self.nav.view(a) if self.mode == 'Orbit' else None
        return observe(a, width, height, span=self.span, view=view, live=True, **options)

    def render(self, previous):
        canvas = self.canvas
        w, h = max(2, canvas.winfo_width()), max(2, canvas.winfo_height())
        moving = not self.paused or self.drag is not None or bool(self.refine)
        # A moving view draws at the Fidelity level; a still one in full.
        level = self.fidelity.level if moving else LEVELS[0]
        self.moving_frame = moving
        self.drawn += 1
        # A camera's picture keeps its own shape, with bars beside it.
        shape = w, h
        if self.camera or self.mode == 'Robot':
            shape = min(w, round(h * CAMERA_ASPECT)), min(h, round(w / CAMERA_ASPECT))
        self.rendered = self.picture_size(*shape, moving)
        self.shown = self.capture(*self.rendered, level, moving)
        picture = self.shown['rgb']
        if self.rendered != shape:  # drawn smaller for speed
            picture = enlarge(picture, *shape)
        sensors = self.settings.panel and not self.expanded and self.panel.shown_sensor == 'lidar'
        sweep = None
        if self.settings.cloud or sensors:
            sweep = self.sweep(previous)
        if self.settings.cloud:
            picture = hud.cloud(np.array(picture), self.shown, sweep, reported(sweep, self.a))
        im = Image.fromarray(picture)
        if shape != (w, h):
            framed = Image.new('RGB', (w, h), BG)
            framed.paste(im, ((w - shape[0]) // 2, (h - shape[1]) // 2))
            im = framed
        self.annotate(im)
        put(canvas, im)
        now = time.monotonic()
        if self.settings.panel and not self.expanded:
            self.update_panel(now, sweep, moving, level)
        self.update_info(now)

    def sweep(self, previous):
        """What the LiDAR sees now, from the pose before the last step."""
        return scan(Scene(self.a), previous, np.random.default_rng(self.frame))

    def annotate(self, im):
        """Everything drawn over the picture."""
        a, now = self.a, time.monotonic()
        if self.mode == 'Orbit' and (self.drag is not None or now < self.pivot_shown):
            hud.pivot(im, project(self.shown, self.nav.pivot_world(a), *im.size))
        if a.match and self.view == 'arena':
            hud.zones(im, self.shown, a.zones)
        detailed = self.expanded or not self.settings.panel
        # The arena's cameras see little but the wall below them.
        hud.driving(im, a, self.run, *self.state(), detailed, low=self.camera is not None)
        if self.camera:
            hud.camera_name(im, self.camera.label)
        if self.help_shown:
            hud.table(im, 'Keys', self.help_keys, 470)
        elif a.match and a.match.finished:
            hud.table(im, 'Time', stats.summary(a, self.run), 420, 'R  start over      Esc  menu')
        elif now < self.message_until:
            hud.message(im, self.message)
        elif self.paused and self.menu is None:
            hud.message(im, 'Space or a drive key to go', INK)

    def update_panel(self, now, sweep, moving, level):
        if not moving or now - self.numbers_time >= NUMBERS_S:
            self.numbers_time = now
            self.panel.update_numbers(stats.sections(self.a, self.run))
            self.panel.update_map(self.a)
        if not moving or self.drawn % level.sensors_every == 0:
            self.panel.update_sensor(self.a, sweep, self.frame)

    def update_info(self, now):
        speed = None if self.paused else self.sim_rate.rate()
        interval, self.last_render = now - self.last_render, now
        if 0 < interval < 3:
            self.fps = 0.8 * self.fps + 0.2 / interval if self.fps else 1 / interval
        level = self.fidelity.level
        width, height = self.rendered
        parts = [
            'CPU' if cuda_backend.current() is None else 'GPU',
            f'{width} × {height}',
            f'{self.fps:.0f} frames/s',
            '' if speed is None else f'time runs at {speed:.2f}×',
            '' if level is LEVELS[0] else f'detail {level.name}',
            f'seed {self.a.seed}',
            '' if self.a.power.thermal_cutoff else 'no thermal cutoff',
        ]
        self.info.config(text='    '.join(part for part in parts if part))

    def adapt(self, draw_s):
        """Size and detail for the next moving frame, from what drawing this
        one took."""
        if self.mode != self.adapted_mode:
            # Another view costs differently: judge both again.
            self.adapted_mode = self.mode
            self.render_scale.forget()
            self.fidelity.forget()
        # Below the usual smallest size only once no detail is left to cut.
        size, cheapest = self.render_scale, self.fidelity.cheapest
        size.min_scale = LAST_RESORT_SCALE if cheapest else MIN_SCALE
        size.update(draw_s)
        self.fidelity.update(draw_s, size.budget_s, size.smallest, size.largest)

    # --- The loop -------------------------------------------------------------

    def tick(self):
        now = time.monotonic()
        if self.menu:
            self.sound.quiet()
            self.camera_time = now
            self.clock.reset(now)
            self.win.after(50, self.tick)
            return
        self.take_turn(now)
        self.win.after(5 if not self.paused or self.refine else 20, self.tick)

    def take_turn(self, now):
        """Take the input, step what is owed and draw what changed."""
        if self.win.focus_get() is not None:
            self.controls.sync(self.probe, self.manual and not self.paused)
        elif self.keys & CONTINUOUS_KEYS:
            self.focus_lost()
        delta = min(0.1, now - self.camera_time)
        self.camera_time = now
        gamepad.apply(self, self.pad, delta)
        if self.mode == 'Orbit' and self.nav.advance_zoom(self.a, delta):
            self.changed_camera()
        if self.keys & MOTION_KEYS:
            self.move_view(delta)
        if self.camera and self.camera.track(self.a, delta):
            self.dirty = True
        if self.refine and now >= self.refine and self.drag is None:
            self.refine = 0.0
            self.dirty = True
        previous = self.advance(now)
        if self.dirty:
            started = time.perf_counter()
            self.dirty = False
            self.render(previous)
            if self.moving_frame:
                self.adapt(time.perf_counter() - started)

    def advance(self, now):
        """The physics steps owed since the last tick, with the input just
        sampled: 20 Hz of wall time however long drawing takes
        (pacing.StepClock bounds the catch-up after a stall). Returns the pose
        before the last one, for the LiDAR's motion."""
        previous = self.a.R, self.a.base
        if self.paused:
            self.sound.quiet()
            self.clock.reset(now)
            self.sim_rate.clear()
            return previous
        steps = self.clock.steps(now)
        self.sim_rate.add(now, self.frame * STEP_S)
        for _ in range(steps):
            if not self.manual and self.frame >= len(self.commands):
                break
            previous = self.a.R, self.a.base
            self.blocked = self.a.step(*self.command())
            self.controls.assist.collection.observe(self.a)
            if self.run:
                self.run.observe(self.a, STEP_S)
                self.sound.hear(*self.listener.observe(self.a, STEP_S, self.blocked))
            self.frame += 1
            self.dirty = True
            if self.a.match and self.a.match.finished:
                self.paused = True
                break
        if not self.manual and self.frame >= len(self.commands):
            self.paused = self.dirty = True
        return previous


# --- Starting -----------------------------------------------------------------


def relaunch(robot):
    """Start over with another robot profile: its parameters are read once, at
    import. The settings were just saved."""
    os.execv(sys.executable, [sys.executable, '-m', 'lunasim', '--robot', robot, 'live', '--last'])


def parse(argv):
    parser = argparse.ArgumentParser(prog='lunasim live', description=__doc__)
    parser.add_argument(
        '--last', action='store_true', help="start with the last session's settings"
    )
    parser.add_argument(
        '--scene',
        choices=config.PLANS,
        help='start this test scene, without the menu (it has a bed of its own: not with --layout)',
    )
    parser.add_argument('--cpu', action='store_true', help='do not use CUDA')
    parser.add_argument(
        '--autoplay',
        action='store_true',
        help="run the scene's scripted drive instead of manual control",
    )
    parser.add_argument('--plan', type=Path, help='play a JSON belt plan, including a KSC event')
    parser.add_argument('--seed', type=int, help="terrain seed (default: the scene's)")
    parser.add_argument('--untimed', action='store_true', help='no match clock')
    parser.add_argument('--no-thermal-cutoff', action='store_true', help='hot motors never cut out')
    parser.add_argument('--view', help='chase, overhead, robot, arena, or an arena camera')
    parser.add_argument(
        '--resolution',
        choices=config.RESOLUTIONS,
        help='percent of the window the view always draws at; auto shrinks a moving view '
        'when drawing it is slow',
    )
    parser.add_argument(
        '--fidelity',
        choices=config.DETAILS,
        help='detail of the moving view: auto cuts it when frames run slow, a level holds it',
    )
    parser.add_argument('--volume', type=int, choices=config.VOLUMES, help='percent; 0 is no sound')
    layout.add_arguments(parser)
    layout.add_lidar_errors(parser)
    args = parser.parse_args(argv)
    options = layout.start_options(args, parser)
    if (args.scene or args.plan) and args.layout:
        parser.error('--scene and --plan have beds of their own: leave out --layout')
    if args.autoplay and args.layout:
        parser.error('--autoplay follows the script of a scene with a bed of its own')
    if options['overrides'] and (
        args.autoplay or args.scene or args.plan or args.layout in config.BED_LABELS
    ):
        parser.error('--set and --cases change a random arena: use --layout ksc, for example')
    return args, options


def chosen(args, options):
    """The settings to begin with, and whether to start without the menu."""
    saved = config.load()
    robot = config.loaded_robot() if config.setting('ROBOT') else saved.robot
    window = dict(robot=robot, cpu=args.cpu or saved.cpu)
    if args.resolution:
        window['resolution'] = args.resolution
    if args.fidelity:
        window['detail'] = args.fidelity
    if args.volume is not None:
        window['volume'] = args.volume
    if args.view:
        named = args.view in [name for name, _, _ in VIEWS]
        window['view'] = args.view if named or ':' in args.view else f'camera:{args.view}'
    changes = dict(options['overrides'])
    scene = dict(cases=changes.pop('cases', []), layout_set=changes, seed=args.seed)
    if options['layout']:
        scene |= config.mode_of(options['layout'])
    if args.scene or args.plan or args.autoplay:
        scene |= dict(mode=config.TEST, scene=args.scene or config.MATCH)
    if args.plan:
        scene |= dict(scene=config.OWN_PLAN, plan_file=str(args.plan.resolve()))
    if options['start'] is not None:
        x, y, *yaw = options['start']
        scene['start'], scene['heading_deg'] = [x, y], float(np.degrees(yaw[0])) if yaw else None
    if options['heading_deg'] is not None:
        scene['heading_deg'] = options['heading_deg']
    if options['tracks']:
        scene['tracks'] = options['tracks']
    if options['stones']:
        scene['stones'] = options['stones']
    if options['boards_placed']:
        scene['boards'] = options['boards_placed']
    if options['lidar_errors']:
        scene['lidar_errors'] = options['lidar_errors']
    if options['battery']:
        scene['battery'] = config.battery_choice(options['battery'])
    asked = args.untimed or args.no_thermal_cutoff
    if not asked and not any(value for value in scene.values()) and args.seed is None:
        return dataclasses.replace(saved, **window), args.last
    # Scene options describe the whole scene: nothing of the last one stays.
    view = {name: getattr(saved, name) for name in KEPT}
    return config.Settings(
        **{**view, **window},
        **scene,
        autoplay=args.autoplay or args.plan is not None,
        timed=not args.untimed,
        thermal_cutoff=not args.no_thermal_cutoff,
    ).cleaned(), True


def main(argv=None):
    args, options = parse(argv)
    settings, straight_in = chosen(args, options)
    if straight_in and settings.robot != config.loaded_robot():
        relaunch(settings.robot)
    try:
        window = open_window()
    except tk.TclError as exc:
        raise SystemExit(
            f'lunasim live needs a desktop ({exc}). Open a terminal on the graphical '
            'desktop, or record headless with `lunasim run <output> --cpu`.'
        ) from None
    if straight_in:
        begin(window, settings)
    else:
        welcome(window, settings)
    window.mainloop()


def open_window():
    """An empty window over most of the monitor."""
    window = tk.Tk()
    window.title('LunaSIM')
    window.configure(bg=BG)
    x, y, width, height = monitor.current(window)
    across, down = int(width * 0.94), max(550, height - 120)
    window.geometry(f'{across}x{down}+{x + (width - across) // 2}+{y + 40}')
    window.minsize(min(PANEL_WIDTH + 720, width), min(580, height))
    return window


def welcome(window, settings):
    """The launch menu on its own, before there is anything to drive."""
    known = arena_cameras.known()

    def start(chosen_settings):
        config.save(chosen_settings)
        if chosen_settings.robot != config.loaded_robot():
            relaunch(chosen_settings.robot)
        try:
            begin(window, chosen_settings, menu)
        except (SystemExit, RuntimeError, ValueError, KeyError, TypeError) as error:
            menu.lift()
            menu.fail(str(error).splitlines()[0])

    menu = Launcher(window, settings, view_choices(known), start)
    menu.place(x=0, y=0, relwidth=1, relheight=1)


def begin(window, settings, menu=None):
    """Build the scene and drive it."""
    Simulator(window, settings)
    if menu:
        menu.destroy()


if __name__ == '__main__':
    main()
