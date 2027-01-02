"""The launch menu, over the window. What to run is chosen first, one of the modes of
settings.py; each shows only the settings it uses. The robot, the rules and the picture
are the same for all."""

import json
import math
import random
import tkinter as tk
from concurrent.futures import ThreadPoolExecutor
from tkinter import filedialog

from ..sim.competition import KSC_ZONES, Zones
from ..terrain import bed as beds
from ..terrain import cases, layout
from . import settings as config
from .settings import ARENA, BED, TEST
from .theme import (
    BG,
    CARD,
    FAINT,
    FAMILY,
    GOLD,
    INK,
    LINE,
    MUTED,
    PANEL,
    RED,
    TEAL,
    Button,
    Choice,
    Dropdown,
    Entry,
    Picks,
    Scrolled,
    Switch,
    Tabs,
    text,
)

PLAN, SMALL_PLAN, MARGIN = (400, 300), (300, 225), 12
NARROW = 1340  # a page less wide has a small plan and no hints
ZONES = (('excavation', 'MINE', TEAL), ('construction', '', '#7ac1ff'), ('start', 'START', GOLD),
         ('berm', 'BERM', RED))  # fmt: skip
ROCK, SPOIL, WAY = '#8d8475', '#a58a5c', '#4f7f79'
TERRAIN_ROWS = (
    ('rocks', 'Rocks'),
    ('craters', 'Craters'),
    ('relief', 'Slopes'),
    ('patches', 'Loose patches'),
)
OWN_CASES = 'own'  # the hard cases picked one by one
TYPING_MS = 250  # without a key before an arena is drawn for a new seed
WAIT_MS = 60  # between looks whether it is ready
MANY_ATTEMPTS = 10  # at an arena, from which the menu says that it takes long
NO_ARENA = 'No arena for this seed\nhas all of these.\n\nTry another seed\nor fewer hard cases.'
DRAWERS = ThreadPoolExecutor(1)  # a hard arena can take seconds to find


class Drawing:
    """An arena being made in the background, until nobody wants it any more."""

    def __init__(self, chosen, seed):
        self.wanted, self.attempt = True, 1
        self.work = DRAWERS.submit(
            layout.generate,
            chosen.venue,
            seed,
            layout.robot_footprint(),
            chosen.overrides,
            self.go_on,
        )

    def go_on(self, attempt):
        self.attempt = attempt
        return self.wanted

    def drop(self):
        """Stop it, so that the next one need not wait for it."""
        self.wanted = False
        self.work.cancel()


class Launcher(tk.Frame):
    """Edits a copy of settings. start(settings) runs it; back(), when given,
    returns to the run in progress. venues, when given, are those that the robot code
    which will drive is set up for. defaults are Settings for the button of that name."""

    def __init__(self, parent, settings, views, start, back=None, venues=None, defaults=None):
        super().__init__(parent, bg=BG)
        self.settings, self.start_run = settings, start
        self.venues, self.defaults = venues, defaults or config.Settings()
        self.position = None if settings.start is None else tuple(settings.start)
        self.drawing = self.waiting = None  # the arena being drawn, and the timer for it
        self.shown = self.last = None  # the arena on the plan, and the one before it
        self.failed = ''  # why there is none
        head = tk.Frame(self, bg=BG)
        head.pack(fill='x', padx=34, pady=(18, 8))
        text(head, 'LUNASIM', GOLD, 20, True).pack(side='left')
        text(head, 'Lunabotics competition simulator', MUTED, 11).pack(side='left', padx=14, pady=6)
        modes = [(mode, *config.MODE_LABELS[mode]) for mode in config.modes(venues)]
        self.mode = Tabs(self, modes, settings.mode, self.new_mode)
        self.mode.pack(fill='x', padx=(34, 24))
        self.build_foot(back)
        page = Scrolled(self)
        page.pack(fill='both', expand=True, padx=(26, 12), pady=(8, 0))
        self.hints, self.narrow, self.plan_size = [], False, PLAN
        self.columns = page.body
        left, right = (tk.Frame(page.body, bg=BG) for _ in range(2))
        for column, frame in enumerate((left, right)):
            frame.grid(row=0, column=column, sticky='new', padx=8)
            page.body.columnconfigure(column, weight=1, uniform='half')
        self.arena_card(self.card(left, 'ARENA'))
        self.start_card(self.card(left, 'START'))
        self.conditions_card(self.card(right, 'SOIL AND SENSORS'))
        self.robot_card(self.card(right, 'ROBOT'))
        self.rules_card(self.card(right, 'RULES'))
        self.window_card(self.card(right, 'PICTURE AND SOUND'), views)
        self.show()
        page.listen()
        self.bind('<Configure>', lambda e: self.fit(e.width))

    def fit(self, width):
        """Lay the page out for a window this wide."""
        if (width < NARROW) == self.narrow:
            return
        self.narrow = width < NARROW
        for hint in self.hints:
            packed(hint, not self.narrow, side='right')
        for column in range(2):
            self.columns.columnconfigure(column, uniform='' if self.narrow else 'half')
        self.plan_size = SMALL_PLAN if self.narrow else PLAN
        self.plan.config(width=self.plan_size[0], height=self.plan_size[1])
        self.show_plan()

    def build_foot(self, back):
        foot = tk.Frame(self, bg=BG)
        foot.pack(side='bottom', fill='x', padx=34, pady=(4, 18))
        self.problem = text(foot, '', RED, 10)
        self.problem.pack(side='left')
        Button(foot, 'Start', self.start, 13, 34, 9, strong=True).pack(side='right')
        if back:
            Button(foot, 'Back to the run', back, 11, 16, 9).pack(side='right', padx=10)
        Button(foot, 'Defaults', self.reset, 11, 16, 9).pack(side='right', padx=10)

    # --- The cards ------------------------------------------------------------

    def card(self, parent, title):
        frame = tk.Frame(parent, bg=CARD, padx=16, pady=10)
        frame.pack(fill='x', pady=6)
        text(frame, title, GOLD, 9, True).pack(anchor='w', pady=(0, 4))
        return frame

    def row(self, parent, name, hint=''):
        frame = tk.Frame(parent, bg=CARD)
        frame.pack(fill='x', pady=2)
        text(frame, name, MUTED, 10, width=13, anchor='w').pack(side='left')
        if hint:
            self.hint(frame, hint)
        return frame

    def hint(self, line, words):
        """A few faint words at the end of a line, left out of a narrow window."""
        label = text(line, words, FAINT, 9)
        label.pack(side='right')
        self.hints.append(label)
        return label

    def dropdown(self, parent, name, labels, command=None, hint=''):
        """A row with a dropdown of labels, a dict of values and titles."""
        picker = Dropdown(self.row(parent, name, hint), labels.items(), None, command)
        picker.pack(side='left')
        return picker

    def arena_card(self, card):
        line = self.row(card, 'Seed')
        self.seed = Entry(line, width=11, command=self.draw_soon)
        self.seed.pack(side='left')
        Button(line, 'Random', self.roll, 9).pack(side='left', padx=6)
        self.seed_hint = self.hint(line, '')
        # What belongs to each mode; show_mode packs one of them.
        self.pages = {mode: tk.Frame(card, bg=CARD) for mode in config.MODES}
        self.random_page(self.pages[ARENA])
        self.bed = self.dropdown(self.pages[BED], 'Run', config.BED_LABELS, self.new_scene)
        self.test_page(self.pages[TEST])

    def random_page(self, page):
        venues = {
            name: label
            for name, label in config.VENUE_LABELS.items()
            if self.venues is None or name in self.venues
        }
        self.venue = self.dropdown(page, 'Venue', venues, self.new_scene)
        self.terrain = {
            name: self.dropdown(
                page,
                title,
                {key: label for key, (label, _) in config.TERRAIN[name].items()},
                self.draw,
            )
            for name, title in TERRAIN_ROWS
        }
        self.hard = self.dropdown(page, 'Hard cases', config.CASES_LABELS, self.new_cases)
        self.picking = tk.Frame(page, bg=CARD)
        named = [(name, name.replace('_', ' ').capitalize()) for name in cases.CASES]
        self.cases = Picks(self.picking, named, self.draw)
        self.cases.pack(anchor='w')
        self.about = text(self.picking, '', FAINT, 9)
        self.about.pack(anchor='w', pady=(2, 0))
        for name, button in self.cases.buttons.items():
            about = cases.CASES[name].about
            button.bind('<Enter>', lambda e, about=about: self.about.config(text=about), add='+')
        # Changes given with --set, which the menu has no field for.
        self.further = tk.Frame(page, bg=CARD)
        self.further_words = text(self.further, '', MUTED, 9)
        self.further_words.pack(side='left')
        Button(self.further, 'Drop', self.drop_further, 9, 8, 2).pack(side='left', padx=8)

    def test_page(self, page):
        self.scene = self.dropdown(page, 'Scene', config.SCENE_LABELS, self.new_scene)
        self.file_row = self.row(page, 'File')
        Button(self.file_row, 'Choose…', self.choose_file, 9).pack(side='left')
        self.file_name = text(self.file_row, '', INK, 9)
        self.file_name.pack(side='left', padx=8)
        self.driver = self.row(page, 'Drive')
        self.autoplay = Choice(
            self.driver,
            [(False, 'Drive it yourself'), (True, 'Watch the scripted drive')],
            False,
            self.watch,
        )
        self.autoplay.pack(side='left')
        packed(self.driver, self.venues is None, fill='x', pady=2)

    def start_card(self, card):
        self.plan = tk.Canvas(card, width=PLAN[0], height=PLAN[1], bg=PANEL, highlightthickness=0)
        self.plan.pack(side='left', anchor='n')  # it stays put when the words beside it grow
        self.plan.bind('<ButtonPress-1>', self.put_robot)
        self.plan.bind('<B1-Motion>', self.aim)
        side = tk.Frame(card, bg=CARD)
        side.pack(side='left', fill='both', padx=(16, 0))
        self.where = text(side, '', INK, 10, justify='left')
        self.where.pack(anchor='w', pady=(0, 6))
        self.placing = tk.Frame(side, bg=CARD)
        line = tk.Frame(self.placing, bg=CARD)
        line.pack(anchor='w')
        text(line, 'Heading', MUTED, 10).pack(side='left')
        self.heading = Entry(line, width=5, command=self.show_plan)
        self.heading.pack(side='left', padx=6)
        text(line, '°', MUTED, 10).pack(side='left')
        Button(self.placing, 'Back to its own start', self.unplace, 9).pack(anchor='w', pady=6)
        words = 'Click the plan to place LANCE,\ndrag to turn it.'
        text(self.placing, words, FAINT, 9, justify='left').pack(anchor='w')
        self.facts = text(side, '', MUTED, 9, justify='left')
        self.facts.pack(anchor='w', side='bottom', pady=(6, 0))

    def conditions_card(self, card):
        self.loose = self.dropdown(
            card, 'Loose soil', config.LOOSE_LABELS, hint='on top of the bed'
        )
        self.stones = self.dropdown(
            card, 'Hidden stones', config.STONE_LABELS, hint='big ones knock scoops loose'
        )
        self.lidar_errors = self.dropdown(
            card, 'False points', config.LIDAR_LABELS, hint='that the LiDAR sees'
        )
        self.boards = self.dropdown(
            card, 'Boards placed', config.BOARD_LABELS, hint='crooked ones tilt the map'
        )

    def robot_card(self, card):
        # The robot code drives the robot that it was started for
        names = config.robots() if self.venues is None else [config.loaded_robot()]
        robots = {name: name.upper() for name in names}
        self.robot = self.dropdown(card, 'Profile', robots, hint='another restarts the program')
        self.load = Entry(self.row(card, 'In the hopper', f'kg, up to {config.MAX_LOAD_KG:.0f}'))
        self.load.pack(side='left')
        self.tracks = self.dropdown(
            card, 'Tracks', config.TRACK_LABELS, hint='soil packs into slack ones'
        )
        self.battery = self.dropdown(
            card, 'Battery', config.BATTERY_LABELS, hint='its charge at the start'
        )

    def rules_card(self, card):
        self.clock = tk.Frame(card, bg=CARD)
        self.timed = Switch(self.clock, 'Match clock', True)
        self.timed.pack(side='left')
        self.minutes = Entry(self.clock, width=5)
        self.minutes.pack(side='left', padx=(18, 6))
        text(self.clock, 'minutes', MUTED, 10).pack(side='left')
        self.hint(self.clock, 'off: drive as long as you like')
        self.last_rule = tk.Frame(card, bg=CARD)
        self.last_rule.pack(fill='x', pady=2)
        self.thermal = Switch(self.last_rule, 'Motor thermal cutoff', True)
        self.thermal.pack(side='left')
        self.hint(self.last_rule, 'off: hot motors never cut out')

    def window_card(self, card, views):
        self.watch = Choice(
            self.row(card, 'Show the run'),
            [(True, 'In a window'), (False, 'Headless')],
            True,
        )
        self.watch.pack(side='left')
        packed(self.watch.master, self.venues is not None, fill='x', pady=2)
        self.view = self.dropdown(card, 'Camera', dict(views))
        self.cloud = Switch(self.row(card, 'LiDAR'), 'Draw its points in the view', False)
        self.cloud.pack(side='left')
        titles = {r: 'Adaptive' if r == config.AUTO else f'{r}%' for r in config.RESOLUTIONS}
        self.resolution = self.dropdown(
            card, 'Resolution', titles, hint='a percentage never changes'
        )
        titles = {d: 'Adaptive' if d == config.AUTO else d.capitalize() for d in config.DETAILS}
        self.detail = self.dropdown(card, 'Detail', titles)
        self.device = self.dropdown(card, 'Compute', {False: 'GPU (CUDA)', True: 'CPU'})
        self.volume = self.dropdown(card, 'Sound', config.VOLUMES)

    # --- Settings in and out --------------------------------------------------

    def show(self):
        s = self.settings
        self.mode.set(s.mode)
        self.seed.write(s.seed)
        self.venue.pick_value(s.venue)
        for name, picker in self.terrain.items():
            picker.pick_value(s.terrain.get(name, config.USUAL))
        picked = isinstance(s.cases, list)
        self.hard.pick_value(OWN_CASES if picked else s.cases)
        self.cases.set(s.cases if picked else [])
        self.layout_set, self.plan_file = s.layout_set, s.plan_file
        self.bed.pick_value(s.bed)
        self.scene.pick_value(s.scene)
        self.autoplay.set(s.autoplay)
        self.loose.pick_value(s.loose_cm)
        self.heading.write(s.heading_deg)
        self.timed.set(s.timed)
        self.minutes.write(s.minutes)
        self.thermal.set(s.thermal_cutoff)
        self.robot.pick_value(s.robot)
        self.load.write(s.load_kg)
        self.tracks.pick_value(s.tracks)
        self.stones.pick_value(s.stones)
        self.boards.pick_value(s.boards)
        self.battery.pick_value(s.battery)
        self.lidar_errors.pick_value(s.lidar_errors)
        self.view.pick_value(s.view)
        self.cloud.set(s.cloud)
        self.resolution.pick_value(s.resolution)
        self.detail.pick_value(s.detail)
        self.device.pick_value(s.cpu)
        self.volume.pick_value(s.volume)
        self.watch.set(s.watch)
        self.position = None if s.start is None else tuple(s.start)
        self.show_mode()
        self.draw()

    def show_mode(self):
        """Only what the chosen mode uses."""
        mode = self.mode.value
        for name, page in self.pages.items():
            packed(page, name == mode, fill='x')
        hints = {
            ARENA: 'another seed, another arena',
            BED: 'draws boot prints and loose soil',
            TEST: "empty: the scene's own",
        }
        self.seed_hint.config(text=hints[mode])
        packed(self.picking, self.hard.value == OWN_CASES, anchor='w', pady=(4, 0))
        packed(self.further, bool(self.layout_set), anchor='w', pady=(6, 0))
        self.further_words.config(text='Also set:  ' + '  '.join(spelled(self.layout_set)))
        packed(self.file_row, self.scene.value == config.OWN_PLAN, fill='x', pady=2)
        name = self.plan_file or 'none yet'
        self.file_name.config(text=name if len(name) < 50 else '…' + name[-48:])
        packed(self.clock, self.is_match(), fill='x', pady=2, before=self.last_rule)
        packed(self.placing, not self.watching, anchor='w')

    def is_match(self):
        """Whether what runs is a match with a clock."""
        try:
            path, _ = self.collected().scenario
            return bool(json.loads(path.read_text()).get('competition'))
        except (OSError, TypeError, ValueError):
            return False

    @property
    def watching(self):
        return self.mode.value == TEST and self.autoplay.value

    def reset(self):
        self.settings = self.defaults
        self.show()

    def collected(self, **numbers):
        """The page as Settings, with the numbers read from its fields."""
        s, picked = self.settings, self.cases.values
        return config.Settings(
            mode=self.mode.value,
            venue=self.venue.value,
            terrain={name: picker.value for name, picker in self.terrain.items()},
            cases=picked if self.hard.value == OWN_CASES else self.hard.value,
            layout_set=self.layout_set,
            bed=self.bed.value,
            scene=self.scene.value,
            plan_file=self.plan_file,
            autoplay=self.watching,
            loose_cm=self.loose.value,
            stones=self.stones.value,
            boards=self.boards.value,
            robot=self.robot.value or s.robot,
            tracks=self.tracks.value,
            battery=self.battery.value,
            lidar_errors=self.lidar_errors.value,
            start=None if self.position is None else list(self.position),
            timed=self.timed.on,
            thermal_cutoff=self.thermal.on,
            view=self.view.value or s.view,
            cloud=self.cloud.on,
            resolution=self.resolution.value,
            detail=self.detail.value,
            cpu=self.device.value,
            volume=self.volume.value,
            panel=s.panel,
            watch=self.watch.value,
            **numbers,
        )

    def read(self):
        """The page as Settings, or None with the first unreadable field marked."""
        fields = (
            ('seed', self.seed, int),
            ('heading_deg', self.heading, float),
            ('minutes', self.minutes, float),
            ('load_kg', self.load, float),
        )
        values = {}
        for name, entry, kind in fields:
            entry.mark(False)
            try:
                values[name] = entry.read(kind)
            except ValueError:
                entry.mark(True)
                self.problem.config(text=f'{entry.get()!r} is not a number')
                return None
        if values['minutes'] is None:
            values['minutes'] = config.DEFAULT_MINUTES
        if self.mode.value == TEST and self.scene.value == config.OWN_PLAN and not self.plan_file:
            self.problem.config(text='Choose a plan file first')
            return None
        return self.collected(**{**values, 'load_kg': values['load_kg'] or 0.0}).cleaned()

    def start(self):
        chosen = self.read()
        if chosen:
            self.problem.config(text='')
            self.start_run(chosen)

    def fail(self, words):
        """Say why the scene could not be built."""
        self.problem.config(text=words)

    # --- What a choice changes ------------------------------------------------

    def new_mode(self, _mode):
        self.show_mode()
        self.new_scene()

    def new_scene(self, _=None):
        """Another bed: the robot goes back to its start, with the load it has there."""
        self.position = None
        self.heading.write(None)
        own = self.scene.value if self.mode.value == TEST else None
        self.load.write(config.SCENE_LOAD_KG.get(own, 0))
        self.show_mode()
        self.draw()

    def new_cases(self, _):
        self.show_mode()
        self.draw()

    def watch(self, _):
        self.unplace()
        self.show_mode()

    def drop_further(self):
        self.layout_set = {}
        self.show_mode()
        self.draw()

    def choose_file(self):
        path = filedialog.askopenfilename(
            parent=self, title='A plan for LunaSIM', filetypes=[('Plans', '*.json')]
        )
        if path:
            self.plan_file = path
            self.new_scene()

    def roll(self):
        self.seed.write(random.randrange(10000))
        self.draw()

    # --- The plan -------------------------------------------------------------

    def draw_soon(self):
        """Once no key has been pressed for a moment."""
        self.wait(TYPING_MS, self.draw)

    def wait(self, milliseconds, then):
        if self.waiting:
            self.after_cancel(self.waiting)
        self.waiting = self.after(milliseconds, then)

    def destroy(self):
        if self.waiting:
            self.after_cancel(self.waiting)
        self.stop_drawing()
        super().destroy()

    def stop_drawing(self):
        if self.drawing:
            self.drawing.drop()
        self.drawing = None

    def draw(self, _=None):
        """Draw the plan of the chosen arena. A random one is made in the background, and
        the last one stays, faint, until it is there."""
        self.stop_drawing()
        self.last = self.shown or self.last
        self.shown, self.failed = None, ''
        self.facts.config(text='')
        self.problem.config(text='')
        chosen = self.collected()
        self.zones, self.bed_m, self.features = KSC_ZONES, (6.88, 5.0), []
        self.fixed_start = None
        if chosen.mode == ARENA:
            venue = config.layouts.load(chosen.venue)
            self.zones, self.bed_m = Zones.of(venue['zones']), tuple(venue['bounds'][2:])
            self.make(chosen)
        elif chosen.mode == BED:
            bed = beds.read(chosen.bed)
            stones = bed['boulders'] + bed['divider']
            self.features = [('rock', s['x'], s['y'], s['length'] / 2) for s in stones]
            self.fixed_start = bed['start']
        else:
            self.read_plan(chosen)
        self.show_plan()

    def read_plan(self, chosen):
        try:
            plan = json.loads(chosen.scenario[0].read_text())
        except (OSError, TypeError, ValueError) as error:
            if self.plan_file:
                self.problem.config(text=f'Not a plan: {error}')
            return
        self.fixed_start = plan.get('start')
        self.features = [
            (kind, x, y, max(0.08, sizes[0] / 2) if kind == 'rock' else sizes[0])
            for kind, x, y, *sizes in plan.get('features') or []
        ]

    def make(self, chosen):
        try:
            seed = self.seed.read(int)
        except ValueError:
            return
        seed = config.PLANS[config.MATCH][1] if seed is None else seed
        self.drawing = Drawing(chosen, seed)
        self.facts.config(text='Drawing the arena…')
        self.wait(WAIT_MS, self.look)

    def look(self):
        """Show the arena once it is made."""
        if self.drawing is None:
            return
        if not self.drawing.work.done():
            if self.drawing.attempt > MANY_ATTEMPTS:
                words = f'Hard to find one with all\nof these: attempt {self.drawing.attempt}…'
                self.facts.config(text=words)
            self.wait(WAIT_MS, self.look)
            return
        made, self.drawing = self.drawing.work, None
        try:
            self.shown = made.result()
        except (RuntimeError, ValueError, KeyError, TypeError) as error:
            self.last, self.failed = None, NO_ARENA
            self.facts.config(text='')
            self.problem.config(text=str(error))
            self.show_plan()
            return
        self.fixed_start = self.shown.spawn
        # The cases picked by hand are lit up on their buttons.
        named = [] if self.hard.value == OWN_CASES else self.shown.cases
        self.facts.config(text='\n'.join(facts(self.shown, named)))
        self.show_plan()

    def show_plan(self):
        self.scale = min(
            (room - 2 * MARGIN) / metres for room, metres in zip(self.plan_size, self.bed_m)
        )
        plan = self.plan
        plan.delete('all')
        ends = *self.pixel(0, 0), *self.pixel(*self.bed_m)
        plan.create_rectangle(*ends, fill='#1f2a33', outline=LINE)
        if self.shown:
            self.draw_made(self.shown)
        elif self.drawing and self.last and self.last.name == self.venue.value:
            self.draw_made(self.last)
            plan.create_rectangle(*ends, fill=PANEL, outline='', stipple='gray50')
        for name, title, color in ZONES:
            x0, y0, x1, y1 = getattr(self.zones, name)
            u, v = self.pixel(x0, y1)
            plan.create_text(u + 5, v + 4, text=title, fill=color, anchor='nw', font=(FAMILY, 8))
            plan.create_rectangle(*self.pixel(x0, y0), *self.pixel(x1, y1), outline=color)
        for kind, x, y, radius in self.features:
            self.circle(x, y, radius, ROCK if kind == 'rock' else '', '' if kind == 'rock' else INK)
        if self.failed:
            middle = self.plan_size[0] / 2, self.plan_size[1] / 2
            font = FAMILY, 10
            plan.create_text(*middle, text=self.failed, fill=RED, justify='center', font=font)
            return
        self.draw_robot()

    def draw_made(self, arena):
        """What stands in a random arena, and the way to the berm."""
        plan = self.plan
        for divot in arena.divots:
            edge = [c for point in divot.outline() for c in self.pixel(*point)]
            plan.create_polygon(edge, fill=PANEL, outline=SPOIL, dash=(3, 2))
        for hump in arena.humps:
            self.circle(hump.x, hump.y, 0.7 * hump.radius, '', SPOIL, dash=(3, 2))
        for trench in arena.trenches:
            half = trench.length / 2, trench.width / 2
            plan.create_polygon(
                self.outline((trench.x, trench.y, trench.yaw), *half), fill=PANEL, outline=SPOIL
            )
        way = [c for point in arena.route for c in self.pixel(*point)]
        if len(way) >= 4:
            plan.create_line(way, fill=WAY, width=2, dash=(5, 4))
        for x0, y0, x1, y1 in arena.config['fixed_obstacles']:
            ends = *self.pixel(x0, y0), *self.pixel(x1, y1)
            plan.create_rectangle(*ends, fill=LINE, outline='')
        for crater in arena.craters:
            self.circle(crater.x, crater.y, crater.diameter / 2, '', INK)
        for rock in arena.rocks:
            self.circle(rock.x, rock.y, rock.radius, ROCK, '')

    def circle(self, x, y, radius, fill, outline, **options):
        u, v = self.pixel(x, y)
        r = radius * self.scale
        self.plan.create_oval(u - r, v - r, u + r, v + r, fill=fill, outline=outline, **options)

    def outline(self, pose, half_length, half_width):
        """The corners of a turned rectangle in the plan."""
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        corners = []
        for u, v in ((1, 1), (-1, 1), (-1, -1), (1, -1)):
            u, v = u * half_length, v * half_width
            corners += self.pixel(x + u * c - v * s, y + u * s + v * c)
        return corners

    def draw_robot(self):
        pose = self.pose()
        if pose is None:
            drawn = 'drawn from the seed' if self.mode.value == ARENA else 'its own'
            self.where.config(text=f'Start: {drawn}')
            return
        x, y, yaw = pose
        placed = 'Placed' if self.position else 'Its own start'
        self.where.config(
            text=f'{placed}\nx {x:.2f} m   y {y:.2f} m\n{math.degrees(yaw) % 360:.0f}°'
        )
        self.plan.create_polygon(self.outline(pose, 0.45, 0.31), fill='', outline=INK, width=2)
        tip = self.pixel(x + 0.62 * math.cos(yaw), y + 0.62 * math.sin(yaw))
        self.plan.create_line(*self.pixel(x, y), *tip, fill=GOLD, width=3, arrow='last')

    def pose(self):
        """Where LANCE will start, or None when only the seed knows."""
        try:
            heading = self.heading.read()
        except ValueError:
            heading = None
        if self.position is not None:
            return *self.position, math.radians(heading or 0.0)
        if self.fixed_start is None or heading is not None and self.mode.value == ARENA:
            return None  # a random arena finds a place that fits the heading
        x, y, *yaw = self.fixed_start
        return x, y, math.radians(heading) if heading is not None else (yaw or [0.0])[0]

    def pixel(self, x, y):
        return MARGIN + x * self.scale, self.plan_size[1] - MARGIN - y * self.scale

    def metres(self, event):
        x = (event.x - MARGIN) / self.scale
        y = (self.plan_size[1] - MARGIN - event.y) / self.scale
        return min(self.bed_m[0], max(0.0, x)), min(self.bed_m[1], max(0.0, y))

    def put_robot(self, event):
        self.focus_set()
        if self.watching:
            return
        pose = self.pose()
        self.position = tuple(round(v, 2) for v in self.metres(event))
        if not self.heading.get().strip():
            self.heading.write(round(math.degrees(pose[2])) % 360 if pose else 0)
        self.show_plan()

    def aim(self, event):
        if self.position is None or self.watching:
            return
        x, y = self.metres(event)
        dx, dy = x - self.position[0], y - self.position[1]
        if math.hypot(dx, dy) > 0.15:
            self.heading.write(round(math.degrees(math.atan2(dy, dx))) % 360)
            self.show_plan()

    def unplace(self):
        self.position = None
        self.heading.write(None)
        self.show_plan()


def packed(widget, shown, **options):
    """Pack a widget or put it away."""
    if shown and not widget.winfo_manager():
        widget.pack(**options)
    elif not shown:
        widget.pack_forget()


def facts(arena, named):
    """How hard a random arena is, in a few words."""
    hard = arena.difficulty
    lines = [
        f'{len(arena.rocks)} rocks, {len(arena.craters)} craters',
        f'narrowest gap {hard["narrowest_m"]:.2f} m',
        f'way to the berm {hard["route_m"]:.1f} m',
        f'steepest on it {hard["steepest_deg"]:.0f}°',
    ]
    return lines + [case.replace('_', ' ') for case in named]


def spelled(overrides, prefix=''):
    """The layout changes as --set takes them: the inverse of parse_overrides."""
    words = []
    for key, value in overrides.items():
        if isinstance(value, dict):
            words += spelled(value, f'{prefix}{key}.')
        else:
            words.append(f'{prefix}{key}=' + json.dumps(value, separators=(',', ':')))
    return words
