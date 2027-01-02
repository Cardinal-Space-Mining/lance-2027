"""What the live window simulates and how: chosen in the launch menu or on the
command line, remembered between sessions in ~/.config/lunasim/live.json.
"""

import dataclasses
import json
import math
import os
from dataclasses import dataclass, field
from pathlib import Path

from .. import SCENARIO_DIR
from ..environment import setting
from ..parameters import ROBOTS_DIR
from ..sensors import lidar_errors as errors
from ..sim import boards as reflectors
from ..sim import stones as hidden
from ..sim.arena import Arena
from ..sim.battery import STEADY
from ..sim.clogging import CLEAN, CONDITIONS, KSC, ONE_SLACK
from ..terrain import bed as beds
from ..terrain import cases
from ..terrain import settings as layouts
from .pacing import LEVELS

# What a session runs. Each mode has settings of its own, which the others don't use.
ARENA, BED, TEST = MODES = ('arena', 'bed', 'test')
MODE_LABELS = {
    ARENA: ('Random arena', 'Obstacles, trenches and slopes drawn from a seed'),
    BED: ('KSC 2026 bed', 'The ground LANCE-2 met in its competition runs'),
    TEST: ('Test scene', 'Small hand-made beds, and drives to watch'),
}
# Scenarios: (plan, its default seed). The practice match is the one that random arenas
# and KSC's beds are driven in.
MATCH = 'KSC'
PLANS = {
    MATCH: ('ksc27.json', 7),
    'Cross': ('crossing.json', 11),
    'Dig': ('cycle.json', 7),
    'Dump': ('return.json', 19),
    'Rocks': ('survey.json', 34),
}
OWN_PLAN = 'Trace'  # the scene of a plan file (--plan)
SCENE_LABELS = {
    MATCH: 'Practice bed, KSC size',
    'Cross': 'Crossing craters',
    'Dig': 'Digging',
    'Dump': 'Offloading a full hopper',
    'Rocks': 'Rocks to drive between',
    OWN_PLAN: 'A plan file',
}
VENUE_LABELS = {'ksc': 'KSC', 'ucf_left': 'UCF, left half', 'ucf_right': 'UCF, right half'}
VENUE_LABELS |= {name: name for name in layouts.names() if name not in VENUE_LABELS}
BED_LABELS = {name: beds.label(name) for name in beds.names()}
# How a random arena may differ from the usual: for each choice its title and what it
# changes of the layout (terrain/terrain_layouts.json).
USUAL = 'usual'
TERRAIN = {
    'rocks': {
        USUAL: ('As at KSC, 10 to 22 cm high', {}),
        'low': ('Low, 10 to 15 cm', dict(rocks=dict(height=[0.10, 0.15]))),
        'tall': ('Tall, 20 to 35 cm', dict(rocks=dict(height=[0.20, 0.35]))),
    },
    'craters': {
        USUAL: ('As at KSC, 40 to 85 cm wide', {}),
        'guidebook': (
            'By the 2027 guidebook, 40 to 50 cm',
            dict(craters=dict(diameter=[0.4, 0.5])),
        ),
    },
    'relief': {
        USUAL: ('Gently rolling', {}),
        'flat': ('Flat', dict(surface=dict(amplitude=0.0))),
        'hilly': ('Hilly', dict(surface=dict(amplitude=0.09))),
    },
    'patches': {
        USUAL: ('Three where robots dig', {}),
        'none': ('None', dict(loose_patches=dict(count=0))),
        'many': (
            'Eight, all over',
            dict(loose_patches=dict(count=8, zones=['excavation', 'obstacle'])),
        ),
    },
}
# The hard cases of a random arena: none, some the seed picks, or a list of names.
CASES_LABELS = {
    cases.NONE: 'None, an ordinary arena',
    cases.MIXED: 'One to three, picked by the seed',
    'own': 'The ones picked below',
}
# How much loose soil covers the whole bed, in cm; None is as the driver rated KSC's.
LOOSE_LABELS = {
    None: 'As felt at KSC, patchy',
    0.0: 'None, packed hard',
    2.0: '2 cm everywhere',
    5.0: '5 cm everywhere',
    10.0: '10 cm everywhere',
}
TRACK_LABELS = {CLEAN: 'Clean', KSC: 'As at KSC', ONE_SLACK: 'One left slack'}
STONE_LABELS = {hidden.NONE: 'None', hidden.KSC: 'As at KSC', hidden.HARMLESS: 'Break nothing'}
BOARD_LABELS = {
    reflectors.EXACT: 'Exactly',
    reflectors.KSC: 'As at KSC',
    reflectors.CARELESS: 'Carelessly',
}
LIDAR_LABELS = {
    errors.NONE: 'None',
    errors.KSC: 'As at KSC',
    errors.HEAVY: 'Worse, also while trenching',
}
# Percent of its charge the battery starts with.
BATTERY_LABELS = {
    STEADY: 'Never drains',
    100: 'Full',
    75: '75%',
    50: '50%',
    25: '25%',
    10: 'Nearly empty',
}
AUTO = 'auto'
RESOLUTIONS = (AUTO, '100', '75', '50')  # percent of the view's own size
DETAILS = (AUTO, *(level.name for level in LEVELS))
VOLUMES = {0: 'Off', 30: 'Low', 60: 'Medium', 100: 'Full'}  # percent
DEFAULT_VOLUME = 60
DEFAULT_ROBOT = 'lance2'
SCENE_LOAD_KG = {'Dump': 38.0}  # what the menu puts in the hopper to begin with
DEFAULT_MINUTES = 15.0
MAX_LOOSE_CM = 25.0
MAX_LOAD_KG = 60.0


def robots():
    """The robot profiles in lunasim/robots/."""
    return sorted(path.stem for path in ROBOTS_DIR.glob('*.json'))


def loaded_robot():
    """The profile this process read its parameters from."""
    return setting('ROBOT') or DEFAULT_ROBOT


def battery_choice(charge):
    """The label nearest a battery as Arena.from_plan takes it."""
    if charge == STEADY:
        return STEADY
    return min((c for c in BATTERY_LABELS if c != STEADY), key=lambda c: abs(c - 100 * charge))


@dataclass
class Settings:
    mode: str = ARENA
    # --- A random arena ---
    venue: str = 'ksc'
    terrain: dict = field(default_factory=dict)  # choices of TERRAIN that aren't the usual
    cases: object = cases.NONE  # NONE, MIXED or a list of names (terrain/cases.py)
    layout_set: dict = field(default_factory=dict)  # further changes, from --set
    # --- One of KSC's beds ---
    bed: str = next(iter(BED_LABELS))
    # --- A test scene ---
    scene: str = MATCH
    plan_file: str = None  # of the scene OWN_PLAN
    autoplay: bool = False  # run its scripted drive
    # --- Any arena ---
    seed: int = None  # None is the scenario's own
    loose_cm: float = None  # loose cover over the whole bed; None is as rated
    stones: str = hidden.KSC  # in the soil (sim/stones.py)
    boards: str = reflectors.EXACT  # how the crew placed them (sim/boards.py)
    # --- The robot ---
    robot: str = field(default_factory=loaded_robot)
    start: list = None  # x, y m in the bed's frame; None is the scene's or layout's
    heading_deg: float = None
    load_kg: float = 0.0  # already in the hopper
    tracks: str = KSC  # how readily soil packs into them (sim/clogging.py)
    battery: object = 100  # one of BATTERY_LABELS
    lidar_errors: str = errors.KSC  # points it sees where nothing is (sensors/lidar_errors.py)
    # --- The rules ---
    timed: bool = True
    minutes: float = DEFAULT_MINUTES
    thermal_cutoff: bool = True
    # --- The window ---
    view: str = 'chase'
    resolution: str = AUTO
    detail: str = AUTO
    cpu: bool = False
    panel: bool = True
    cloud: bool = False  # the LiDAR's points over the view
    volume: int = DEFAULT_VOLUME  # of the robot's sounds, one of VOLUMES
    # --- With the robot code driving (watch.py) ---
    watch: bool = True  # in a window, or headless

    def cleaned(self):
        """These settings with anything unusable (a hand-edited file, a layout
        or robot since removed) put back to its default."""
        fresh = Settings()

        def choice(name, allowed):
            return getattr(self, name) if getattr(self, name) in allowed else getattr(fresh, name)

        def number(name, low, high):
            value = getattr(self, name)
            usable = isinstance(value, (int, float)) and not isinstance(value, bool)
            if not usable or not math.isfinite(value):
                return getattr(fresh, name)
            return min(high, max(low, value))

        mode = choice('mode', MODES)
        scene = choice('scene', SCENE_LABELS)
        plan_file = self.plan_file if isinstance(self.plan_file, str) else None
        if scene == OWN_PLAN and not plan_file:
            scene = fresh.scene
        terrain = self.terrain if isinstance(self.terrain, dict) else {}
        # A scripted drive knows one start.
        watched = mode == TEST and bool(self.autoplay)
        start = None if watched else self.start
        heading_deg = None if watched else self.heading_deg
        if not (
            isinstance(start, (list, tuple))
            and len(start) == 2
            and all(isinstance(v, (int, float)) and math.isfinite(v) for v in start)
        ):
            start = None
        return dataclasses.replace(
            self,
            mode=mode,
            venue=choice('venue', tuple(VENUE_LABELS)),
            terrain={
                name: picked
                for name, picked in terrain.items()
                if picked != USUAL and picked in TERRAIN.get(name, ())
            },
            cases=known_cases(self.cases),
            layout_set=self.layout_set if isinstance(self.layout_set, dict) else {},
            bed=choice('bed', tuple(BED_LABELS)),
            scene=scene,
            plan_file=plan_file,
            autoplay=watched,
            seed=self.seed if isinstance(self.seed, int) and self.seed >= 0 else None,
            loose_cm=None if self.loose_cm is None else number('loose_cm', 0.0, MAX_LOOSE_CM),
            robot=self.robot if isinstance(self.robot, str) and self.robot else fresh.robot,
            start=start,
            heading_deg=None if heading_deg is None else number('heading_deg', -360.0, 360.0),
            load_kg=number('load_kg', 0.0, MAX_LOAD_KG),
            tracks=choice('tracks', CONDITIONS),
            stones=choice('stones', hidden.CONDITIONS),
            boards=choice('boards', reflectors.CONDITIONS),
            battery=choice('battery', tuple(BATTERY_LABELS)),
            lidar_errors=choice('lidar_errors', errors.CONDITIONS),
            minutes=number('minutes', 0.5, 120.0),
            view=self.view if isinstance(self.view, str) else fresh.view,
            resolution=choice('resolution', RESOLUTIONS),
            detail=choice('detail', DETAILS),
            volume=choice('volume', tuple(VOLUMES)),
            **{
                name: bool(getattr(self, name))
                for name in ('timed', 'thermal_cutoff', 'cpu', 'panel', 'cloud', 'watch')
            },
        )

    @property
    def layout(self):
        """The layout or bed as Arena.from_plan takes it."""
        return {ARENA: self.venue, BED: self.bed, TEST: None}[self.mode]

    @property
    def overrides(self):
        """What a random arena changes of its layout."""
        if self.mode != ARENA:
            return {}
        changes = {}
        for name, picked in self.terrain.items():
            changes = layouts.deep_merge(changes, TERRAIN[name][picked][1])
        changes = layouts.deep_merge(changes, self.layout_set)
        return changes if self.cases == cases.NONE else dict(changes, cases=self.cases)

    @property
    def scenario(self):
        """The path of the plan that runs, and its default seed."""
        scene = self.scene if self.mode == TEST else MATCH
        if scene == OWN_PLAN:
            return plan_file(self.plan_file)
        name, seed = PLANS[scene]
        return SCENARIO_DIR / name, seed

    @property
    def fixed_scale(self):
        """The share of the view's size it always draws at, or None to adapt."""
        return None if self.resolution == AUTO else int(self.resolution) / 100

    @property
    def pinned_level(self):
        """The index into LEVELS to hold the view's detail at, or None to adapt."""
        return None if self.detail == AUTO else DETAILS.index(self.detail) - 1

    @property
    def duration_s(self):
        return 60 * self.minutes if self.timed else math.inf


def modes(venues=None):
    """What can run in these venues, None for any: the beds and the test scenes are KSC's."""
    return MODES if venues is None or 'ksc' in venues else (ARENA,)


def for_robot_code(settings, venues):
    """Settings with only what robot code that is set up for these venues can drive in."""
    return dataclasses.replace(
        settings,
        mode=settings.mode if settings.mode in modes(venues) else ARENA,
        venue=settings.venue if settings.venue in venues else venues[0],
        robot=loaded_robot(),
        autoplay=False,
    ).cleaned()


def known_cases(asked):
    """Hard cases without what there is not: NONE, MIXED or a list of names."""
    if asked in (cases.NONE, cases.MIXED):
        return asked
    named = [name for name in cases.CASES if isinstance(asked, (list, tuple)) and name in asked]
    return named or cases.NONE


def plan_file(path):
    """The path of a plan file and the seed of the bed it was made for."""
    path = Path(path)
    return path, 7 if json.loads(path.read_text()).get('competition') else 11


def config_path(name='live.json'):
    folder = os.environ.get('XDG_CONFIG_HOME') or Path.home() / '.config'
    return Path(setting('SETTINGS') or Path(folder) / 'lunasim' / name)


def load(path=None):
    """The settings of the last session, or the defaults."""
    try:
        saved = json.loads((path or config_path()).read_text())
    except (OSError, ValueError):
        return Settings()
    if not isinstance(saved, dict):
        return Settings()
    known = {f.name for f in dataclasses.fields(Settings)}
    if 'mode' not in saved and saved.keys() & {'layout', 'scene'}:  # from before the modes
        saved = {**saved, **mode_of(saved.get('layout'))}
    return Settings(**{k: v for k, v in saved.items() if k in known}).cleaned()


def mode_of(layout):
    """The mode and its setting for a layout by name, a bed's, or None for a scene's own."""
    if layout in VENUE_LABELS:
        return dict(mode=ARENA, venue=layout)
    return dict(mode=BED, bed=layout) if layout in BED_LABELS else dict(mode=TEST)


def save(settings, path=None):
    """Remember settings for the next session; not being able to is no reason
    to stop."""
    path = path or config_path()
    try:
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(dataclasses.asdict(settings), indent=2) + '\n')
    except OSError as error:
        print(f'lunasim: settings not saved ({error})')


# --- Building the scene -------------------------------------------------------


def load_plan(path, seed, loose_m=None, **options):
    """A plan's arena and its scripted commands, one per 50 ms. options are
    Arena.from_plan's."""
    plan = json.loads(path.read_text())
    if loose_m is not None:
        plan['loose_m'] = loose_m
    commands = [step for seconds, *step in plan['commands'] for _ in range(round(seconds * 20))]
    return Arena.from_plan(seed, plan, **options), commands


def load_scene(name):
    """load_plan for a test scene as it is."""
    path, seed = PLANS[name]
    return load_plan(SCENARIO_DIR / path, seed)


def build(settings):
    """load_plan for the settings, with their rules applied."""
    path, seed = settings.scenario
    arena, commands = load_plan(
        path,
        seed if settings.seed is None else settings.seed,
        None if settings.loose_cm is None else settings.loose_cm / 100,
        layout=settings.layout,
        overrides=settings.overrides,
        start=settings.start,
        heading_deg=settings.heading_deg,
        tracks=settings.tracks,
        stones=settings.stones,
        battery=STEADY if settings.battery == STEADY else settings.battery / 100,
        lidar_errors=settings.lidar_errors,
        boards_placed=settings.boards,
    )
    if settings.load_kg:
        arena.hopper = settings.load_kg
        arena.original_mass = arena.mass()
    apply_rules(arena, settings)
    return arena, commands


def apply_rules(arena, settings):
    """The rules that can change mid-run."""
    arena.power.thermal_cutoff = settings.thermal_cutoff
    if arena.match:
        arena.match.duration = settings.duration_s
