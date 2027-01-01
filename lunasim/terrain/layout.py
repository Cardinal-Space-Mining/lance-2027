"""Arena layouts: a venue, its zones and what lies in them, drawn from a seed.

generate() builds an arena that keeps to the guidebook: craters and rocks in their
zones, in the numbers it allows, a way from the start to the berm that the robot fits
through, and a start pose. It began as csm-sim's generator (#7) and is LunaSIM's
own since December 2026 (#48): a seed no longer gives the arena it gives in Gazebo.
The settings are in terrain_layouts.json, the hard cases in cases.py.

The surface detail, the shapes of craters and rocks and the soil are the Arena's
work (lunasim/sim/obstacles.py, relief.py).
"""

import argparse
import json
import math
import random
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from ..parameters import value
from ..sensors.lidar_errors import CONDITIONS as LIDAR_ERRORS
from ..sim.battery import STEADY
from ..sim.boards import CONDITIONS as BOARDS
from ..sim.clogging import CONDITIONS
from ..sim.stones import CONDITIONS as STONES
from . import bed as beds
from . import cases, divider, settings
from .grid import Grid, loose_patches, rolling
from .placing import Placer, circle_hits_rect, draw, emptiness
from .preview import render_preview
from .routes import ROUTE_CELL_M, Footprint, Ground, Routes, simplified

GENERATOR_VERSION = 8  # 7 was csm-sim's: raise it when seeds give other arenas
SURFACE_CELL_M = 0.025
SURFACE_MARGIN_M = 0.15  # of the surface beyond the bed's edges
# Random streams of the surface, the obstacles, the start, the loose soil, the cases and
# the hollows.
SURFACE, OBSTACLES, START, LOOSE, CASES, DIVOTS = 751, 752, 753, 754, 755, 756
MOVES = 80  # of single obstacles, before all are drawn again
UNREACHED = 10.0  # what an unreachable berm counts, next to the other faults
SPAWN_TRIES = 2000


@dataclass
class Layout:
    """One generated arena: the resolved settings, the generator's surface and
    loose soil on its own grid, the obstacles and the spawn pose."""

    name: str
    seed: int
    config: dict
    footprint: Footprint
    grid: Grid
    base: np.ndarray  # the ground before craters, trenches and rocks
    loose: np.ndarray
    craters: list
    rocks: list
    trenches: list
    humps: list
    divots: list
    spawn: tuple  # (x, y, yaw) in the arena frame
    routes: Routes
    route: list  # (x, y) from the spawn to the berm
    difficulty: dict = field(default_factory=dict)
    attempts: int = 1
    moves: int = 0

    @property
    def zones(self):
        return self.config['zones']

    @property
    def bounds(self):
        return self.config['bounds']

    @property
    def cases(self):
        return self.config['cases']


def robot_footprint():
    """The profile's plan footprint for clearance and spawn checks."""
    return Footprint(*value('footprint', 'layout_footprint'))


def venue_name(layout):
    """The LunaSIM venue file (lunasim/arenas/) whose meshes are the layout's
    base world."""
    return venue_of(layout.config)[0]


def venue_of(config):
    """The name and the contents of the venue file for a layout's settings."""
    from ..sim import arena_cad

    for name in arena_cad.names():
        venue = arena_cad.read_venue(name)
        if venue['world'] == config['base_world']:
            return name, venue
    raise SystemExit(f'No venue file in lunasim/arenas/ for {config["base_world"]}')


def configure(name, seed, overrides=None):
    """The layout's settings for a seed: with the row of stones that divides its venue,
    and the cases it is to have with what they change."""
    changes = dict(overrides or {})
    config = settings.load(name, changes)
    picked = cases.chosen(config['cases'], stream(seed, CASES))
    for case in picked:
        # What was asked for by name still counts more than what a case wants.
        own = settings.deep_merge(cases.CASES[case].settings, changes)
        config = settings.deep_merge(config, own)
    config['cases'] = picked
    barrier = venue_of(config)[1].get('barrier_rocks')
    if barrier:
        config['fixed_obstacles'] = [
            *config['fixed_obstacles'],
            divider.rectangle(barrier, seed),
        ]
    return config


def stream(seed, number):
    return np.random.default_rng([*np.atleast_1d(seed), number])


def rise(slope_deg):
    return math.tan(math.radians(slope_deg))


class AbandonedError(Exception):
    """Nobody waits for the arena any more."""


def generate(name, seed, footprint, overrides=None, go_on=None):
    """The layout's arena for seed. Hard cases that are at odds can take hundreds of
    attempts: go_on(attempt) is asked before each, and False gives up (AbandonedError)."""
    seed = int(seed)
    config = configure(name, seed, overrides)
    traversal = config['traversal']

    # --- The ground, nowhere too steep to drive ---
    grid = Grid(config['bounds'], SURFACE_CELL_M, SURFACE_MARGIN_M)
    base = rolling(grid, config, stream(seed, SURFACE))
    route_grid = Grid(config['bounds'], ROUTE_CELL_M)
    steepest = route_grid.slope_deg(grid.sample(base, route_grid.X, route_grid.Y)).max()
    steepest_allowed = traversal['max_slope_deg']
    base *= rise(steepest_allowed) / rise(max(steepest, steepest_allowed))
    divots = cases.dig_divots(config, config['cases'], stream(seed, DIVOTS))
    for divot in divots:
        base -= divot.below(grid.X, grid.Y)
    spawn = sample_spawn(config, footprint, [], stream(seed, START))

    # --- Obstacles, drawn again if moving them about doesn't do ---
    rng = stream(seed, OBSTACLES)
    for attempt in range(1, traversal['max_attempts'] + 1):  # noqa: B007 (it is reported)
        if go_on and not go_on(attempt):
            raise AbandonedError
        trenches = cases.dig_trenches(config, config['cases'], rng)
        closed = np.zeros(route_grid.shape, bool)
        for trench in trenches:
            closed |= trench.covers(route_grid)
        ground = Ground(config, route_grid, footprint, closed)
        placed = arrange(config, ground, trenches, divots, spawn, rng)
        if placed is not None:
            break
    else:
        raise RuntimeError(
            f'no {name} arena for seed {seed} in {attempt} attempts'
            + (f' with {", ".join(config["cases"])}' if config['cases'] else '')
        )
    obstacles, moves = placed
    routes = ground.routes(obstacles)
    points, length, detour = ground.route(routes, spawn)

    # --- What lies on the ground without being in the way ---
    loose = loose_patches(grid, config, stream(seed, LOOSE))
    for trench in trenches:
        base += trench.spoil(grid)
        loose = np.maximum(loose, trench.spoil(grid))
    humps = cases.heap_humps(config, config['cases'], points, rng)
    for hump in humps:
        base += hump.above(grid)
        loose = np.maximum(loose, hump.above(grid))
    steepest = grid.sample(grid.slope_deg(base), *points.T).max()
    difficulty = dict(
        narrowest_m=round(ground.narrowest(routes), 3),
        detour=round(detour, 3),
        route_m=round(length, 3),
        steepest_deg=round(float(steepest), 1),
        lowest_rock_m=round(min(o.exposed for o in obstacles if o.kind == 'rock'), 3),
    )
    return Layout(
        name=name, seed=seed, config=config, footprint=footprint, grid=grid, base=base,
        loose=loose, craters=[o for o in obstacles if o.kind == 'crater'],
        rocks=[o for o in obstacles if o.kind == 'rock'], trenches=trenches, humps=humps,
        divots=divots, spawn=spawn, routes=routes, route=simplified(points, ROUTE_CELL_M),
        difficulty=difficulty, attempts=attempt, moves=moves,
    )  # fmt: skip


def arrange(config, ground, trenches, divots, spawn, rng):
    """Obstacles in places that leave nothing to object to, and how many had to move
    for it; or None if that wasn't found."""
    obstacles = draw(config, rng)
    taken = [circle for trench in trenches for circle in trench.circles()]
    placer = Placer(config, obstacles, taken, rng, divots)
    for name in config['cases']:
        pin = cases.CASES[name].pin
        if pin and not pin(placer, rng):
            return None
    loose = [o for o in obstacles if not o.pinned]
    if not all(placer.put_somewhere(o) for o in rng.permutation(loose)):
        return None
    worst = faults(config, ground, obstacles, spawn)
    for move in range(MOVES + 1):
        if worst == 0:
            return obstacles, move
        if not loose:
            return None
        # Move one, and leave it there unless that makes the arena worse.
        o = loose[rng.integers(len(loose))]
        before = o.x, o.y
        o.x = o.y = math.nan
        found = placer.put_somewhere(o)
        now = faults(config, ground, obstacles, spawn) if found else math.inf
        if now <= worst:
            worst = now
        else:
            o.x, o.y = before
    return None


def faults(config, ground, obstacles, spawn):
    """0 for an arena that will do, more the farther it is from that."""
    traversal, routes = config['traversal'], ground.routes(obstacles)
    least = traversal['min_reachable_fraction']
    found = sum(5 * max(0.0, least - share) for share in routes.open_share.values())
    # The robot may start anywhere in its zone, so all of that must lead to the berm.
    if routes.start_cut_off or not routes.berm_reached:
        return found + 5 * routes.start_cut_off + UNREACHED
    if not config['cases']:
        spread = emptiness(config, ground.grid, obstacles)
        limit = config['spread']['max_empty_ratio']
        found += sum(max(0.0, ratio - limit) for ratio in spread.values())

    def route():
        return ground.route(routes, spawn)

    if traversal['min_detour_ratio'] > 1:
        found += max(0.0, traversal['min_detour_ratio'] - route()[2])
    for name in config['cases']:
        lacks = cases.CASES[name].lacks
        found += lacks(ground, routes, route) if lacks else 0.0
    return found


def sample_spawn(config, footprint, obstacles, rng, yaw=None):
    """A start pose: the robot inside the start zone and clear of obstacles, and with
    room to turn on the spot between the walls. The yaw is random unless given."""
    zone, bounds = config['zones']['start'], config['bounds']
    turn = footprint.turn_radius + config['spawn']['wall_clearance']
    for _ in range(SPAWN_TRIES):
        heading = float(rng.uniform(-math.pi, math.pi)) if yaw is None else yaw
        x, y = float(rng.uniform(zone[0], zone[2])), float(rng.uniform(zone[1], zone[3]))
        if not (
            bounds[0] + turn <= x <= bounds[2] - turn
            and bounds[1] + turn <= y <= bounds[3] - turn
        ):  # fmt: skip
            continue
        if any(circle_hits_rect(x, y, turn, rect) for rect in config['fixed_obstacles']):
            continue
        corners = footprint.corners(x, y, heading)
        if not all(zone[0] <= a <= zone[2] and zone[1] <= b <= zone[3] for a, b in corners):
            continue
        if all(footprint.distance(x, y, heading, o.x, o.y) >= o.radius for o in obstacles):
            return x, y, heading
    raise RuntimeError(f'{config["name"]}: no start pose in the start zone')


def spawn_with_heading(layout, yaw, rng):
    """A start pose with the given yaw. A3.11 needs each of the four headings (LS-09, #9)."""
    obstacles = layout.craters + layout.rocks
    return sample_spawn(layout.config, layout.footprint, obstacles, rng, yaw)


def terrain_record(layout):
    """What terrain.json says of the arena."""
    config, (x, y, yaw) = layout.config, layout.spawn
    return dict(
        generator_version=GENERATOR_VERSION,
        generated_by='LunaSIM (lunasim/terrain/layout.py)',
        layout=layout.name,
        description=config['description'],
        source=config['source'],
        seed=layout.seed,
        cases=config['cases'],
        difficulty=layout.difficulty,
        frame=dict(config['frame'], parent='gz_map', child='map'),
        bounds=config['bounds'],
        zones=config['zones'],
        keepout=config['keepout'],
        fixed_obstacles=config['fixed_obstacles'],
        craters=[c.record() for c in layout.craters],
        rocks=[r.record() for r in layout.rocks],
        trenches=[t.record() for t in layout.trenches],
        humps=[h.record() for h in layout.humps],
        divots=[d.record() for d in layout.divots],
        robot_footprint=layout.footprint.record(),
        spawn=dict(arena=dict(x=x, y=y, yaw_deg=math.degrees(yaw))),
        reachable=layout.routes.open_share,
        route=[[round(a, 3), round(b, 3)] for a, b in layout.route],
        attempts=layout.attempts,
        moves=layout.moves,
        config=config,
    )


def write(layout, folder):
    """terrain.json and preview.png."""
    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=True)
    render_preview(folder / 'preview.png', layout)
    record = terrain_record(layout)
    (folder / 'terrain.json').write_text(json.dumps(record, indent=2) + '\n')
    return record


def parse_overrides(items):
    """`--set KEY=JSON` options as a nested dict: traversal.min_detour_ratio=1.2 gives
    {'traversal': {'min_detour_ratio': 1.2}}."""
    overrides = {}
    for item in items:
        key, _, text = item.partition('=')
        try:
            setting = json.loads(text)
        except json.JSONDecodeError:
            setting = text
        node = overrides
        *parents, last = key.split('.')
        for part in parents:
            node = node.setdefault(part, {})
        node[last] = setting
    return overrides


def layout_changes(args, parser):
    """--set and --cases as one set of changes to a layout's settings."""
    changes = parse_overrides(args.set)
    if args.cases:
        asked = args.cases if args.cases in (cases.MIXED, cases.NONE) else args.cases.split(',')
        try:
            cases.chosen(asked, np.random.default_rng(0))
        except ValueError as error:
            parser.error(str(error))
        changes['cases'] = asked
    return changes


def charge(text):
    """--battery: a share of the full charge, or a supply that never drains."""
    if text == STEADY:
        return STEADY
    percent = float(text)
    if not 0 < percent <= 100:
        raise ValueError(text)
    return percent / 100


def add_arguments(parser, start=True, robot=True):
    """The layout, start and robot options shared by `lunasim layout`, `run`,
    `live` and `bridge`."""
    parser.add_argument(
        '-l',
        '--layout',
        choices=(*settings.names(), *beds.names()) if robot else settings.names(),
        help='an arena drawn from the seed (ksc, ucf_left, ucf_right)'
        + ', or a bed as LANCE-2 met it at KSC (ksc26_run1, ksc26_run2)' * robot,
    )
    parser.add_argument(
        '--set',
        action='append',
        default=[],
        metavar='KEY=JSON',
        help='change a setting of the layout: --set traversal.min_detour_ratio=1.2',
    )
    parser.add_argument(
        '--cases',
        metavar='NAME[,NAME...]',
        help='hard cases the layout is to have: mixed (the seed draws one to three), or any of '
        + ', '.join(cases.CASES),
    )
    if start:
        parser.add_argument(
            '--start', type=float, nargs='+', metavar='X Y [YAW]',
            help="start pose in the arena frame (m, m, rad); default: the layout's spawn, "
            "or the plan's start",
        )  # fmt: skip
    parser.add_argument(
        '--heading', type=float, choices=(0, 90, 180, 270), metavar='{0,90,180,270}',
        help='start heading in degrees; with a layout and no --start, a start position '
        'that fits it is chosen from the seed',
    )  # fmt: skip
    if robot:
        parser.add_argument(
            '--tracks',
            choices=CONDITIONS,
            help='soil packing into the tracks: clean (none), ksc (as LANCE-2 at KSC, different '
            'for each seed) or slack (one track packs three times as often)',
        )
        parser.add_argument(
            '--stones',
            choices=STONES,
            help='stones hidden in the soil: none, ksc (as at KSC 2026, where one tore scoops '
            'off) or harmless (they load the chain but break nothing)',
        )
        parser.add_argument(
            '--battery',
            type=charge,
            help='percent of its charge the battery starts with; steady never drains',
        )
        parser.add_argument(
            '--boards',
            choices=BOARDS,
            help='how the crew placed the reflective boards in the start corner: exact, ksc (they '
            'lean and stand turned as at KSC 2026, different for each seed) or careless (twice '
            'as far off)',
        )


def add_lidar_errors(parser):
    parser.add_argument(
        '--lidar-errors',
        choices=LIDAR_ERRORS,
        help='points the LiDAR sees where nothing is, blended echoes and dust: none, '
        'ksc (as measured there) or heavy (more of both)',
    )


def start_options(args, parser):
    """--start, --heading, --tracks, --stones, --battery, --boards and --lidar-errors as
    from_plan takes them."""
    start = getattr(args, 'start', None)
    if start is not None and len(start) not in (2, 3):
        parser.error('--start takes X Y or X Y YAW')
    return dict(layout=args.layout, overrides=layout_changes(args, parser), start=start,
                heading_deg=args.heading, tracks=args.tracks, stones=args.stones,
                battery=args.battery, boards_placed=getattr(args, 'boards', None),
                lidar_errors=getattr(args, 'lidar_errors', None))  # fmt: skip


def main(argv=None):
    parser = argparse.ArgumentParser(
        prog='lunasim layout',
        description='Draw an arena layout from a seed, and write terrain.json and preview.png.',
    )
    parser.add_argument('output', type=Path, help='folder to write')
    add_arguments(parser, start=False, robot=False)
    parser.add_argument('-s', '--seed', type=int, help='random seed (default: random, printed)')
    args = parser.parse_args(argv)
    seed = args.seed if args.seed is not None else random.SystemRandom().randrange(2**31)
    name = args.layout or 'ksc'
    arena = generate(name, seed, robot_footprint(), layout_changes(args, parser))
    write(arena, args.output)
    print(f'{arena.name} seed {seed}: {len(arena.craters)} craters, {len(arena.rocks)} rocks')
    print('cases:', ', '.join(arena.cases) or 'none')
    print(' '.join(f'{key} {number}' for key, number in arena.difficulty.items()))
    print(args.output)
