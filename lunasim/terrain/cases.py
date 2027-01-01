"""Hard cases: arenas that keep to the rules but are known to give trouble.

A generated arena is a fair average. What stops a robot is rarely average, so a layout
can ask for cases by name (`cases` in its settings, `--cases`), or for `mixed`, where
the seed draws one to three. The arena still follows the guidebook's counts and sizes
and can still be driven: layout.py moves obstacles about until both hold.

A case may change settings, put some of the obstacles in a set pattern, ask for a
property of the finished arena, or shape the ground.
"""

import math
from collections.abc import Callable
from dataclasses import dataclass, field

import numpy as np

from .grid import ease
from .placing import CRATER, ROCK

NONE, MIXED = 'none', 'mixed'
MOST_MIXED = 3  # cases that a seed draws at most
TRIES = 200

# Room on either side of the robot in a narrow gap, and how much more there may be (m).
# An average KSC arena has 0.14.
GAP_MARGIN, GAP_TO_SPARE = 0.07, 0.05
POCKET_LEAK = 0.85  # m between the obstacles around a pocket: too little to get out
HUMP_HEIGHT, HUMP_RISE = (0.08, 0.13), 0.18  # m, and height over radius: 16 degrees
# An old trench as LANCE-2 digs them, with its spoil along one side (m).
TRENCH = dict(length=(0.8, 1.4), width=(0.42, 0.5), depth=(0.08, 0.14))
SPOIL_WIDTH, SPOIL_SHARE = 0.3, 0.6  # m, and of the trench's depth
# A wide hollow as in the digging zone of both KSC beds of 2026: 2.4 by 1.35 m and 2.8 by
# 2.0 m where it is half as deep, 17 and 19 cm deep (docs/calibration.md, The craters).
DIVOT = dict(length=(1.8, 2.8), width=(1.2, 1.9), depth=(0.14, 0.2))
DIVOT_ROOM = 0.05  # m that its outline keeps from the start, the berm and the column
SMALLER = 0.6  # size of a second one, elsewhere
DIVOT_POWER = (2.0, 2.6)  # p of its depth 0.5 ** (r ** p), r = 1 where it is half as deep


@dataclass
class Case:
    about: str
    settings: dict = field(default_factory=dict)
    pin: Callable = None  # (placer, rng) -> whether it found room
    # (ground, routes, route) -> how far the arena is from what the case asks for
    lacks: Callable = None
    trenches: tuple = (0, 0)
    humps: tuple = (0, 0)
    divots: tuple = (0, 0)


# --- Patterns of obstacles ----------------------------------------------------


def middle(rect):
    return np.array([(rect[0] + rect[2]) / 2, (rect[1] + rect[3]) / 2])


def free(placer, zone, kinds):
    """The first obstacle of a zone that has no place yet, of the first kind there is."""
    waiting = [o for o in placer.obstacles if o.zone == zone and math.isnan(o.x)]
    for kind in kinds:
        for o in waiting:
            if o.kind == kind:
                return o
    return None


def pin_together(placer, places):
    """Put obstacles at places [(obstacle, x, y)], all of them or none."""
    done = []
    for o, x, y in places:
        if o is None or not placer.put(o, x, y):
            for other in done:
                other.x = other.y = math.nan
            return False
        done.append(o)
    for o in done:
        o.pinned = True
    return True


def anywhere(placer, zone, rng):
    x0, y0, x1, y1 = placer.config['zones'][zone]
    return np.array([rng.uniform(x0, x1), rng.uniform(y0, y1)])


def pocket(placer, rng):
    """Three obstacles about a dead end that opens towards the start."""
    waiting = [o for o in placer.obstacles if o.zone == 'obstacle' and math.isnan(o.x)]
    three = sorted(waiting, key=lambda o: -o.radius)[:3]
    if len(three) < 3:
        return False
    # As far from its middle as they can be: the robot has to fit in.
    away = (POCKET_LEAK + three[1].radius + three[2].radius) / math.sqrt(2)
    start = middle(placer.config['zones']['start'])
    for _ in range(TRIES):
        at = anywhere(placer, 'obstacle', rng)
        opening = math.atan2(*(start - at)[::-1]) + rng.normal(0, 0.3)
        turns = opening + np.radians([90, 180, 270])
        places = [
            (o, *(at + away * np.array([math.cos(a), math.sin(a)])))
            for o, a in zip(three, turns, strict=True)
        ]
        if pin_together(placer, places):
            # Nothing else may fill it or close its mouth.
            mouth = at + away * np.array([math.cos(opening), math.sin(opening)])
            placer.taken += [(*at, POCKET_LEAK / 2), (*mouth, POCKET_LEAK / 2)]
            return True
    return False


def hidden_crater(placer, rng):
    """A crater right behind a rock, as seen from the start."""
    rock, crater = free(placer, 'obstacle', [ROCK]), free(placer, 'obstacle', [CRATER])
    if rock is None or crater is None:
        return False
    start = middle(placer.config['zones']['start'])
    apart = rock.radius + crater.radius + placer.gap + 0.01
    for _ in range(TRIES):
        at = anywhere(placer, 'obstacle', rng)
        onward = (at - start) / np.hypot(*(at - start))
        if pin_together(placer, [(rock, *at), (crater, *(at + apart * onward))]):
            return True
    return False


def berm_approach(placer, rng):
    """An obstacle hard against the construction zone, in front of the berm."""
    o = free(placer, 'obstacle', [ROCK, CRATER])
    if o is None:
        return False
    x0, y0, x1, y1 = placer.config['zones']['construction']
    berm, out = middle(placer.config['zones']['berm']), o.radius + 0.02
    for _ in range(TRIES):
        x, y = berm + rng.uniform(-0.5, 0.5, 2)
        sides = [(x, y0 - out), (x, y1 + out), (x0 - out, y), (x1 + out, y)]
        if pin_together(placer, [(o, *sides[rng.integers(4)])]):
            return True
    return False


def start_exit(placer, rng):
    """Obstacles just outside the start zone, in the way out of it."""
    x0, y0, x1, y1 = placer.config['zones']['start']
    put = 0
    while (o := free(placer, 'excavation', [ROCK, CRATER])) is not None:
        out = o.radius + 0.02
        for _ in range(TRIES):
            along = rng.uniform(0.25, 0.75)
            sides = [(x1 + out, y0 + along * (y1 - y0)), (x0 + along * (x1 - x0), y1 + out)]
            if pin_together(placer, [(o, *sides[rng.integers(2)])]):
                put += 1
                break
        else:
            break
    return put > 0


# --- What the finished arena must have ----------------------------------------


def too_wide(ground, routes, _route):
    return max(0.0, ground.narrowest(routes) - 2 * ground.reach - GAP_TO_SPARE)


def too_straight(ground, _routes, route):
    return max(0.0, ground.config['traversal']['long_detour'] - route()[2])


CASES = {
    'low_rocks': Case(
        'boulders that stand only 6 to 11 cm out of the soil',
        dict(rocks=dict(height=[0.08, 0.12])),
    ),
    'humps': Case('mounds of soil on the way that look like rocks but can be driven', humps=(2, 4)),
    'slopes': Case(
        'long slopes of 10 degrees and more',
        dict(surface=dict(amplitude=0.14, wavelength=2.4)),
    ),
    'divots': Case('wide hollows as at KSC 2026, up to 20 cm deep', divots=(1, 2)),
    'old_trenches': Case('trenches left in the digging zone, with their spoil', trenches=(1, 2)),
    'soft_ground': Case(
        'deep fluff, also on the way to the berm',
        dict(loose_patches=dict(
            count=8, zones=['excavation', 'obstacle'], radius=[0.4, 0.8], depth=[0.10, 0.15],
        )),
    ),
    'narrow_gap': Case(
        'no way to the berm with more than 10 cm beside the robot',
        dict(traversal=dict(clearance_margin=GAP_MARGIN)),
        lacks=too_wide,
    ),
    'detour': Case('a long way round to the berm', lacks=too_straight),
    'pocket': Case('a dead end between three obstacles, open towards the start', pin=pocket),
    'hidden_crater': Case('a crater right behind a rock', pin=hidden_crater),
    'berm_approach': Case('an obstacle where the robot turns to back up to the berm',
                          pin=berm_approach),
    'start_exit': Case('obstacles right outside the start zone', pin=start_exit),
}  # fmt: skip


def chosen(asked, rng):
    """The names of the cases asked for: a list of them, none or mixed."""
    if asked == MIXED:
        count = rng.integers(1, MOST_MIXED + 1)
        drawn = set(rng.choice(list(CASES), count, replace=False))
        return [name for name in CASES if name in drawn]
    asked = [] if asked in (NONE, None) else [asked] if isinstance(asked, str) else list(asked)
    unknown = [name for name in asked if name not in CASES]
    if unknown:
        raise ValueError(f'no case {unknown[0]!r}: choose from {", ".join(CASES)}')
    return asked


# --- Ground -------------------------------------------------------------------


@dataclass
class Trench:
    x: float
    y: float
    length: float
    width: float
    depth: float
    yaw: float
    side: int  # that its spoil lies on

    def local(self, x, y):
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return c * (x - self.x) + s * (y - self.y), -s * (x - self.x) + c * (y - self.y)

    @property
    def half(self):
        """Half its length and width with room for the spoil on either side."""
        return self.length / 2 + 0.05, self.width / 2 + SPOIL_WIDTH

    def covers(self, grid):
        u, v = self.local(grid.X, grid.Y)
        return (abs(u) < self.half[0]) & (abs(v) < self.half[1])

    def circles(self):
        """Circles that cover it, for the obstacles to keep clear of."""
        along = np.linspace(-1, 1, 5) * (self.half[0] - 0.2)
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return [(self.x + c * a, self.y + s * a, self.half[1]) for a in along]

    def spoil(self, grid):
        u, v = self.local(grid.X, grid.Y)
        across = abs(self.side * v - self.width / 2 - SPOIL_WIDTH / 2) / (SPOIL_WIDTH / 2)
        along = (self.length / 2 - abs(u)) / 0.15
        return SPOIL_SHARE * self.depth * ease(1 - across) * ease(along)

    def record(self):
        return dict(x=self.x, y=self.y, length=self.length, width=self.width,
                    depth=self.depth, yaw=self.yaw)  # fmt: skip


def dig_trenches(config, names, rng):
    """Old trenches for the cases that have them, clear of the start, the walls and
    each other."""
    count = most(names, 'trenches', rng)
    x0, y0, x1, y1 = config['bounds']
    kept_clear = config['keepout'] + config['fixed_obstacles']
    dug, taken = [], []
    for _ in range(TRIES):
        if len(dug) == count:
            break
        size = {name: float(rng.uniform(*limits)) for name, limits in TRENCH.items()}
        zone = config['zones']['excavation']
        at = float(rng.uniform(zone[0], zone[2])), float(rng.uniform(zone[1], zone[3]))
        yaw = float(rng.integers(2) * np.pi / 2 + rng.normal(0, 0.15))
        new = Trench(*at, **size, yaw=yaw, side=int(rng.choice([-1, 1])))
        clear = all(
            x0 + r < x < x1 - r and y0 + r < y < y1 - r
            and not any(hits(x, y, r, rect) for rect in kept_clear)
            and not any(math.hypot(x - a, y - b) < r + s for a, b, s in taken)
            for x, y, r in new.circles()
        )  # fmt: skip
        if clear:
            dug.append(new)
            taken += new.circles()
    return dug


@dataclass
class Divot:
    """A wide hollow that runs out gently, without a rim. It can be driven through."""

    x: float
    y: float
    length: float  # where it is half as deep
    width: float
    depth: float
    yaw: float
    power: float
    bulges: tuple  # phases of its uneven outline

    def out(self, x, y):
        """How far out of its middle: 1 where it is half as deep."""
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        u = (c * (x - self.x) + s * (y - self.y)) / (self.length / 2)
        v = (-s * (x - self.x) + c * (y - self.y)) / (self.width / 2)
        angle, (two, three, five) = np.arctan2(v, u), self.bulges
        edge = 1 + 0.07 * np.sin(2 * angle + two) + 0.06 * np.sin(3 * angle + three)
        return np.hypot(u, v) / (edge + 0.04 * np.sin(5 * angle + five))

    def below(self, x, y):
        return self.depth * 0.5 ** (self.out(x, y) ** self.power)

    def outline(self):
        """Points around it where it is half as deep."""
        angle = np.linspace(0, 2 * np.pi, 48, endpoint=False)
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        u, v = self.length / 2 * np.cos(angle), self.width / 2 * np.sin(angle)
        far = 1 / self.out(self.x + c * u - s * v, self.y + s * u + c * v)
        u, v = u * far, v * far
        return np.column_stack([self.x + c * u - s * v, self.y + s * u + c * v])

    def record(self):
        return dict(x=self.x, y=self.y, length=self.length, width=self.width,
                    depth=self.depth, yaw=self.yaw)  # fmt: skip


def dig_divots(config, names, rng):
    """Hollows for the cases that have them: a large one in the digging zone, and maybe a
    smaller one among the obstacles. They keep clear of the start, the berm, the column
    and each other."""
    count = most(names, 'divots', rng)
    x0, y0, x1, y1 = config['bounds']
    kept_clear = config['keepout'] + config['fixed_obstacles']
    dug = []
    for zone, scale in (('excavation', 1.0), ('obstacle', SMALLER))[:count]:
        rect = config['zones'][zone]
        for _ in range(TRIES):
            length, width, depth = (float(rng.uniform(*limits)) for limits in DIVOT.values())
            at = float(rng.uniform(rect[0], rect[2])), float(rng.uniform(rect[1], rect[3]))
            yaw = float(rng.integers(2) * np.pi / 2 + rng.normal(0, 0.2))
            bulges = tuple(float(phase) for phase in rng.uniform(0, 2 * np.pi, 3))
            power = float(rng.uniform(*DIVOT_POWER))
            new = Divot(*at, scale * length, scale * width, depth * scale**0.5, yaw, power, bulges)
            edge = new.outline()
            inside = (edge > (x0, y0)).all() and (edge < (x1, y1)).all()
            clear = not any(hits(x, y, DIVOT_ROOM, rect) for x, y in edge for rect in kept_clear)
            if inside and clear and not any((d.out(*edge.T) < 1.5).any() for d in dug):
                dug.append(new)
                break
    return dug


def most(names, kind, rng):
    """How many of a kind of ground the cases want, the most that one of them does."""
    limits = [getattr(CASES[name], kind) for name in names]
    return max((int(rng.integers(low, high + 1)) for low, high in limits if high), default=0)


def hits(x, y, radius, rect):
    dx, dy = max(rect[0] - x, 0, x - rect[2]), max(rect[1] - y, 0, y - rect[3])
    return math.hypot(dx, dy) < radius


@dataclass
class Hump:
    x: float
    y: float
    height: float
    radius: float

    def above(self, grid):
        away = np.hypot(grid.X - self.x, grid.Y - self.y) / self.radius
        return self.height * (1 + np.cos(np.pi * np.minimum(away, 1))) / 2

    def record(self):
        return dict(x=self.x, y=self.y, height=self.height, radius=self.radius)


def heap_humps(config, names, route, rng):
    """Mounds for the cases that have them: the first one on the way to the berm."""
    count = most(names, 'humps', rng)
    heaped = []
    x0, y0, x1, y1 = config['bounds']
    for _ in range(TRIES):
        if len(heaped) == count:
            break
        height = float(rng.uniform(*HUMP_HEIGHT))
        if heaped:
            x, y = rng.uniform(x0, x1), rng.uniform(y0, y1)
        else:
            x, y = route[rng.integers(len(route))] + rng.normal(0, 0.1, 2)
        new = Hump(float(x), float(y), height, height / HUMP_RISE)
        near = [math.hypot(x - h.x, y - h.y) < 0.8 * (new.radius + h.radius) for h in heaped]
        if any(near) or any(hits(x, y, 0.6 * new.radius, rect) for rect in config['keepout']):
            continue
        heaped.append(new)
    return heaped
