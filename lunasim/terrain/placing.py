"""Craters and rocks of a layout: how many, how big, and where they may lie."""

import math
from dataclasses import dataclass

import numpy as np
from scipy.spatial import cKDTree

CRATER, ROCK = 'crater', 'rock'
CRATER_CLEARANCE = 1.05  # radii around a crater that nothing else may enter
TRIES = 200  # random places looked at for one obstacle


@dataclass
class Crater:
    diameter: float
    depth: float
    rim_height: float
    zone: str = ''
    x: float = math.nan
    y: float = math.nan
    pinned: bool = False  # a hard case put it there: it stays

    kind = CRATER

    @property
    def radius(self):
        """What the robot has to keep clear of."""
        return self.diameter / 2 * CRATER_CLEARANCE

    def record(self):
        return dict(x=self.x, y=self.y, diameter=self.diameter, depth=self.depth,
                    rim_height=self.rim_height, keepout_radius=self.radius,
                    zone=self.zone)  # fmt: skip


@dataclass
class Rock:
    diameter: float
    height: float
    embed: float  # share of the height below the lowest ground under it
    yaw: float
    zone: str = ''
    x: float = math.nan
    y: float = math.nan
    pinned: bool = False

    kind = ROCK

    @property
    def radius(self):
        return self.diameter / 2

    @property
    def exposed(self):
        return self.height * (1 - self.embed)

    def record(self):
        return dict(x=self.x, y=self.y, yaw=self.yaw, diameter=self.diameter,
                    height=self.height, exposed_height=self.exposed, radius=self.radius,
                    zone=self.zone)  # fmt: skip


def circle_hits_rect(x, y, radius, rect):
    dx = max(rect[0] - x, 0.0, x - rect[2])
    dy = max(rect[1] - y, 0.0, y - rect[3])
    return dx * dx + dy * dy < radius * radius


def draw(config, rng):
    """The obstacles of an arena, in no place yet: as many in each zone as the rules
    say, or the most they allow when a hard case needs them."""
    craters, rocks, drawn = config['craters'], config['rocks'], []
    for zone, counts in config['obstacles'].items():
        for _ in range(count(counts['craters'], config, rng)):
            depth = rng.uniform(*craters['depth'])
            rim = depth * rng.uniform(*craters['rim_height'])
            drawn.append(Crater(rng.uniform(*craters['diameter']), depth, rim, zone))
        for _ in range(count(counts['rocks'], config, rng)):
            size = [rng.uniform(*rocks[name]) for name in ('diameter', 'height', 'embed')]
            drawn.append(Rock(*size, rng.uniform(-math.pi, math.pi), zone))
    return drawn


def count(limits, config, rng):
    return limits[1] if config['cases'] else int(rng.integers(limits[0], limits[1] + 1))


class Placer:
    """Finds room for obstacles among those already placed."""

    def __init__(self, config, obstacles, taken, rng, divots=()):
        """taken: circles (x, y, radius) that something else already fills. divots: hollows
        (cases.Divot), where no crater goes but rocks may lie."""
        self.config, self.obstacles, self.taken, self.rng = config, obstacles, taken, rng
        self.gap, self.divots = config['obstacle_gap'], divots

    def others(self, own):
        placed = [(o.x, o.y, o.radius) for o in self.obstacles if o is not own]
        return self.taken + [circle for circle in placed if math.isfinite(circle[0])]

    def fits(self, own, x, y):
        config, radius = self.config, own.radius
        x0, y0, x1, y1 = config['bounds']
        edge = radius + self.gap
        if not (x0 + edge <= x <= x1 - edge and y0 + edge <= y <= y1 - edge):
            return False
        zone = config['zones'][own.zone]
        if not (zone[0] <= x <= zone[2] and zone[1] <= y <= zone[3]):
            return False
        if any(circle_hits_rect(x, y, radius, rect) for rect in config['keepout']):
            return False
        if any(circle_hits_rect(x, y, edge, rect) for rect in config['fixed_obstacles']):
            return False
        if own.kind == CRATER and any(divot.out(x, y) < 1 for divot in self.divots):
            return False
        return all(math.hypot(x - a, y - b) >= edge + r for a, b, r in self.others(own))

    def put(self, own, x, y):
        if not self.fits(own, x, y):
            return False
        own.x, own.y = float(x), float(y)
        return True

    def put_somewhere(self, own):
        """The roomiest of a few places that fit, as a crew spreads obstacles out:
        far from the others, and not pressed against its zone's edge."""
        x0, y0, x1, y1 = self.config['zones'][own.zone]
        others, best, found = self.others(own), None, 0
        for _ in range(TRIES):
            x, y = self.rng.uniform(x0, x1), self.rng.uniform(y0, y1)
            if not self.fits(own, x, y):
                continue
            room = 2 * (min(x - x0, x1 - x, y - y0, y1 - y) - own.radius)
            for a, b, r in others:
                room = min(room, math.hypot(x - a, y - b) - r - own.radius)
            if best is None or room > best[0]:
                best = room, x, y
            found += 1
            if found >= self.config['spread']['candidates']:
                break
        return best is not None and self.put(own, *best[1:])


def emptiness(config, grid, obstacles):
    """For each zone, how far its open ground lies from an obstacle (90th
    percentile), over the spacing that as many evenly spread ones would have: 0.7
    to 0.9 for an even spread, well above 1 when they crowd in one part."""
    closed = np.zeros(grid.shape, bool)
    for rect in config['keepout'] + config['fixed_obstacles']:
        closed |= grid.inside(rect)
    ratios = {}
    for zone in config['obstacles']:
        places = [(o.x, o.y) for o in obstacles if o.zone == zone]
        if len(places) < config['spread']['min_obstacles']:
            continue
        open_ground = grid.inside(config['zones'][zone]) & ~closed
        spacing = math.sqrt(open_ground.sum() * grid.res**2 / len(places))
        points = np.column_stack([grid.X[open_ground], grid.Y[open_ground]])
        away, _ = cKDTree(places).query(points)
        ratios[zone] = float(np.percentile(away, 90) / spacing)
    return ratios
