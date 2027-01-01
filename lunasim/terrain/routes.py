"""Where the robot can drive in a layout, and how hard its way to the berm is."""

import math
from dataclasses import dataclass, field

import numpy as np
from scipy import ndimage, sparse
from scipy.sparse import csgraph

ROUTE_CELL_M = 0.05
EIGHT = np.ones((3, 3))  # neighbours that count as joined
NARROWEST_STEPS = 9  # halvings of the search for the narrowest place


@dataclass
class Footprint:
    """The robot from above, about base_link: x forward, y left."""

    x_min: float
    x_max: float
    half_width: float

    @property
    def turn_radius(self):
        """What it sweeps turning on the spot."""
        return math.hypot(max(-self.x_min, self.x_max), self.half_width)

    def corners(self, x, y, yaw):
        c, s, w = math.cos(yaw), math.sin(yaw), self.half_width
        ends = (self.x_min, -w), (self.x_max, -w), (self.x_max, w), (self.x_min, w)
        return [(x + c * a - s * b, y + s * a + c * b) for a, b in ends]

    def distance(self, x, y, yaw, px, py):
        """How far a point lies outside it, 0 inside."""
        c, s = math.cos(yaw), math.sin(yaw)
        a, b = c * (px - x) + s * (py - y), -s * (px - x) + c * (py - y)
        return math.hypot(max(self.x_min - a, a - self.x_max, 0), max(abs(b) - self.half_width, 0))

    def record(self):
        return dict(x_min=self.x_min, x_max=self.x_max, half_width=self.half_width)


@dataclass
class Routes:
    """What a set of obstacles leaves open."""

    blocked: np.ndarray  # where the robot's middle can't be
    reachable: np.ndarray  # from the start zone
    clearance: np.ndarray  # distance (m) to the nearest obstacle or wall
    berm_reached: bool
    start_cut_off: float  # share of the start zone's free ground apart from the rest of it
    open_share: dict = field(default_factory=dict)  # of each zone's free ground, reachable


class Ground:
    """What stays the same while obstacles move about: the walls, what is fixed, and
    trenches the robot can't cross."""

    def __init__(self, config, grid, footprint, closed):
        """closed: cells that something else keeps the robot from."""
        self.config, self.grid = config, grid
        self.reach = footprint.half_width + config['traversal']['clearance_margin']
        x0, y0, x1, y1 = config['bounds']
        to_wall = np.minimum.reduce([grid.X - x0, x1 - grid.X, grid.Y - y0, y1 - grid.Y])
        for rect in config['fixed_obstacles']:
            to_wall = np.minimum(to_wall, grid.outside_by(rect))
        if closed.any():
            to_wall = np.minimum(to_wall, grid.res * ndimage.distance_transform_edt(~closed))
        self.to_wall = to_wall
        self.zones = {name: grid.inside(rect) for name, rect in config['zones'].items()}

    def routes(self, obstacles):
        clearance = self.to_wall.copy()
        for o in obstacles:
            away = np.hypot(self.grid.X - o.x, self.grid.Y - o.y) - o.radius
            np.minimum(clearance, away, out=clearance)
        free = clearance >= self.reach
        reachable = joined(free, self.zones['start'])
        found = Routes(
            ~free,
            reachable,
            clearance,
            berm_reached=bool((reachable & self.zones['construction']).any()),
            start_cut_off=cut_off(free, self.zones['start']),
        )
        for name in self.config['traversal']['check_zones']:
            open_ground = free & self.zones[name]
            share = (reachable & open_ground).sum() / max(1, open_ground.sum())
            found.open_share[name] = float(share)
        return found

    def narrowest(self, routes):
        """The width (m) at the tightest place of the roomiest way from the start zone
        to the construction zone."""
        low, high = self.reach, 3.0
        for _ in range(NARROWEST_STEPS):
            middle = (low + high) / 2
            wide = joined(routes.clearance >= middle, self.zones['start'])
            if (wide & self.zones['construction']).any():
                low = middle
            else:
                high = middle
        return 2 * low

    def route(self, routes, start):
        """The shortest way from start (x, y) to the berm: its points, its length, and
        that over the straight line."""
        grid, reachable = self.grid, routes.reachable
        rows, columns = np.nonzero(reachable)
        x, y = grid.xs[columns], grid.ys[rows]
        berm = self.config['zones']['berm']
        to_berm = np.hypot(x - (berm[0] + berm[2]) / 2, y - (berm[1] + berm[3]) / 2)
        to_berm[~self.zones['construction'][rows, columns]] = np.inf
        first = int(np.argmin(np.hypot(x - start[0], y - start[1])))
        last = int(np.argmin(to_berm))
        away, before = csgraph.dijkstra(
            steps(reachable, grid.res), indices=first, return_predecessors=True
        )
        path = [last]
        while path[-1] != first:
            path.append(int(before[path[-1]]))
        points = np.column_stack([x[path[::-1]], y[path[::-1]]])
        length, straight = float(away[last]), float(np.hypot(*(points[-1] - points[0])))
        return points, length, length / straight if straight > 1e-6 else 1.0


def joined(free, start):
    """The free cells joined to a free cell of start."""
    labels, _ = ndimage.label(free, EIGHT)
    reached = np.unique(labels[start & free])
    return np.isin(labels, reached[reached > 0])


def cut_off(free, zone):
    """The share of a zone's free cells that aren't joined to its largest piece."""
    labels, _ = ndimage.label(free, EIGHT)
    pieces = np.bincount(labels[zone & free])
    return 1 - pieces.max() / pieces.sum() if len(pieces) else 0.0


def steps(free, res):
    """The graph of steps between neighbouring free cells, with their lengths."""
    number = np.full(free.shape, -1)
    number[free] = np.arange(free.sum())
    rows, columns, lengths = [], [], []
    height, width = free.shape
    for down, right in ((0, 1), (1, 0), (1, 1), (1, -1)):
        here = number[: height - down, max(0, -right) : width - max(0, right)]
        there = number[down:, max(0, right) : width + min(0, right)]
        both = (here >= 0) & (there >= 0)
        rows.append(here[both])
        columns.append(there[both])
        lengths.append(np.full(both.sum(), res * math.hypot(down, right)))
    count = int(free.sum())
    ways = sparse.coo_matrix(
        (np.concatenate(lengths), (np.concatenate(rows), np.concatenate(columns))),
        shape=(count, count),
    ).tocsr()
    return ways + ways.T


def simplified(points, tolerance):
    """A line with fewer points, nowhere farther than tolerance from the first."""
    if len(points) < 3:
        return [tuple(map(float, p)) for p in points]
    first, last = points[0], points[-1]
    along = last - first
    length = np.hypot(*along)
    if length < 1e-12:
        away = np.hypot(*(points - first).T)
    else:
        away = abs(along[0] * (points[:, 1] - first[1]) - along[1] * (points[:, 0] - first[0]))
        away = away / length
    farthest = int(np.argmax(away))
    if away[farthest] <= tolerance:
        return [tuple(map(float, first)), tuple(map(float, last))]
    before = simplified(points[: farthest + 1], tolerance)
    return before[:-1] + simplified(points[farthest:], tolerance)
