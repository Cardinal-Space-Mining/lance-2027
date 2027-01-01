"""2027 guidebook, Fig. 9 and sections 13, 16 and 17. Arena coordinates in metres:
KSC's zones by default, or a layout's."""

from math import cos, hypot, sin
from typing import NamedTuple

import numpy as np

from ..parameters import value
from .belts import CONTACT_HALF_LENGTH, HALF_GAUGE, SHOE_HALF_WIDTH
from .contacts import cells_around, in_sections, outline
from .ground import local

# The robot's envelope and cutter footprint, from its profile.
ENVELOPE_HALF_LENGTH, ENVELOPE_HALF_WIDTH = value('footprint', 'match_half_size_m')
EMPTY_MASS_KG = value('vehicle', 'empty_mass_kg')
ENVELOPE_X = value('footprint', 'match_center_x_m')
CUTTER_X = value('footprint', 'match_cutter_x_m')
CUTTER_HALF_WIDTH = value('footprint', 'match_cutter_half_width_m')
# A judge sees one contact while the robot stays at an obstacle. It has to be
# clear of it this long before the next counts.
CLEAR_S = 1.0
VISIBLE_M = 0.005  # a rock must stand this far out of the soil to be touched


class Zones(NamedTuple):
    """The match's plan rectangles [x min, y min, x max, y max] m in the arena
    frame: a layout's zones (terrain_layouts.json), or KSC's below."""

    start: tuple
    excavation: tuple
    construction: tuple
    berm: tuple
    obstacle: tuple

    @classmethod
    def of(cls, layout_zones):
        return cls(*(tuple(layout_zones[name]) for name in cls._fields))

    @property
    def poles(self):
        # The survey rods stand at the berm target's corners.
        return [(x, y) for x in self.berm[::2] for y in self.berm[1::2]]


START = (0.0, 0.0, 2.0, 2.0)
MINE = (0.0, 0.0, 2.5, 5.0)
BUILD = (4.0, 0.0, 6.88, 1.5)
TARGET = (4.12, 0.29, 6.32, 1.19)  # docs/calibration.md, The berm's box
KSC_ZONES = Zones(START, MINE, BUILD, TARGET, (2.5, 0.0, 6.88, 5.0))
DURATION = 900.0
POLES = KSC_ZONES.poles
POLE_HEIGHT = 1.05
POLE_RADIUS = 0.008
# Geometry id of the offload-zone poles; sensors label them structure.
POLE_ID = 6


def add_poles(geom, zones=KSC_ZONES):
    # Run 2 survey rods. Flexible visual markers, not hard chassis stops.
    theta = np.arange(12) * np.pi / 6
    ring = POLE_RADIUS * np.column_stack((np.cos(theta), np.sin(theta)))
    for x, y in zones.poles:
        geom.add(
            np.array([[x + u, y + v, z] for z in (-0.1, POLE_HEIGHT) for u, v in ring]), POLE_ID
        )


def in_rect(x, y, rect):
    x0, y0, x1, y1 = rect
    return x0 <= x <= x1 and y0 <= y <= y1


def zone(x, y, zones=KSC_ZONES):
    if in_rect(x, y, zones.start):
        return 'Start / mine'
    if in_rect(x, y, zones.excavation):
        return 'Mine'
    if in_rect(x, y, zones.construction):
        return 'Offload'
    return 'Traverse'


def in_build(pose, zones=KSC_ZONES):
    # Separating axes for the chassis envelope and the construction rectangle.
    x, y, h = pose
    c, s = cos(h), sin(h)
    x0, y0, x1, y1 = zones.construction
    w, b = (x1 - x0) / 2, (y1 - y0) / 2
    dx, dy = x + ENVELOPE_X * c - x0 - w, y + ENVELOPE_X * s - y0 - b
    return (
        abs(dx) <= w + ENVELOPE_HALF_LENGTH * abs(c) + ENVELOPE_HALF_WIDTH * abs(s)
        and abs(dy) <= b + ENVELOPE_HALF_LENGTH * abs(s) + ENVELOPE_HALF_WIDTH * abs(c)
        and abs(dx * c + dy * s) <= ENVELOPE_HALF_LENGTH + w * abs(c) + b * abs(s)
        and abs(dy * c - dx * s) <= ENVELOPE_HALF_WIDTH + w * abs(s) + b * abs(c)
    )


def target_cells(berm):
    """The bed's cells in the target box and the area (m²) each stands for:
    integrated on grid vertices, with half cells on all four edges."""
    x0, y0, x1, y1 = [round(v * 100) for v in berm]
    weights = np.ones((y1 - y0 + 1, x1 - x0 + 1)) * 0.0001
    weights[[0, -1], :] *= 0.5
    weights[:, [0, -1]] *= 0.5
    return np.s_[y0 : y1 + 1, x0 : x1 + 1], weights


def obstacle_penalty(occurrences):
    """Points lost, guidebook section 17.1.8: 50 for the first rock touched or
    crater crossed in the obstacle zone, 25 for each more, 100 at most."""
    return min(100, 25 + 25 * occurrences) if occurrences else 0


def touched_rocks(arena):
    """The rocks in the obstacle zone that the robot's outline covers, seen from
    above as a judge does, and those whose faces it ran into."""
    met = {
        index
        for index, (x, y) in arena.contact_rocks.items()
        if zone(x, y, arena.zones) == 'Traverse'
    }
    patch = cells_around(outline(arena.pose))
    ids = arena.rock_id[patch]
    rows, cols = np.nonzero(ids >= 0)
    if not len(rows):
        return met
    x, y = arena.X[patch][rows, cols], arena.Y[patch][rows, cols]
    out = arena.rock_top[patch][rows, cols] > arena.z[patch][rows, cols] + VISIBLE_M
    u, v = local(x - arena.pose[0], y - arena.pose[1], arena.pose[2])
    hit = np.flatnonzero(out & in_sections(u, v))
    return met | {
        int(ids[rows[k], cols[k]]) for k in hit if zone(x[k], y[k], arena.zones) == 'Traverse'
    }


def crossed_craters(arena):
    """The craters in the obstacle zone whose rim either belt stands on."""
    crossed = set()
    for number, pit in enumerate(arena.pits):
        if zone(pit['x'], pit['y'], arena.zones) != 'Traverse':
            continue
        u, v = local(pit['x'] - arena.pose[0], pit['y'] - arena.pose[1], arena.pose[2])
        along = max(0.0, abs(u) - CONTACT_HALF_LENGTH)
        across = max(0.0, abs(abs(v) - HALF_GAUGE) - SHOE_HALF_WIDTH)
        if hypot(along, across) < pit['diameter'] / 2:
            crossed.add(number)
    return crossed


class Occurrences:
    """Counts obstacles as they are met, each once until it was left for CLEAR_S."""

    def __init__(self, kind):
        self.kind = kind
        self.last_seen = {}
        self.events = []

    def update(self, present, time_s):
        for index in sorted(present):
            seen = self.last_seen.get(index)
            if seen is None or time_s - seen > CLEAR_S:
                self.events.append(dict(time_s=time_s, kind=self.kind, index=index))
            self.last_seen[index] = time_s


class ObstacleCount:
    """The rocks touched and craters crossed in the obstacle zone, as they happen."""

    def __init__(self):
        self.rocks = Occurrences('rock')
        self.craters = Occurrences('crater')

    def update(self, arena, time_s):
        self.rocks.update(touched_rocks(arena), time_s)
        self.craters.update(crossed_craters(arena), time_s)

    @property
    def events(self):
        return sorted(self.rocks.events + self.craters.events, key=lambda event: event['time_s'])

    @property
    def penalty(self):
        return obstacle_penalty(len(self.rocks.events) + len(self.craters.events))


class Match:
    def __init__(self, zones=KSC_ZONES, duration_s=DURATION):
        """duration_s is math.inf for practice without a clock."""
        self.zones = zones
        self.duration = duration_s
        self.elapsed = 0.0
        self.warning = ''
        self.obstacles = ObstacleCount()
        x0, y0, x1, y1 = [round(v * 100) for v in zones.berm]
        self.region, self.weights = target_cells(zones.berm)
        y, x = np.mgrid[y0 : y1 + 1, x0 : x1 + 1] * 0.01
        self.origins = np.column_stack((x.ravel(), y.ravel(), np.full(x.size, 2.55)))
        self.beams = np.zeros_like(self.origins)
        self.beams[:, 2] = -1
        self.before = self.after = self.last_surface = None

    def survey(self, a, initial=False):
        """Virtual overhead line scanner, registered to the arena walls.

        Survey a clear field (vehicle removed). Only terrain returns count,
        so rods and any other non-soil occluders leave holes in the survey.
        """
        from ..sensors.scene import Scene  # imported here: sensors imports the arena

        scene = Scene(a, robot=False)
        if initial:
            scene.height = np.ascontiguousarray(a.initial, np.float32)
        ranges = scene.trace(self.origins, self.beams)[0]
        heights = np.round(self.origins[:, 2] - ranges, 4)
        heights[scene.materials != 1] = np.nan
        return heights.reshape(self.weights.shape)

    def baseline(self, a):
        self.before = self.survey(a, initial=True)
        self.after = self.before.copy()
        self.last_surface = a.initial[self.region].copy()

    def scan_change(self, a):
        if self.before is None:
            self.baseline(a)
        # Updating a distant track cannot change these vertical returns.
        if not np.array_equal(self.last_surface, a.z[self.region]):
            self.after = self.survey(a)
            self.last_surface[:] = a.z[self.region]
        return self.after - self.before

    @property
    def finished(self):
        return self.elapsed >= self.duration

    def in_excavation_zone(self, pose):
        """Whether the cutter lies entirely in the excavation zone."""
        x, y, h = pose
        c, s = cos(h), sin(h)
        x0, y0, x1, y1 = self.zones.excavation
        reach_x = CUTTER_HALF_WIDTH * abs(s)
        reach_y = CUTTER_HALF_WIDTH * abs(c)
        if (
            x + max(CUTTER_X[0] * c, CUTTER_X[1] * c) + reach_x > x1
            or x + min(CUTTER_X[0] * c, CUTTER_X[1] * c) - reach_x < x0
            or y + max(CUTTER_X[0] * s, CUTTER_X[1] * s) + reach_y > y1
            or y + min(CUTTER_X[0] * s, CUTTER_X[1] * s) - reach_y < y0
        ):
            return False
        return True

    def advance(self, a, dt):
        self.elapsed = round(min(self.duration, self.elapsed + dt), 9)
        self.obstacles.update(a, self.elapsed)

    def report(self, a, energy_wh=None, robot_kg=None):
        robot_kg = float(EMPTY_MASS_KG) if robot_kg is None else robot_kg
        if robot_kg <= 0 or (energy_wh is not None and energy_wh <= 0):
            raise ValueError('positive mass and measured energy required')
        r = self.region
        # Integrate first. A rut offsets a ridge, including when a track
        # compacts the pile or carries material across the survey boundary.
        change = self.scan_change(a)
        valid = np.isfinite(change)
        coverage = float(self.weights[valid].sum() / self.weights.sum())
        delta = change[valid] * self.weights[valid] * 1000
        grid = float(np.sum((a.z[r] - a.initial[r]) * self.weights)) * 1000
        measured = float(np.maximum(delta, 0.0).sum())
        net = float(delta.sum())
        delivered = float(a.rig.delivered_l)
        scored = max(0.0, net)
        # Points are per minute of a full match, whatever this one's clock.
        rate = scored * 1000 / (DURATION / 60)
        return dict(
            remaining_s=self.duration - self.elapsed,
            finished=self.finished,
            zone=zone(*a.pose[:2], self.zones),
            in_excavation_zone=bool(self.in_excavation_zone(a.pose)),
            can_cut=True,
            can_unload=True,
            in_offload_zone=bool(in_build(a.pose, self.zones)),
            warning=self.warning,
            unloaded_l=delivered,
            above_grade_l=measured,
            net_l=net,
            scored_l=scored,
            scan_coverage=coverage,
            grid_net_l=grid,
            bcp_mass=4.4 * rate / robot_kg,
            bcp_energy=None if energy_wh is None else 1.5 * rate / energy_wh,
            autonomy_multiplier=min(1.0, scored / 25),
            obstacle_penalty=self.obstacles.penalty,
            events=self.obstacles.events,
        )
