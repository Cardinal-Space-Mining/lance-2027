"""Hopper sections in belt coordinates, front (ladder end) first."""

import math

import numpy as np

from ..parameters import value
from . import packing
from .heap import (
    AT_REST_M,
    LANDING_M,
    SLIDE_SHARE,
    SLIDE_STEP_S,
    Falling,
    Spread,
    Y,
    excess,
    limits,
)
from .trapdoor import soil_push

LENGTH, WIDTH, START, BASE = value('motion', 'payload')
HEIGHT = value('hopper', 'rim_height_m')
SECTIONS = value('actuation', 'hopper_num_bins')
LIP_X, LIP_Z, LIP_RADIUS = value('motion', 'ladder_pulleys')[0]
RELEASE = value('hopper', 'release_speed_fraction')
LOOSE = value('soil', 'loose_density_kg_per_m3')
COMPACT = value('soil', 'compact_density_kg_per_m3')
SETTLED = value('soil', 'settled_density_kg_per_m3')
SETTLE_TIME = value('soil', 'vibration_time_s')
CUT_KEEP, CREST_KEEP, IMPACT_KEEP = value('soil', 'clod_retention')
DENSE_FRICTION = value('soil', 'compact_repose_slope')
FRICTION = value('soil', 'loose_repose_slope')
VIBRATING = value('soil', 'vibrating_repose_slope')
CHAIN_SPEED = value('hopper', 'chain_speed_m_per_s')
BELT_DRIVE = (
    2
    * math.pi
    * value('actuation', 'hopper_belt_radius_m')
    / value('actuation', 'hopper_belt_gearing')
)
BELT_DEADZONE = value('actuation', 'hopper_belt_deadzone_rps')
GATE_RATE = value('excavation', 'dump_rate_kg_per_s') or math.inf
OPEN_ANGLE = value('hopper', 'gate_open_rad')
GATE_FILL = value('hopper', 'gate_fill_fraction')
PITCH = LENGTH / SECTIONS
AREA = PITCH * WIDTH
DISTANCE = (np.arange(SECTIONS) + 0.5) * PITCH


RIM_X, FRONT_SLOPE = value('hopper', 'front_clearance')
INSET = START + LENGTH - RIM_X
# Use the lower clearance at the front edge of each section. Interpolation
# between neighbouring sections then stays below the inclined front wall.
CEILING = np.maximum(0.0, HEIGHT - FRONT_SLOPE * np.maximum(0.0, INSET - (DISTANCE - PITCH / 2)))
BRIM = AREA * CEILING.sum()
# The side panels stand higher than the front wall and the door, so a tipped
# load can pile up against them.
ALONG_X = START + LENGTH - DISTANCE
PANEL = HEIGHT + np.interp(ALONG_X, *np.transpose(value('hopper', 'side_walls')))
WALLS = np.where(ALONG_X < RIM_X, PANEL, CEILING)
WOBBLE, WOBBLE_SPEED = value('hopper', 'driving_wobble')
FACE = value('hopper', 'face_m')
LOAD_STREAM = 737  # random stream of how the soil falls into the hopper


def crumble(kg, volume, keep):
    """Retain part of the packing deficit relative to fully loose soil."""
    return keep * volume + (1 - keep) * kg / LOOSE


def impact_volume(kg, volume, speed_squared):
    """Bound breakup by kinetic energy per bulk volume on landing."""
    work = 0.5 * kg * speed_squared / volume
    # Partition impact work between closing pores and breaking dense
    # clods. The initial packing sets the relative share of each process.
    loose = np.clip((COMPACT - kg / volume) / (COMPACT - LOOSE), 0, 1)
    keep = np.maximum(IMPACT_KEEP, np.exp(-(1 - loose) * work / packing.BREAKUP))
    closure = -np.expm1(-loose * work / packing.BREAKUP)
    return crumble(kg, volume, keep) - closure * np.maximum(0, volume - kg / SETTLED)


def shaken_friction(speed):
    """Falling grains spread farther under chain vibration. Blend by squared
    speed (excitation acceleration), bounded at nominal RPM."""
    excitation = min(1.0, (speed / CHAIN_SPEED) ** 2)
    return FRICTION + (VIBRATING - FRICTION) * excitation


def bumpiness(belt_speed):
    """How rough the ride is, up to 1: the IMU's shaking grows with speed."""
    return min(1.0, abs(belt_speed) / WOBBLE_SPEED)


def firmness(kg, volume):
    """0 for loose soil up to 1 for compact clods."""
    density = kg / volume if volume else LOOSE
    return np.clip((density - LOOSE) / (COMPACT - LOOSE), 0, 1)


class Hopper:
    def __init__(self, seed=0):
        self.kg = np.zeros(SECTIONS)
        self.volume = np.zeros(SECTIONS)
        self.travel = 0.0
        self.intake_l = 0.0
        self.discharged_kg = 0.0
        self.rise = np.zeros(SECTIONS)
        self.aim(0.0, 0.0)
        self.spread = Spread()
        self.falling = Falling()
        self.rng = np.random.default_rng([LOAD_STREAM, *np.atleast_1d(seed)])

    @property
    def liters(self):
        return self.volume.sum() * 1000

    def preload(self, kg):
        """Explicit scenario loads start distributed over the belt."""
        if kg < 0 or kg > BRIM * LOOSE + 1.0e-9:
            raise ValueError('Uniform loose preload exceeds the usable hopper volume')
        self.volume[:] = CEILING * AREA * (kg / (BRIM * LOOSE))
        self.kg[:] = self.volume * LOOSE

    def heap(self, kg):
        """A load as the ladder leaves it: settled, highest at the front, falling
        off to the door at the slope it was shaken to."""
        self.preload(kg)
        holds = np.minimum(CEILING, FACE / 2 + FRICTION * (LENGTH - DISTANCE))
        low, high = 0.0, HEIGHT + LENGTH
        if not kg or kg > holds.sum() * AREA * SETTLED:
            return  # nothing to shape, or more than stands like this
        for _ in range(40):
            crest = (low + high) / 2
            shape = np.clip(crest - VIBRATING * DISTANCE, 0, holds)
            enough = shape.sum() * AREA * SETTLED >= kg
            low, high = (low, crest) if enough else (crest, high)
        self.kg[:] = shape * (kg / shape.sum())
        self.volume[:] = self.kg / SETTLED

    def settle(self, equivalent_s):
        # Relax pore volume, never mass. Already dense clods cannot expand
        # under vibration. A stopped ladder adds no vibration.
        if equivalent_s > 0:
            self.volume -= np.maximum(0, self.volume - self.kg / SETTLED) * (
                -math.expm1(-equivalent_s / SETTLE_TIME)
            )

    def aim(self, angle, speed, incoming_kg=0.0, incoming_volume=0.0):
        """Approximate the front heap by a wedge with the same runout as
        material falling from the crest and rolling rearward at repose."""
        drop = max(0.0, LIP_Z + LIP_RADIUS - BASE - HEIGHT)
        # After landing, rearward momentum works against friction and grade.
        release = RELEASE * speed
        reach = release * math.sqrt(2 * drop / 9.81)
        friction = shaken_friction(speed)

        def wedge(mu):
            braking = 9.81 * (math.sin(angle) + mu * math.cos(angle))
            slide = release**2 / (2 * braking) if braking > 0 else 0
            landing = np.clip(RIM_X - LIP_X + reach + slide, 0, LENGTH)
            slope = max(0.0, math.tan(math.atan(mu) + angle))
            rear = (DISTANCE - INSET) * (HEIGHT * slope / (HEIGHT + landing * slope))
            return np.clip(rear, HEIGHT - CEILING, HEIGHT)

        # A compact wedge resists vibration while fines form a longer toe.
        # Recompute the blend from the load on the belt. Settling never
        # removes material that already lies beyond the incoming envelope.
        dense = firmness(self.kg.sum() + incoming_kg, self.volume.sum() + incoming_volume)
        self.rise = (1 - dense) * wedge(friction) + dense * wedge(DENSE_FRICTION)

    @property
    def room(self):
        return np.maximum(0, AREA * (HEIGHT - self.rise) - self.volume)

    @property
    def capacity_l(self):
        return self.liters + 1000 * self.room.sum()

    @property
    def full(self):
        return self.room.sum() < 1.0e-12

    def receive(self, kg, volume, angle, speed, lane=0.0):
        """Take in one scoop's load, dropped at lane across the belt. Returns
        the mass that no longer fits."""
        self.aim(angle, speed, kg, volume)
        if not kg:
            return 0.0

        # Belt motion can leave a separate heap behind the incoming wedge.
        remaining = self.room
        room = remaining.sum()
        if room <= 0:
            return kg
        if room <= volume:
            addition = remaining
        else:
            # Water-fill the section heights after removing the repose slope.
            # The lowest transformed sections share each increment equally.
            level = self.volume + self.rise * AREA
            ordered = np.sort(level)
            peak = np.min((volume + np.cumsum(ordered)) / np.arange(1, SECTIONS + 1))
            addition = np.maximum(0, peak - level)
            if not addition.any():
                # The delivered volume can fall below the resolution of
                # the section height on a nearly full belt.
                addition[np.argmin(level)] = volume
            addition *= volume / addition.sum()
        retained = min(volume, room)
        self._land(addition, speed, lane)
        self.volume += addition
        self.spread.fit(self.volume / AREA, CEILING)
        self.kg += addition * (kg / volume)
        self.intake_l += retained * 1000
        return kg * (1 - retained / volume)

    def _land(self, addition, speed, lane):
        """Where a scoop's load comes down across the belt, before it counts."""
        lane = lane + self.rng.normal(0, 0.25 * LANDING_M)
        profile = np.exp(-0.5 * ((Y - lane) / LANDING_M) ** 2) * self.rng.uniform(0.6, 1.4, len(Y))
        self.spread.add(self.volume, addition, profile / profile.sum())
        # Scoops empty just past the crest, on their way down.
        start = [LIP_X - 0.8 * LIP_RADIUS, lane, LIP_Z]
        self.falling.add(addition.sum(), start, RELEASE * speed, self.rng)

    def slide(self, pitch, roll, speed, dt, belt_speed=0.0, open_door=False):
        """Let the load give way where it is too steep for the way the hopper
        leans: pitch with its front down, roll with its left side up. The
        ladder shakes it at speed, and bumps tip it for a moment, now one way
        and now the other, as the robot drives at belt_speed. Returns the kg
        and m³ that slide out under an open door."""
        self.falling.move(self.surface, pitch, dt)
        if not self.volume.any():
            return 0.0, 0.0
        ride = bumpiness(belt_speed)
        friction = math.tan(max(0.0, math.atan(self.friction(speed)) - WOBBLE * ride))
        steps = max(1, round(dt / SLIDE_STEP_S))
        slopes = limits(friction, pitch)
        # Bonds hold a low face at the lip until bumps break them.
        rim = slopes[0] * PITCH / 2 + FACE * (1 - ride) if open_door else math.inf
        kg = volume = 0.0
        for _ in range(steps):
            height = self.volume / AREA
            moved = SLIDE_SHARE * excess(height, PITCH, *slopes)
            out = SLIDE_SHARE * np.clip(height[-1] - rim, 0, height[-1])
            if max(np.abs(moved).max(), out) < AT_REST_M:
                break
            self._flow(moved * AREA)
            if out > 0:
                kg += self.kg[-1] * out * AREA / self.volume[-1]
                volume += out * AREA
                self.kg[-1] *= 1 - out * AREA / self.volume[-1]
                self.volume[-1] -= out * AREA
        height = self.volume / AREA
        self.spread.level(height, friction, roll, steps)
        self.spread.fit(height, WALLS)
        return kg, volume

    def friction(self, speed):
        """The slope the load holds, by how firm it is and how the ladder
        shakes it."""
        dense = firmness(self.kg.sum(), self.volume.sum())
        return (1 - dense) * shaken_friction(speed) + dense * DENSE_FRICTION

    def push_on_door(self, pitch, speed, belt_speed):
        """The moment (N m) of the load against the shut door."""
        ride = bumpiness(belt_speed)
        # A face that stands by itself doesn't lean on the door.
        height = self.volume[-1] / AREA - FACE * (1 - ride)
        if height <= 0:
            return 0.0
        density = self.kg[-1] / self.volume[-1]
        return soil_push(height, density, self.friction(speed), WOBBLE * ride - pitch)

    def _flow(self, moved):
        """Move volumes on to the next section (+) or back from it (-)."""
        room = np.maximum(0, AREA * WALLS - self.volume)
        # Each section has two neighbours that may both send soil.
        moved = np.clip(moved, -0.5 * room[:-1], 0.5 * room[1:])
        source = np.arange(len(moved)) + (moved < 0)
        held = self.volume[source]
        density = np.divide(self.kg[source], held, out=np.zeros(len(moved)), where=held > 0)
        self.spread.flow(self.volume, moved)
        for bins, flux in ((self.volume, moved), (self.kg, moved * density)):
            bins[:-1] -= flux
            bins[1:] += flux

    def profile(self, along):
        """Height of the load at distances from the hopper's front, one column
        for each cell across the belt. Between two sections the belt has carried
        it on by travel."""
        height = self.volume[:, None] / AREA * self.spread.share * len(Y)
        shift = np.clip(self.travel / PITCH, -1, 1)
        # What is behind the first section as the belt draws it away.
        height = np.vstack([height[0] * (1 - max(0, shift)), height])
        at = np.asarray(along, float) / PITCH - 0.5 - shift + 1
        at = np.clip(at, 0, SECTIONS)
        i = np.minimum(at.astype(int), SECTIONS - 1)
        t = (at - i)[..., None]
        # Tipped, the load rises against the side panels.
        panel = np.interp(START + LENGTH - along, ALONG_X[::-1], WALLS[::-1])
        wall = np.where(along < INSET, HEIGHT - FRONT_SLOPE * (INSET - along), panel)
        return np.clip((1 - t) * height[i] + t * height[i + 1], 0, wall[..., None])

    def surface(self, x, y):
        """Height of the load over points in the hopper's frame."""
        rows = self.profile(np.clip(START + LENGTH - x, 0, LENGTH))
        column = np.clip(np.rint((y - Y[0]) / (Y[1] - Y[0])).astype(int), 0, len(Y) - 1)
        return BASE + rows[np.arange(len(rows)), column]

    def drive(self, rps, dt):
        return self.move(
            rps * BELT_DRIVE * dt if abs(rps) >= BELT_DEADZONE else 0.0, GATE_RATE * dt
        )

    def move(self, travel, limit_kg, angle=OPEN_ANGLE):
        """Advect both mass and volume. A restricted gate queues excess at
        the lip. Reverse travel packs the front without creating mass."""
        start = max(0.0, self.travel)
        self.travel += travel
        steps = math.trunc(self.travel / PITCH)
        self.travel -= steps * PITCH
        if travel <= 0:
            for _ in range(min(-steps, SECTIONS)):
                self._shift(False)
            return 0.0, 0.0

        # Release only what crosses the lip. A section reaching the last
        # bin exactly at the end of a pulse has yet to cross it.
        kg = volume = 0.0
        for i in range(steps + 1):
            remaining = PITCH - start
            span = remaining if i < steps else self.travel - start
            if span > 0 and self.kg[-1] > 0:
                mass, bulk = self._release(span, remaining, limit_kg - kg, angle)
                kg += mass
                volume += bulk
            if i < steps:
                self._shift(True)
                start = 0.0
        self.discharged_kg += kg
        return kg, volume

    def _shift(self, forward):
        self.spread.shift(self.volume, forward)
        for bins in (self.kg, self.volume):
            b = bins if forward else bins[::-1]
            last = b[-1]
            b[1:] = b[:-1]
            b[0] = 0
            b[-1] += last
        self._level(forward)

    def _level(self, forward):
        """A backed-up end fills adjacent sections before exceeding the wall."""
        order = range(SECTIONS - 1, 0, -1) if forward else range(SECTIONS - 1)
        for i in order:
            over = self.volume[i] - AREA * CEILING[i]
            if over > 0:
                j = i - 1 if forward else i + 1
                transfer = self.kg[i] * over / self.volume[i]
                self.spread.transfer(self.volume, i, j, over)
                self.volume[i] -= over
                self.volume[j] += over
                self.kg[i] -= transfer
                self.kg[j] += transfer

    def take_back(self, kg, volume):
        """Soil that reached the lip stays on the belt when the belt stops."""
        self.kg[-1] += kg
        self.volume[-1] += volume
        self.discharged_kg -= kg
        self._level(True)

    def _release(self, travel, remaining, limit_kg, angle):
        # As the hatch rotates its lower edge rises above the belt. Swept
        # cross-section limits volume, with the density of the exiting bin.
        opening = HEIGHT * (1 - math.cos(angle))
        # A backed-up lip fills more of the opening. Interpolate from the
        # nominal flowing section to a submerged gate at brim height.
        height = self.volume[-1] / AREA
        backed = max(0.0, height - opening) / max(HEIGHT - opening, 1e-12)
        fill = GATE_FILL + (1 - GATE_FILL) * min(1.0, backed)
        swept = travel * WIDTH * opening * fill
        exposed = self.kg[-1] * min(1.0, travel / remaining)
        kg = min(limit_kg, exposed, swept * self.kg[-1] / self.volume[-1])
        volume = self.volume[-1] * (kg / self.kg[-1])
        self.kg[-1] -= kg
        self.volume[-1] -= volume
        return kg, volume
