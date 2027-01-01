"""Points the LiDAR reports where there is nothing: blended echoes and dust.

Both were measured on the raw sweeps of KSC 2026 (docs/calibration.md, False points).

**Blended echoes.** A beam that grazes an edge gets an echo from it and one from
what lies behind. Less than about 0.8 m apart they reach the sensor as one, and it
reports a point between them. Most lie around the robot's own frame, where the
same beams graze it in every sweep; rocks and walls give a few more.

**Humps.** When the robot stands and lowers the running chain into the soil, or lifts
it out, the ground just ahead of the teeth seems to bubble up: soil thrown there is so
dense that the LiDAR takes its top for the ground. The hump stays at that place of the
arena, bubbling, whatever the robot does next. The deeper the teeth work and the faster
the chain runs, the larger it is. It outlasts the lift by some seconds and
is gone, and the ground is as it was. In the heavy condition they also rise while the
robot trenches on, which they hardly did at KSC.

**The haze** farther ahead, in digs and after them and when the robot backs up, is in dust.py.
"""

import numpy as np

from ..parameters import value

NONE, KSC, HEAVY = CONDITIONS = ('none', 'ksc', 'heavy')
STREAM = 741  # random stream of which beams blend and when humps rise
ERROR_CLASS = 9  # of the returns that are on nothing, in scene.scan's semantic
TICK_S = 0.05
EDGE = 3  # times the step on its other side that a step in the distance is an edge

NEAREST_GAP, FARTHEST_GAP = value('lidar_errors', 'blend_gap_m')
BLENDING, BLENDS = value('lidar_errors', 'blending')
BLEND_FROM, BLEND_TO = value('lidar_errors', 'blend_share')
BLEND_SIGNAL = value('lidar_errors', 'blend_signal')
LOWER_CHANCE, LIFT_CHANCE = value('lidar_errors', 'hump_chance')
AFTER_LOWER_S, AFTER_LIFT_S = value('lidar_errors', 'hump_delay_s')
LOWER_LASTS, LINGERS_S = value('lidar_errors', 'hump_lasts_s')
AHEAD_M, AHEAD_SPREAD_M = value('lidar_errors', 'hump_ahead_m')
ASIDE_M = value('lidar_errors', 'hump_aside_m')
HALF_LENGTH_M = value('lidar_errors', 'hump_half_length_m')
HALF_WIDTH_M = value('lidar_errors', 'hump_half_width_m')
HEIGHT_M = value('lidar_errors', 'hump_height_m')
BUBBLING, BUBBLE_HZ = value('lidar_errors', 'hump_bubbling')
BUBBLE_M = value('lidar_errors', 'hump_bubble_m')
USUAL_MPS, USUAL_DEPTH_M, LARGEST = value('lidar_errors', 'hump_strength')
ROUGHNESS_M = value('lidar_errors', 'hump_roughness_m')
HUMP_SIGNAL = value('lidar_errors', 'hump_signal')
# What a heavy condition multiplies: how readily beams blend, and the humps'
# number and height. And how many a minute rise while the robot trenches.
HEAVY_BLENDING, HEAVY_HUMPS, HEAVY_HEIGHT, TRENCHING_PER_MIN = value('lidar_errors', 'heavy')

TEETH_FRONT_M = value('footprint', 'teeth_extent_m')[1]
RISE_S, FADE_S = 0.5, 1.5  # that a hump takes to come up and to go
LOBES = 4  # that its outline is made of
SIDES = 1.5  # power of the way out in its profile: 1 runs out gently, 2 is flat on top
WAVES = 14  # that its bubbling is the sum of
THIN_M = 0.02  # a hump lower than this lets the beams through
STEPS = 40  # looked at along each beam's way through a hump
RUNNING_MPS = 0.05  # chain speed from which it throws soil
TURNING_RAD_PER_S = 0.01  # of the ladder's hinge
STANDING_MPS = 0.03
NEAR_M = 0.8  # from the teeth, for them to throw soil on a hump
WORKED_S = 6.0  # until what the ladder did before no longer counts
GROWS_S = 1.0  # that a hump takes to follow what the ladder throws on it


def beside(beams):
    """The two beams next to each in its own layer, by their rows in the table."""
    azimuth = np.arctan2(beams[:, 3], beams[:, 2])
    order = np.lexsort((azimuth, beams[:, 1]))
    layers = beams[order, 1]
    rows = np.empty((len(beams), 2), int)
    for layer in np.unique(layers):
        ring = order[layers == layer]
        rows[ring] = np.column_stack([np.roll(ring, 1), np.roll(ring, -1)])
    return rows


class Hump:
    """Dust that the LiDAR takes for a rise of the ground, at one place of the arena."""

    def __init__(self, rng, teeth, lasts, height=1.0, strength=1.0):
        """teeth: x, y and heading of the ladder's front in the arena. lasts: s, or None
        for as long as it is fed (let_go). strength: how much soil is thrown on it, 1 as
        usual at KSC."""
        self.age, self.lasts, self.strength = 0.0, lasts, strength
        self.height = height * rng.uniform(*HEIGHT_M)
        x, y, yaw = teeth
        self.course = np.array([[np.cos(yaw), np.sin(yaw)], [-np.sin(yaw), np.cos(yaw)]])
        middle = np.array([rng.normal(AHEAD_M, AHEAD_SPREAD_M), rng.normal(0, ASIDE_M)])
        self.middle = np.array([x, y]) + middle @ self.course
        half = np.array([rng.uniform(*HALF_LENGTH_M), rng.uniform(*HALF_WIDTH_M)])
        self.reach = 2 * half.max() * LARGEST ** (1 / 3)
        # Along and across the heading, from its middle.
        self.lobes = rng.uniform(-0.5, 0.5, (LOBES, 2)) * half
        self.half = half * rng.uniform(0.6, 1.0, (LOBES, 1))
        self.tops = rng.uniform(0.6, 1.0, LOBES)
        # Bubbles of all sizes, the small ones quicker.
        size = np.exp(rng.uniform(*np.log(BUBBLE_M), WAVES))
        turn = rng.uniform(0, 2 * np.pi, WAVES)
        self.waves = 2 * np.pi / size * np.array([np.cos(turn), np.sin(turn)])
        self.pace = 2 * np.pi * BUBBLE_HZ * rng.normal(0, 1, WAVES) * BUBBLE_M[1] / size
        self.phase = rng.uniform(0, 2 * np.pi, WAVES)

    @property
    def over(self):
        return self.lasts is not None and self.age >= self.lasts

    @property
    def share(self):
        """Of its full height that it has reached."""
        left = np.inf if self.lasts is None else self.lasts - self.age
        return float(np.clip(min(self.age / RISE_S, left / FADE_S), 0, 1))

    def feed(self, strength, dt):
        """Soil thrown harder than before makes it larger."""
        self.strength += max(0.0, strength - self.strength) * min(1.0, dt / GROWS_S)

    def let_go(self, lingers):
        """Nothing more is thrown on it: it goes in so many seconds."""
        self.lasts = self.age + lingers

    def above(self, x, y):
        """How far it stands over the ground at points of the arena."""
        dx, dy = x - self.middle[0], y - self.middle[1]
        (c, s), _ = self.course
        # Its volume goes with the soil in it, so each of its sizes with the cube root.
        size = max(self.strength, 1e-3) ** (1 / 3)
        along, across = (c * dx + s * dy) / size, (c * dy - s * dx) / size
        top = np.zeros(np.shape(x))
        for (at, aside), (long, wide), height in zip(self.lobes, self.half, self.tops, strict=True):
            away = ((along - at) / long) ** 2 + ((across - aside) / wide) ** 2
            np.maximum(top, height * np.exp(-0.5 * away**SIDES), out=top)
        inside = top > 0.05
        waves = np.outer(along[inside], self.waves[0]) + np.outer(across[inside], self.waves[1])
        waves = np.cos(waves + self.pace * self.age + self.phase).sum(axis=1)
        top[inside] *= np.maximum(0, 1 + BUBBLING * np.sqrt(2 / WAVES) * waves)
        return size * self.height * self.share * top


class LidarErrors:
    """What one sensor gets wrong over a run, sweep by sweep."""

    def __init__(self, rng, condition, dust=None):
        """dust: the haze over the arena (dust.Dust), if there is to be any."""
        if condition not in CONDITIONS:
            raise ValueError(f'lidar errors: {condition!r} is not one of {", ".join(CONDITIONS)}')
        heavy = condition == HEAVY
        self.rng, self.condition, self.dust = rng, condition, dust
        self.blending = BLENDING * (HEAVY_BLENDING if heavy else 1)
        self.often = HEAVY_HUMPS if heavy else 1
        self.height = HEAVY_HEIGHT if heavy else 1
        self.trenching_per_s = TRENCHING_PER_MIN / 60 if heavy else 0
        self.humps = []
        self.move = self.fed = None  # of the ladder in the soil, and the hump a lift feeds
        self.due = None  # s until a move raises its hump
        self.worked = 0.0  # the strongest it threw lately
        self.used, self.angle = False, None
        self.beams = None

    def fit(self, beams):
        """Get ready for a table of beams, the first time it is used."""
        self.beams, self.beside = beams, beside(beams)
        count = len(beams)
        # The beams that graze an edge just so stay the same while it does.
        self.graze = self.rng.random(count)
        self.share = self.rng.uniform(BLEND_FROM, BLEND_TO, count)

    def disturb(self, beams, distance, signal, sweep, reflective):
        """Move the returns that go wrong in one sweep, in place, and say which.
        distance is inf where a beam met nothing. sweep: where the beams run over the
        ground (Sweep). reflective: which ones ended on a reflector."""
        if self.beams is not beams:
            self.fit(beams)
        wrong = self.blend(distance, signal)
        for hump in self.humps:
            if hump.share > 0:
                wrong |= self.cover(hump, distance, signal, sweep)
        if self.dust:
            wrong |= self.dust.veil(distance, signal, sweep, spared=wrong | reflective)
        return wrong

    def blend(self, distance, signal):
        rng = self.rng
        sides = distance[self.beside]
        nearer = sides.min(axis=1)
        with np.errstate(invalid='ignore'):  # inf less inf, where the sky is
            gap = distance - nearer
            # Level ground far away also steps back from beam to beam, but evenly.
            edge = gap > EDGE * abs(distance - sides.max(axis=1))
            # The closer the two echoes, the harder to tell apart.
            prone = self.graze < self.blending * (1 - gap / FARTHEST_GAP)
        blended = edge & prone & (gap > NEAREST_GAP) & (rng.random(len(gap)) < BLENDS)
        distance[blended] = (nearer + self.share * gap)[blended]
        signal[blended] = rng.uniform(*BLEND_SIGNAL, blended.sum())
        return blended

    def stir(
        self, dt, chain_mps, angle, depth, laden, speed, teeth, offloaded=(0.0, None), trails=()
    ):
        """A tick of the ladder: its chain's speed, its hinge's angle, how deep the teeth
        are in the ground (m) and whether the scoops carry soil; the robot's speed over
        the ground, and the teeth's place in the arena (Hump). offloaded: the soil that
        left the hopper meanwhile (kg), and where. trails: where the tracks leave the
        soil (treads.trails)."""
        strength = min(LARGEST, abs(chain_mps) / USUAL_MPS * max(0.0, depth) / USUAL_DEPTH_M)
        for hump in self.humps:
            hump.age += dt
        if self.humps and np.hypot(*(self.humps[-1].middle - teeth[:2])) < NEAR_M:
            self.humps[-1].feed(strength, dt)
        self.humps = [hump for hump in self.humps if not hump.over]
        self.used |= laden  # a clean ladder at the start of a run throws nothing
        turned = 0.0 if self.angle is None else (angle - self.angle) / dt
        self.angle = angle
        running = self.used and abs(chain_mps) > RUNNING_MPS
        move = np.sign(turned) if running and abs(turned) > TURNING_RAD_PER_S else 0
        # A lift that began in the soil goes on when the teeth are out of it.
        if move and depth <= 0 and not (move < 0 and self.move == move):
            move = 0
        if move != self.move:
            self.begin(move)
        digging = running and laden and depth > 0 and not move
        if self.trenching_per_s and digging and self.rng.random() < self.trenching_per_s * dt:
            self.raise_hump(teeth, lift=False, strength=strength)
        if self.due is not None:
            self.due -= dt
            if self.due <= 0:
                self.due = None
                if abs(speed) < STANDING_MPS:
                    # Coming out, the teeth bring up what they cut at the bottom.
                    self.raise_hump(teeth, move < 0, max(strength, self.worked))
        self.worked = max(strength, self.worked - dt / WORKED_S)
        if self.dust:
            works = running and (depth > 0 or move < 0)
            self.dust.stir(dt, chain_mps if works else 0.0, teeth, offloaded, trails)

    def begin(self, move):
        """The ladder goes down into the soil (1), comes up out of it (-1) or neither."""
        rng = self.rng
        self.move = move
        if self.fed:
            self.fed.let_go(rng.uniform(*LINGERS_S))
            self.fed = None
        self.due = None
        if move:
            chance, delay = (
                (LOWER_CHANCE, AFTER_LOWER_S) if move > 0 else (LIFT_CHANCE, AFTER_LIFT_S)
            )
            if rng.random() < chance * self.often:
                self.due = rng.uniform(*delay)

    def raise_hump(self, teeth, lift, strength=1.0):
        """Where the teeth are now. In a lift it lasts until the ladder stops and longer."""
        middle, spread = LOWER_LASTS
        lasts = None if lift else middle * np.exp(self.rng.normal(0, spread))
        self.humps.append(Hump(self.rng, teeth, lasts, self.height, strength))
        if lift:
            self.fed = self.humps[-1]

    def cover(self, hump, distance, signal, sweep):
        """Stop the beams that come down on a hump at its top."""
        met = sweep.near(hump.middle, hump.reach, distance)
        if not len(met):
            return np.zeros(len(distance), bool)
        # The way of each beam over the hump, from the sensor on.
        start, end = sweep.over(met, hump.middle, hump.reach, distance)
        along = start[:, None] + (end - start)[:, None] * np.linspace(0, 1, STEPS)
        x, y, height = sweep.at(met, along)
        top = hump.above(x, y)
        under = (height < top) & (top > THIN_M)
        first = under.argmax(axis=1)
        hit = under.any(axis=1)
        step = np.arange(len(met)), first
        before = np.arange(len(met)), np.maximum(first - 1, 0)
        # Between the last point over it and the first one in it.
        gone, left = (height - top)[before], (top - height)[step]
        share = np.clip(gone / np.maximum(gone + left, 1e-9), 0, 1)
        stop = along[before] + share * (along[step] - along[before])
        stop += self.rng.normal(0, ROUGHNESS_M, len(met))
        hit &= stop < distance[met]
        stopped = np.zeros(len(distance), bool)
        stopped[met[hit]] = True
        distance[met[hit]] = stop[hit]
        signal[met[hit]] = self.rng.uniform(*HUMP_SIGNAL, hit.sum())
        return stopped


class Sweep:
    """Where the beams of a sweep run over the arena, and how high over the ground."""

    def __init__(self, origins, directions, ground):
        """ground: its heights at x, y."""
        self.origins, self.directions, self.ground = origins, directions, ground

    def near(self, middle, reach, distance):
        """The beams that pass within reach of a place before they end."""
        start, end = self.over(slice(None), middle, reach, distance)
        return np.flatnonzero(end > start)

    def over(self, beams, middle, reach, distance):
        """How far along the beams come within reach of a place, and leave it or end."""
        start, course = self.origins[beams, :2] - middle, self.directions[beams, :2]
        square = np.maximum((course**2).sum(axis=1), 1e-9)
        nearest = -(start * course).sum(axis=1) / square
        aside = (start**2).sum(axis=1) - nearest**2 * square
        half = np.sqrt(np.maximum(reach**2 - aside, 0) / square)
        return np.maximum(nearest - half, 0), np.minimum(nearest + half, distance[beams])

    def at(self, beams, along):
        """x and y of points along the beams, and their height over the ground."""
        points = self.origins[beams, None] + along[..., None] * self.directions[beams, None]
        x, y, z = np.moveaxis(points, -1, 0)
        return x, y, z - self.ground(x, y)
