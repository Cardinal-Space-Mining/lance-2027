"""One mass store per visible scoop. Both soil backends start from these same cuts."""

from dataclasses import dataclass

import numpy as np

from ..parameters import PARAMETERS, value
from ..robot.moving_cad import LADDER, NUM_SCOOPS, SCOOP_Y, bald, circuit
from . import contacts, hopper, packing
from .chassis import COMPACT_SPRING, LOOSE_SPRING, METRES_PER_MOTOR_REV, G
from .ground import (
    AREA,
    CELL,
    COMPACT_DENSITY,
    COMPACT_REPOSE_SLOPE,
    FLOOR,
    LOOSE_REPOSE_SLOPE,
    local,
)
from .hopper import CREST_KEEP, CUT_KEEP, crumble
from .mechanism import CHAIN_SPEED, DENSITY, PIVOT, pitch_for_depth

RADIUS = value('excavation', 'impact_radius_m')
HALF_WIDTH = value('cutter', 'drum_half_width_m')
SCOOP_DEPTH, *_ = value('motion', 'stand_in_parts')['scoop']
BUCKET_M3 = value('excavation', 'bucket_volume_l') / 1000
FILL_M3 = BUCKET_M3 * value('excavation', 'fill_fraction')
OVERFLOW_EXIT = value('excavation', 'overflow_exit')
THROW = value('excavation', 'throw_fraction')
# What scoops that only touch the soil throw ahead, for robots known to do it.
FLING, FLING_DEPTH, FLING_SPEED = (
    PARAMETERS['excavation'].get('fling', {}).get('value', (THROW, 1.0, 1.0))
)
REFILL = value('excavation', 'refill_m')
POUR_WIDTH = value('excavation', 'pour_half_width_m')
# The lower front edge of the ladder's cover (x, z from the hopper's hinge), if it has one.
COVER_EDGE = PARAMETERS['excavation'].get('cover_edge_m', {}).get('value')
# Foot of the hopper's front wall (x, z from the hinge) and half its width, if known.
FRONT = PARAMETERS['excavation'].get('hopper_front_m', {}).get('value')
REDUCTION = value('excavation', 'gear_ratio')
DRIVE = value('excavation', 'drive_radius_m')
EFFICIENCY = value('excavation', 'efficiency')
TRACK_EFFICIENCY = value('power', 'track_efficiency')
TRACK_KT = value('power', 'track_kt')
KT = value('excavation', 'motor_kt')
LIFT = value('excavation', 'lift_n_per_amp')
LIFT_LIMIT = value('excavation', 'lift_limit_n')
LIMIT = value('excavation', 'chain_limit_a')
IDLE = value('excavation', 'idle_current_a')
COVER_MOUTH = value('excavation', 'cover_mouth_m')
SHEARED, RIVETS = value('excavation', 'scoop_rivets')
CATCHES, SCOOP_DRAG, WEDGES, COMES_OFF = value('excavation', 'loose_scoop')
DRIVE_SLIP_S = value('excavation', 'drive_slip_s')
DEADZONE = value('actuation', 'trencher_deadzone_rps')
# Rankine's passive pressure of soil that slides at these slopes.
LOOSE_PASSIVE, FIRM_PASSIVE = (
    (np.hypot(1, slope) + slope) ** 2 for slope in (LOOSE_REPOSE_SLOPE, COMPACT_REPOSE_SLOPE)
)
YIELD = value('soil', 'passive_push_m')
SMOOTH_PASSES = 6
WALL, STANDS = 2 * CELL, 1e3  # beside the scoops, and the slope that never slides
EDGE_PRESS = value('soil', 'edge_press')
STIRRED = value('soil', 'stirred_density_kg_per_m3')
AGITATION = value('soil', 'chain_agitation_m')
_, _, _, START, _, EDGES = circuit(LADDER)
LENGTH = EDGES[-1]
PITCH = LENGTH / NUM_SCOOPS
LANES = np.resize(SCOOP_Y, NUM_SCOOPS)
ACROSS = np.linspace(-0.9, 0.9, 7) * HALF_WIDTH
AHEAD = np.array([0.02, 0.05, 0.08])  # m, the soil that a push on the face moves
TIP_X, TIP_Z, PULLEY = LADDER[-1]
HINGE_X, HINGE_Z = PIVOT[0], PIVOT[2] + value('cad', 'origin_offset_m')  # over the soles


def tip_x(angle):
    return PIVOT[0] + TIP_X * np.cos(angle) + TIP_Z * np.sin(angle)


BOTTOM, COVER, CREST = range(3)  # where something happens to a scoop


def crossings(chain, travel, angle):
    """Scoops that pass the bottom of the cut, the mouth of the ladder's cover
    and the crest, along the same clockwise loop as moving_cad.loop."""
    bottom = EDGES[2] + PULLEY * (START[1] + np.pi / 2 - angle)
    cover = EDGES[2] - COVER_MOUTH
    crest = LADDER[0][2] * (START[0] - np.pi / 2 - angle)
    for place, station in ((BOTTOM, bottom), (COVER, cover), (CREST, crest)):
        first = int(np.floor((chain + station) / PITCH)) + 1
        last = int(np.floor((chain + travel + station) / PITCH))
        for i in range(first, last + 1):
            yield (i * PITCH - station - chain) / travel, i % NUM_SCOOPS, place


def chain_pull(amps):
    """The pull (N) on the chain that a current of its motor gives."""
    return amps * KT * REDUCTION * EFFICIENCY / DRIVE


@dataclass
class Load:
    forward_n: float = 0.0
    upward_n: float = 0.0
    torque_nm: float = 0.0
    current_a: float = 0.0
    stalled: bool = False
    lifting_a: float = 0.0
    bite_a: float = 0.0
    stone_a: float = 0.0  # what stones, and scoops they loosened, add
    phase: float = 1.0

    def motor_loads(self):
        """Additional stator amps in MotorBank channel order."""
        track = self.forward_n * METRES_PER_MOTOR_REV / (4 * np.pi * TRACK_EFFICIENCY * TRACK_KT)
        return track, track, self.upward_n / LIFT, self.torque_nm / KT, 0.0


class Ladder:
    def __init__(self):
        self.buckets = np.zeros(NUM_SCOOPS)
        self.volumes = np.zeros(NUM_SCOOPS)
        self.recut_kg = 0.0
        self.thrown_kg = 0.0
        self.load = Load()
        # Lately: what a pass of a scoop takes off the face, the share of it that was never moved,
        # and how the soil's pull splits into holding the robot back and lifting its nose.
        self.slice_m, self.firm, self.lean = 0.0, 1.0, (1.0, 0.0)
        self.center_m = tip_x(0.0)
        # Scoops that a stone knocked loose, those of them that still hang on by
        # one rivet, and those of these that rub on the cover on their way up.
        self.missing = bald()
        self.torn = np.zeros(NUM_SCOOPS, bool)
        self.hanging = np.zeros(NUM_SCOOPS, bool)
        self.caught = np.zeros(NUM_SCOOPS, bool)
        self.wedged = False  # one of them jams the chain until it is reversed
        self.off_drive = False  # the belt slid off the cage that drives it
        self.dug_kg = self.spill_kg = self.overflow_kg = 0.0

    def at_nose(self, u, v):
        """Whether the scoops pass there, in body coordinates, on their way
        round the end of the ladder."""
        return (abs(u - self.center_m) < RADIUS + SCOOP_DEPTH) & (abs(v) < HALF_WIDTH)

    def blocked_downstroke(self, a, depth):
        """A stationary tooth row can compress the surface but cannot scoop."""
        *_, soft, hard = self.contact(a, a.pose, depth)
        force = soft.sum() * LOOSE_SPRING + hard.sum() * COMPACT_SPRING
        return force > LIFT_LIMIT or np.any(soft + hard > packing.MIX)

    def step(self, a, previous, old_depth, rps, dt, limit_a=LIMIT):
        speed = CHAIN_SPEED if rps is None else 2 * np.pi * DRIVE * rps / REDUCTION
        if rps is not None and abs(rps) < DEADZONE:
            speed = 0.0
        a.rig.chain_speed = 0.0
        waiting = speed == 0 and self.load.stalled and a.cut_depth >= old_depth
        previous_load = self.load
        self.load = Load()
        self.center_m = tip_x(a.rig.angle)
        if a.cut_depth:
            # Uncut material supports the whole nose between scoop events,
            # even when stopped. Use the same column springs as the hull.
            _, _, _, _, soft, hard = self.contact(a, a.pose, a.cut_depth)
            if waiting and (soft.any() or hard.any()):
                # MotorBank can report zero velocity under current limit.
                # Only hold the jam while the nose remains in the face.
                self.load = previous_load
                return
            self.load.upward_n = float(soft.sum() * LOOSE_SPRING + hard.sum() * COMPACT_SPRING)
        if self.off_drive:
            return  # the motor turns without the belt
        if speed <= 0:
            # Reverse returns loaded buckets to the face, never to the hopper.
            if speed < 0:
                self.reverse(a, speed, dt)
            return
        travel = speed * dt
        # Potential energy of the material being raised per metre of chain.
        rise = (LADDER[0][1] - TIP_Z) * np.cos(a.rig.angle) + (TIP_X - LADDER[0][0]) * np.sin(
            a.rig.angle
        )
        tension = self.buckets.sum() * G * rise / (LENGTH / 2)
        self.load.lifting_a = tension * DRIVE / (REDUCTION * EFFICIENCY * KT)
        if previous_load.phase < 1 and not previous_load.stalled:
            self.load.phase = previous_load.phase + travel / PITCH
            if self.load.phase < 1:
                self.load.bite_a = previous_load.bite_a
        drag = self.drag() + contacts.scoops_on_rock(a)
        self.load.stone_a = drag / chain_pull(1.0)
        self.set_load(tension + drag, limit_a)
        if self.load.stalled:
            self.force(a, dt)
            return
        start = a.rig.chain
        a.rig.chain_speed = speed
        a.rig.bin.aim(a.rig.angle - np.arctan(a.grade[0]), speed)
        for fraction, i, place in sorted(crossings(start, travel, a.rig.angle)):
            if self.missing[i]:
                continue
            if place == COVER and self.hanging[i]:
                self.go_under(a, i)
            if place == BOTTOM and a.cut_depth and not self.torn[i]:
                pose = previous + fraction * (a.pose - previous)
                depth = old_depth + fraction * (a.cut_depth - old_depth)
                self.load.phase = (1 - fraction) * travel / PITCH
                self.load.bite_a = 0.0
                self.bite(a, i, pose, depth, tension + drag, limit_a)
                if self.load.stalled:
                    self.stop(a, start, fraction, travel)
                    return
            elif place == CREST and a.stones:
                a.stones.tip_out(a, i, LANES[i])
                self.come_out(a, i)
            if place == CREST and self.buckets[i]:
                kg = self.buckets[i]
                bulk = crumble(kg, self.volumes[i], CREST_KEEP)
                overflow = a.rig.bin.receive(
                    kg, bulk, a.rig.angle - np.arctan(a.grade[0]), speed, LANES[i]
                )
                self.buckets[i] = self.volumes[i] = 0.0
                if overflow:
                    self.overflow_kg += overflow
                    self.spill_over(a, overflow, bulk * overflow / kg)
        a.rig.bin.settle(travel / CHAIN_SPEED)
        a.rig.chain = start + travel

    @staticmethod
    def stop(a, start, fraction, travel):
        """The chain stops with the blocked scoop immediately before contact, to
        be tried again."""
        a.rig.bin.settle(fraction * travel / CHAIN_SPEED)
        a.rig.chain_speed = 0.0
        a.rig.chain = (
            np.nextafter(start + fraction * travel, -np.inf) - np.finfo(float).eps * LENGTH
        )

    def reverse(self, a, speed, dt):
        """What the scoops carry falls out of them, back into the trench."""
        travel = speed * dt
        end = a.rig.chain + travel
        front = self.center_m + RADIUS
        self.caught[:] = self.wedged = False
        for _, i, place in crossings(end, -travel, a.rig.angle):
            if place == BOTTOM and a.stones:
                a.stones.let_go(a, i, front)
            if place == BOTTOM and self.buckets[i]:
                self.spill_kg += self.buckets[i]
                self.return_soil(a, self.buckets[i], self.volumes[i])
                self.volumes[i] = 0
                self.buckets[i] = 0
        a.rig.bin.settle(-travel / CHAIN_SPEED)
        a.rig.chain = end
        a.rig.chain_speed = speed

    # --- Loose scoops ----------------------------------------------------------

    def drag(self):
        """What loose scoops that rub on the ladder's cover add to the pull on
        the chain as it runs up (N)."""
        jam = 2 * chain_pull(LIMIT) if self.wedged else 0.0
        return SCOOP_DRAG * self.caught.sum() + jam

    def strike(self, a, i, pull):
        """A scoop that pulls hard at a stone may lose all but one of its
        rivets, and hangs by that."""
        strength = (pull - RIVETS) / (LIFT_LIMIT - RIVETS)
        if strength <= 0 or not a.stones.breaks or a.stones.rng.random() >= SHEARED * strength:
            return
        self.torn[i] = self.hanging[i] = True
        if self.buckets[i]:
            self.spill_kg += self.buckets[i]
            self.throw(a, self.buckets[i], self.volumes[i], False)
            self.buckets[i] = self.volumes[i] = 0

    def go_under(self, a, i):
        """A loose scoop reaches the ladder's cover. It slips under, catches and
        rubs all the way up, or wedges and jams the chain."""
        rng = a.stones.rng
        self.caught[i] = rng.random() < CATCHES
        self.wedged |= bool(self.caught[i]) and rng.random() < WEDGES

    def come_out(self, a, i):
        """The last rivet of a scoop that rubbed on the cover may give way."""
        if self.caught[i]:
            self.caught[i] = False
            self.hanging[i] = a.stones.rng.random() >= COMES_OFF

    def force(self, a, dt):
        """Whoever drives a chain on that a loose scoop jams may pull the belt
        off its drive, for the rest of the run."""
        if self.wedged and a.stones.rng.random() < dt / DRIVE_SLIP_S:
            self.off_drive = True

    def set_load(self, tension, limit_a):
        torque = tension * DRIVE / (REDUCTION * EFFICIENCY)
        self.load.torque_nm = max(self.load.torque_nm, torque)
        demand = IDLE + self.load.torque_nm / KT
        self.load.current_a = min(demand, limit_a)
        self.load.stalled = bool(demand >= limit_a)

    @staticmethod
    def contact(a, pose, depth, i=None):
        """What the scoops (of one lane) overlap with: where, how much loose and firm soil."""
        x, y, yaw = pose
        center = tip_x(pitch_for_depth(depth))
        col = round((x + center * np.cos(yaw)) / CELL)
        row = round((y + center * np.sin(yaw)) / CELL)
        n = int(np.ceil(np.hypot(RADIUS, HALF_WIDTH) / CELL)) + 1
        s = np.s_[max(0, row - n) : row + n + 1, max(0, col - n) : col + n + 1]
        u, v = local(a.X[s] - x, a.Y[s] - y, yaw)
        dx = u - center
        lane = True if i is None else ((v >= 0) if LANES[i] > 0 else (v < 0))
        mask = lane & (abs(v) < HALF_WIDTH) & (abs(dx) < RADIUS) & ~a.fixed[s]
        z, loose = a.z[s], a.loose[s]
        plane = a.base[2] + a.grade[0] * u[mask] + a.grade[1] * v[mask]
        arc = np.sqrt(RADIUS**2 - dx[mask] ** 2)
        floor = np.maximum(FLOOR, plane - depth + RADIUS - arc)
        d = np.maximum(0, z[mask] - floor)
        soft = packing.removed(loose[mask], d, z[mask] - FLOOR)
        hard = d - soft
        return s, mask, dx[mask], arc, soft, hard

    def resistance(self, a, s, mask, pose, depth, soft, hard):
        """The pull (N) of the soil on the chain: the passive pressure (Rankine) of what stands
        ahead of the scoops, by its height over their lowest point, however fast they go at it. A
        push of YIELD builds it up: scoops that go round in their own cut feel nothing."""
        high, d = self.face(a, pose, depth), soft + hard
        # The grid gives a pass a whole cell or none, so what they take is a mean of some passes.
        slice_m = d.sum() * AREA / (HALF_WIDTH * max(high.mean(), CELL))
        self.slice_m += (slice_m - self.slice_m) / SMOOTH_PASSES
        if d.any():
            # Soil that was moved before lies on top. It has packed again, but not as firmly.
            moved = a.damage[s][mask] + (1 - packing.RATIO) * a.loose[s][mask]
            firm = np.minimum(hard, np.maximum(0, d - moved)).sum() / d.sum()
            self.firm += (firm - self.firm) / SMOOTH_PASSES
        # The firm soil lies at the bottom, where the pressure is highest.
        passive = FIRM_PASSIVE + (LOOSE_PASSIVE - FIRM_PASSIVE) * (1 - self.firm) ** 2
        weight = (STIRRED + (COMPACT_DENSITY - STIRRED) * self.firm) * G
        grip = packing.COHESION * self.firm
        pressure = 0.5 * passive * weight * high**2 + 2 * grip * np.sqrt(passive) * high
        return 2 * HALF_WIDTH * float(pressure.mean()) * min(1.0, self.slice_m / YIELD)

    def bite(self, a, i, pose, depth, tension, limit_a):
        s, mask, dx, arc, soft, hard = self.contact(a, pose, depth, i)
        d = soft + hard
        stone, stone_pull, broke_loose = None, 0.0, False
        if a.stones:
            center = tip_x(pitch_for_depth(depth))
            stone, stone_pull, broke_loose = a.stones.meet(a, LANES[i], pose, depth, center)
        z, loose = a.z[s], a.loose[s]
        # The scoops drag the soil along their arc, forward at the bottom and up in front, so it
        # holds the robot back and pulls its nose down. It also presses against their edges, away
        # from the axis.
        pull = self.resistance(a, s, mask, pose, depth, soft, hard)
        if d.any():
            ahead, down = np.maximum(dx, 0) / RADIUS, arc / RADIUS
            self.lean = (
                float(d @ (down + EDGE_PRESS * ahead) / d.sum()),
                float(d @ (EDGE_PRESS * down - ahead) / d.sum()),
            )
        self.load.forward_n = max(self.load.forward_n, pull * self.lean[0])
        self.load.upward_n = max(self.load.upward_n, min(pull * self.lean[1], 0.99 * LIFT_LIMIT))
        self.load.bite_a = pull * DRIVE / (REDUCTION * EFFICIENCY * KT)
        if stone is not None:
            self.strike(a, i, stone_pull)
        self.load.forward_n = max(self.load.forward_n, stone_pull)
        self.load.stone_a += stone_pull / chain_pull(1.0)
        self.set_load(tension + pull + stone_pull, limit_a)
        if self.load.stalled:
            return
        if broke_loose:
            a.stones.dig_up(a, stone, i, center + RADIUS)
        if self.torn[i] or not d.any():
            return
        kg = (soft.sum() * DENSITY + hard.sum() * COMPACT_DENSITY) * AREA
        mass = soft * packing.RATIO + hard
        remaining = z[mask] - FLOOR - (1 - packing.RATIO) * loose[mask] - mass
        packing.extract(a.damage[s], mask, mass, remaining)
        self.recut_kg += (
            packing.extract(a.returned[s], mask, mass, remaining).sum() * AREA * COMPACT_DENSITY
        )
        z[mask] -= d
        loose[mask] -= soft
        cut = mask.copy()
        cut[mask] = d > 0
        a.finish.scrape(s, cut, z[cut])
        a.peak[s][mask] = np.where(d > 0, 0, a.peak[s][mask])
        a.repose[s][mask] = a.undisturbed_repose[s][mask]
        self.dug_kg += kg
        bulk = crumble(kg, d.sum() * AREA, CUT_KEEP)
        # Free grains leave the rotating nose even before the hopper fills.
        # Scale shedding by centrifugal acceleration relative to nominal.
        # Without a face of soil ahead to hold it, more of the bite flies off.
        shallow = 0.0
        if FLING > THROW:
            shallow = max(0.0, 1 - self.face(a, pose, depth).mean() / FLING_DEPTH)
        fraction = THROW + (FLING - THROW) * shallow
        # Round the lower pulley soil is pressed outwards harder than its weight. The face ahead
        # holds in what a scoop takes from it. What it takes below or behind, as it does when the
        # robot backs up, flies out ahead.
        held = d[dx > 0].sum() / d.sum()
        fraction = 1 - (1 - fraction) * held
        fraction = min(1.0, fraction * (a.rig.chain_speed / CHAIN_SPEED) ** 2)
        if self.gap(a) < CELL:
            fraction = 0.0  # it flies against the inside of the ladder's cover
        # The rest shakes out of the scoop on its way up: some of it down the
        # inside of the ladder's cover, some back into the trench. Each spot is
        # cut some thirty times in passing, so a share of every bite would not
        # limit what the scoops bring up.
        pocket = min(1 - fraction, max(0.0, FILL_M3 - self.volumes[i]) / bulk)
        self.buckets[i] += kg * pocket
        self.volumes[i] += bulk * pocket
        self.spill_kg += kg * (1 - pocket)
        if fraction:
            self.thrown_kg += kg * fraction
            self.throw(a, kg * fraction, bulk * fraction, False, shallow)
        rejected = 1 - pocket - fraction
        if rejected > 0:
            # A loose layer stays behind on the cut, no thicker than the scoops leave it.
            rejected *= 1 - self.leave_behind(a, depth, kg * rejected, bulk * rejected)
            if rejected > 1e-9:
                self.pour(a, kg * rejected, bulk * rejected)

    @staticmethod
    def face(a, pose, depth):
        """How high the soil just ahead of the scoops stands over their lowest point (m), at some
        places across their way."""
        x, y, yaw = pose
        u, v = np.meshgrid(tip_x(pitch_for_depth(depth)) + RADIUS + AHEAD, ACROSS)
        row = np.rint((y + u * np.sin(yaw) + v * np.cos(yaw)) / CELL).astype(int)
        col = np.rint((x + u * np.cos(yaw) - v * np.sin(yaw)) / CELL).astype(int)
        rows, cols = a.z.shape
        soil = a.z[row.clip(0, rows - 1), col.clip(0, cols - 1)]
        floor = a.base[2] + a.grade[0] * u + a.grade[1] * v - depth
        return np.maximum(0.0, (soil - floor).mean(1))

    @staticmethod
    def over_soles(a, x, z):
        """A place on the hopper, from its hinge, as it stands over the soles (x, z)."""
        c, d = np.cos(a.rig.angle), np.sin(a.rig.angle)
        return HINGE_X + x * c + z * d, HINGE_Z - x * d + z * c

    def gap(self, a):
        """How high the front edge of the ladder's cover hangs over the soil ahead of it (m)."""
        if not COVER_EDGE:
            return np.inf
        x, z = self.over_soles(a, *COVER_EDGE)
        u, v = np.meshgrid(x + CELL, np.linspace(-POUR_WIDTH, POUR_WIDTH, 7))
        pose_x, pose_y, yaw = a.pose
        row = np.rint((pose_y + u * np.sin(yaw) + v * np.cos(yaw)) / CELL).astype(int)
        col = np.rint((pose_x + u * np.cos(yaw) - v * np.sin(yaw)) / CELL).astype(int)
        rows, cols = a.z.shape
        soil = a.z[row.clip(0, rows - 1), col.clip(0, cols - 1)]
        return np.maximum(0, a.base[2] + a.grade[0] * u + a.grade[1] * v + z - soil).mean()

    def pour(self, a, kg, volume, stirred=True):
        """Soil that finds no room in the scoops or the hopper slides down inside the cover. As
        much leaves under its front edge as fits through the gap there while a scoop passes. The
        rest, or all of it backing up, stays in the trench."""
        out = 0.0
        if a.chassis.speed >= 0:
            _, slowest, fastest, _ = OVERFLOW_EXIT
            rate = self.gap(a) * POUR_WIDTH * (slowest + fastest)  # m3/s
            out = min(1.0, rate * PITCH / max(volume * a.rig.chain_speed, 1e-12))
        if out > 0:
            self.throw(a, kg * out, volume * out, True)
        if out < 1:
            self.return_soil(a, kg * (1 - out), volume * (1 - out), stirred)

    def spill_over(self, a, kg, volume):
        """Soil that the hopper has no room for slides down its front wall and lands behind the
        ladder, and beside it where the wall is wider."""
        if not FRONT:
            self.pour(a, kg, volume, stirred=False)
            return
        n = max(1, round(kg / DENSITY / CELL**3))
        foot_x, foot_z, half_width = FRONT
        x, z = self.over_soles(a, foot_x, foot_z)
        run, fall = foot_x - LADDER[0][0], LADDER[0][1] - foot_z
        steep = np.arctan2(fall, run) + a.rig.angle
        push = max(0.0, np.sin(steep) - LOOSE_REPOSE_SLOPE * np.cos(steep))
        speed = np.sqrt(2 * G * push * np.hypot(run, fall))
        p = np.empty((n, 9))
        side = a.rig.rng.uniform(-half_width, half_width, n)
        velocity = [speed * np.cos(steep) + a.chassis.speed, 0.0, -speed * np.sin(steep)]
        p[:, :3] = a.base + np.column_stack((np.full(n, x), side, np.full(n, z))) @ a.R.T
        p[:, 3:6] = a.R @ velocity
        p[:, 6:] = kg / n, volume / n, -1.0
        a.rig.parcels = np.vstack((a.rig.parcels, p))

    def throw(self, a, kg, volume, overflow, shallow=0.0):
        """Ballistic clumps. What the scoops drop and what a full hopper turns
        away (overflow) leaves under the front of the ladder's cover. The lower
        pulley throws a narrower spray ahead of the cut."""
        rng = a.rig.rng
        n = max(1, round(kg / DENSITY / CELL**3))
        p = np.empty((n, 9))
        width = POUR_WIDTH if overflow else HALF_WIDTH
        side = rng.uniform(-width, width, n)
        velocity = np.zeros((n, 3))
        x = tip_x(a.rig.angle) + RADIUS
        if overflow:
            height, slowest, fastest, sideways = OVERFLOW_EXIT
            if COVER_EDGE:
                x, height = self.over_soles(a, *COVER_EDGE)
            velocity[:, 0] = rng.uniform(slowest, fastest, n)
            velocity[:, 1] = side / width * sideways
        else:
            # What a shallow cut flings leaves low, under a chute.
            height = RADIUS * (1 - 0.7 * shallow)
            speed = a.rig.chain_speed * RADIUS / PULLEY
            angle = rng.uniform(0, np.pi / 3 * (1 - 0.6 * shallow), n)
            launch = speed * rng.uniform(0.4, 1.0 + (FLING_SPEED - 1.0) * shallow, n)
            velocity[:, 0] = launch * np.cos(angle)
            # The plates of a cover keep it from flying to the sides.
            velocity[:, 1] = side / width * (OVERFLOW_EXIT[3] if COVER_EDGE else speed)
            velocity[:, 2] = launch * np.sin(angle)
        velocity[:, 0] += a.chassis.speed
        p[:, :3] = a.base + np.column_stack((np.full(n, x), side, np.full(n, height))) @ a.R.T
        p[:, 3:6] = velocity @ a.R.T
        p[:, 6] = kg / n
        p[:, 7] = volume / n
        p[:, 8] = -1.0 if overflow else 0.0
        a.rig.parcels = np.vstack((a.rig.parcels, p))

    def flowing_slope(self, a, patch):
        """Loose soil's steepest slope in the patch. The running chain shakes the soil around the
        cutter, which flows out nearly level. The walls of the trench lean on the scoops until
        these have passed."""
        slope = a.repose[patch]
        if not a.cut_depth:
            return slope
        slope = slope.copy()
        u, v = a.nearby.coordinates(a, patch)
        shaken = min(1.0, (a.rig.chain_speed / CHAIN_SPEED) ** 2)
        if shaken:
            reach, fade = AGITATION
            near = (abs(u - self.center_m) < reach) & (abs(v) < reach)
            distance = np.hypot(u[near] - self.center_m, v[near])
            share = np.clip((reach - distance) / fade, 0, 1) * shaken
            slope[near] *= 1 - share * (1 - hopper.VIBRATING / LOOSE_REPOSE_SLOPE)
        walls = (abs(v) >= HALF_WIDTH) & (abs(v) < HALF_WIDTH + WALL)
        slope[walls & (abs(u - self.center_m) < RADIUS)] = STANDS
        return slope

    def leave_behind(self, a, depth, kg, volume):
        """Lay soil on the cut just behind the scoops, under their arc and up to
        REFILL thick. Returns the share of it that found room."""
        x, y, yaw = a.pose
        behind = -1 if a.chassis.speed >= 0 else 1
        center = tip_x(a.rig.angle)
        reach = int(np.ceil(np.hypot(RADIUS, HALF_WIDTH) / CELL)) + 1
        col = round((x + center * np.cos(yaw)) / CELL)
        row = round((y + center * np.sin(yaw)) / CELL)
        s = np.s_[max(0, row - reach) : row + reach + 1, max(0, col - reach) : col + reach + 1]
        u, v = local(a.X[s] - x, a.Y[s] - y, yaw)
        beyond = behind * (u - center)
        band = ~a.fixed[s] & (abs(v) < HALF_WIDTH) & (beyond >= 0) & (beyond < RADIUS)
        if not band.any():
            return 0.0
        floor = a.base[2] + a.grade[0] * u[band] + a.grade[1] * v[band] - depth
        arc = RADIUS - np.sqrt(RADIUS**2 - beyond[band] ** 2)
        room = np.maximum(0.0, floor + np.minimum(arc, REFILL) - a.z[s][band])
        bulk = min(volume, kg / STIRRED)
        share = min(1.0, room.sum() * AREA / bulk)
        if share > 0:
            self.lay(a, s, band, room / (AREA * room.sum()), kg * share, bulk * share)
        return share

    @staticmethod
    def lay(a, s, band, weight, kg, bulk):
        """Spread soil over the band of cells, by their weights (1 / m2)."""
        loose = np.clip((COMPACT_DENSITY * bulk - kg) / (COMPACT_DENSITY - DENSITY), 0, bulk)
        a.deposits['floor'][s][band] += bulk * weight
        a.returned[s][band] += kg / COMPACT_DENSITY * weight
        a.damage[s][band] += kg / COMPACT_DENSITY * weight
        a.z[s][band] += bulk * weight
        a.loose[s][band] += loose * weight
        a.peak[s][band] = 0

    def return_soil(self, a, kg, volume, stirred=False):
        """Fill the low part of the open trench beside the return arc: behind
        the cutter, or ahead of it when it digs in reverse."""
        x, y, yaw = a.pose
        trench = -1 if a.chassis.speed >= 0 else 1
        center = tip_x(a.rig.angle) + trench * RADIUS
        col = round((x + center * np.cos(yaw)) / CELL)
        row = round((y + center * np.sin(yaw)) / CELL)
        n = int(np.ceil(np.hypot(RADIUS, HALF_WIDTH) / CELL)) + 1
        s = np.s_[max(0, row - n) : row + n + 1, max(0, col - n) : col + n + 1]
        u, v = local(a.X[s] - x, a.Y[s] - y, yaw)
        free = ~a.fixed[s]
        beyond = trench * (u - center)
        band = free & (abs(v) < HALF_WIDTH) & (beyond >= 0) & (beyond < RADIUS)
        if not band.any():
            band = free
        if not band.any():
            self.throw(a, kg, volume, False)
            return
        bulk = hopper.impact_volume(kg, volume, a.rig.chain_speed**2)
        if stirred:
            bulk = min(bulk, kg / STIRRED)
        height = a.z[s][band] - a.grade[0] * u[band] - a.grade[1] * v[band]
        weight = np.maximum(0.0, height.mean() + bulk / (AREA * len(height)) - height)
        if not weight.any():
            # A rounding residue on ground already filled level: share it
            # evenly, or 0 / 0 would spread through the whole bed.
            weight = np.ones_like(height)
        self.lay(a, s, band, weight / (AREA * weight.sum()), kg, bulk)
