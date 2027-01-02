"""LANCE rear hinge, bucket ladder, belt and mass-carrying discharge parcels."""

from dataclasses import dataclass

import numpy as np

from ..parameters import PARAMETERS, value
from . import packing
from .hopper import BELT_DEADZONE, BELT_DRIVE, COMPACT, PITCH, Hopper, impact_volume
from .plough import PASSIVE
from .stream import HELD_M, Lip, SoilStream
from .trapdoor import Trapdoor, lifted_by, pushed_by

# The robot's hinge, lift and discharge, from its profile.
PIVOT = np.array(value('hopper', 'pivot_xyz_m'))
CARRY = value('hopper', 'carry_angle_rad')
RAISED = value('hopper', 'raised_angle_rad')
MAX_DEPTH = value('actuation', 'mining_max_depth_m')
DEPTH_OFFSET, DEPTH_SLOPE = value('actuation', 'mining_depth_fit')
TIP_X, TIP_Z, _ = value('motion', 'ladder_pulleys')[-1]
TIP_HEIGHT = PIVOT[2] + value('cad', 'origin_offset_m') - value('excavation', 'impact_radius_m')
LIFT_RATE = value('hopper', 'lift_rate_rad_per_s')
ACTUATOR_OFFSET, ACTUATOR_SCALE, ACTUATOR_MIN, ACTUATOR_MAX = value('hopper', 'actuator_angle')
LIFTED = value('hopper', 'lifted_angle_rad')
GATE_OPEN = value('hopper', 'gate_open_rad')
GATE_MAX_HOPPER_ANGLE = value('hopper', 'gate_max_hopper_angle_rad')
GATE_RATE = value('hopper', 'gate_rate_rad_per_s')
PAYLOAD_LENGTH = value('motion', 'payload')[0]
GATE_OPEN_FRACTION = value('hopper', 'gate_open_fraction')
CHAIN_SPEED = value('hopper', 'chain_speed_m_per_s')
BELT_SPEED = value('hopper', 'belt_speed_m_per_s')
RELEASE_X = value('hopper', 'release_x_m')
RELEASE_WIDTH = value('hopper', 'release_width_m')
RELEASE_Z = value('hopper', 'release_z_m')
RELEASE_VELOCITY_MEAN, RELEASE_VELOCITY_SPREAD = value('hopper', 'release_velocity_m_per_s')
PARCELS, PARCEL_PULSE_KG = value('hopper', 'parcels_per_pulse')
DENSITY = value('soil', 'loose_density_kg_per_m3')
STROKE_DOWN, STROKE_UP = value('teleop', 'stroke_rate')
CHAIN_MAX, BELT_MAX = value('teleop', 'tool_max_rps')
FLOW = value('excavation', 'dump_rate_kg_per_s') or np.inf
BELT_GRIP = value('grains', 'belt_grip')
G = 9.81
SMEAR_KG = 1.0  # left at the lip, not worth driving on for
LIP_REACH_M = 0.05  # behind the lip, where a pile touches the load
SLIDE_SPEED = 0.25  # m/s at which a tipped load runs out under the door
REAR_SPILL = 2


def _impact_disk(radius):
    # Project a rounded mass onto the 1 cm terrain grid.
    n = int(np.ceil(radius))
    y, x = np.mgrid[-n : n + 1, -n : n + 1]
    r2 = (x * x + y * y) / radius**2
    inside = r2 < 1
    return y[inside], x[inside], 1 - r2[inside]


IMPACT_RADIUS = value('soil', 'impact_radius_m')


def depth_at(position):
    """Of the scoops under the tracks (m), for a position of the lift from 0 to 1."""
    return float(np.clip(DEPTH_OFFSET + DEPTH_SLOPE * position, 0, MAX_DEPTH))


def _land_clods(a, y, x, volume, source, stream_volume):
    """Spread only the arriving compact belt load over its contact patch."""
    # Similar-shaped patches scale in volume with the cube of their
    # radius. Use the coherent share of this tick's belt impacts so a
    # stream of mostly fines carries smaller clumps.
    radius = IMPACT_RADIUS * np.cbrt(volume.sum() / stream_volume)
    dy, dx, weight = _impact_disk(radius * 100)
    rows = np.clip(y[:, None] + dy, 0, len(a.z) - 1)
    cols = np.clip(x[:, None] + dx, 0, a.z.shape[1] - 1)
    blocked = a.fixed[rows, cols]
    if blocked.any():
        # Stop the footprint at walls and rocks, including a thin wall
        # with free ground on the far side. The center is always available.
        steps = max(abs(dy))
        for k in range(1, steps):
            j = np.rint(y[:, None] + (rows - y[:, None]) * k / steps).astype(int)
            i = np.rint(x[:, None] + (cols - x[:, None]) * k / steps).astype(int)
            blocked |= a.fixed[j, i]
    # The stream straddles a crest. More of the incoming volume fits
    # on its lower flanks, with a rounded cap on level ground.
    relief = a.z[y, x, None] - a.z[rows, cols]
    weights = np.maximum(0, weight + relief / radius) * ~blocked
    height = weights * (volume / (0.0001 * weights.sum(axis=1, keepdims=True)))
    np.add.at(a.z, (rows, cols), height)
    np.add.at(a.returned, (rows, cols), height)
    a.peak[rows[height > 0], cols[height > 0]] = 0
    for code, name in ((1, 'discharge'), (2, 'rear_spill')):
        mask = source == code
        np.add.at(a.deposits[name], (rows[mask], cols[mask]), height[mask])


def pitch_for_depth(depth):
    # Pose the mesh at the requested depth. Its joint limit does not set the cut.
    return np.arctan2(TIP_Z, TIP_X) + np.arcsin((TIP_HEIGHT + depth) / np.hypot(TIP_X, TIP_Z))


@dataclass(frozen=True)
class Tools:
    """Independent manual commands. Positive stroke raises the tool."""

    stroke: float = 0.0
    trencher_rps: float = 0.0
    belt_rps: float = 0.0


def earth_push(height):
    """Force (N) it takes to shove aside loose soil of a height (m) over the width
    of the lip: Rankine's passive earth pressure."""
    return 0.5 * PASSIVE * DENSITY * G * RELEASE_WIDTH * height**2


class Mechanism:
    def __init__(self, seed):
        self.bin = Hopper(seed)
        self.position = max(-DEPTH_OFFSET / DEPTH_SLOPE, (ACTUATOR_OFFSET - CARRY) / ACTUATOR_SCALE)
        self.belt_speed = 0.0
        self.load_speed = 0.0  # of the soil on the belt, which slips when it is held back
        self.chain_speed = 0.0
        self.angle = CARRY
        self.delivered_l = self.chain = self.belt = self.delivered = 0.0
        self.rear_spill_kg = 0.0
        self.unloading = self.lifting = False
        self.cover = 'chute' in PARAMETERS  # drawn or cut away; a chute is clear
        self.gate = 0.0  # how much of the load's height the belt draws out
        self.door = Trapdoor()
        self.spilling = False  # a tipped load runs out under the door
        self.parcels = np.empty(
            (0, 9)
        )  # xyz, velocity, kg, bulk m³, source (-1 overflow, 0 spray, 1 discharge, 2 rear spill)
        self.flow = FLOW  # kg/s while unloading
        self.rng = np.random.default_rng(seed)
        self.stream = SoilStream(seed)

    def lower(self, cut, dt):
        target = pitch_for_depth(cut) if cut else CARRY
        self.angle += np.clip(target - self.angle, -LIFT_RATE * dt, LIFT_RATE * dt)
        return min(
            cut, max(0.0, TIP_X * np.sin(self.angle) - TIP_Z * np.cos(self.angle) - TIP_HEIGHT)
        )

    def manual(self, tools, dt, actuator=None, blocked=False):
        rate = STROKE_UP if tools.stroke > 0 else STROKE_DOWN
        position = self.position + tools.stroke * rate * dt if actuator is None else actuator
        if blocked:
            position = max(position, self.position)
        self.position = float(np.clip(position, 0, 1))
        depth = depth_at(self.position)
        # Keep the neutral and raised angles continuous with calibrated contact.
        contact = -DEPTH_OFFSET / DEPTH_SLOPE
        carry = (ACTUATOR_OFFSET - CARRY) / ACTUATOR_SCALE
        if depth:
            self.angle = pitch_for_depth(depth)
        elif contact < carry < 1:
            self.angle = np.interp(
                self.position, [contact, carry, 1], [pitch_for_depth(0), CARRY, RAISED]
            )
        else:
            self.angle = np.interp(self.position, [contact, 1], [pitch_for_depth(0), RAISED])
        self.belt_speed = (
            tools.belt_rps * BELT_DRIVE if abs(tools.belt_rps) >= BELT_DEADZONE else 0.0
        )
        self.unloading = self.belt_speed > 0
        self.lifting = False
        self.gate = GATE_OPEN if self.unloading else 0.0
        self.flow = FLOW
        return depth

    def advance(self, cut, dump, dt, actuator=None):
        self.flow = FLOW
        # Lift the whole assembly before powering the belt. The bag records
        # the lift separately, so it can already be raised at belt start.
        if cut:
            cut = self.lower(cut, dt)
        elif actuator is not None:
            self.angle = float(
                np.clip(ACTUATOR_OFFSET - ACTUATOR_SCALE * actuator, ACTUATOR_MIN, ACTUATOR_MAX)
            )
        elif dump:
            self.angle += np.clip(RAISED - self.angle, -LIFT_RATE * dt, LIFT_RATE * dt)
        else:
            self.lower(0, dt)
        self.lifting = dump and self.angle > LIFTED
        target_gate = GATE_OPEN if dump and self.angle < GATE_MAX_HOPPER_ANGLE else 0.0
        self.gate += np.clip(target_gate - self.gate, -GATE_RATE * dt, GATE_RATE * dt)
        self.unloading = bool(dump and not self.lifting and self.gate >= GATE_OPEN_FRACTION)
        self.belt_speed = BELT_SPEED if self.unloading else 0.0
        return cut

    def follow(self, cut, dump_rate, dt):
        """Run at nominal belt speed with an externally specified gate limit."""
        depth = self.lower(cut, dt)
        self.lifting = False
        self.unloading = dump_rate > 0
        self.gate = GATE_OPEN if self.unloading else 0.0
        self.flow = dump_rate if self.unloading else FLOW
        self.belt_speed = BELT_SPEED if self.unloading else 0.0
        return depth

    def stop_belt(self):
        self.belt_speed, self.unloading = 0.0, False

    @property
    def airborne_kg(self):
        """Soil between the robot and the ground."""
        return self.parcels[:, 6].sum() + self.stream.kg[~self.stream.held].sum()

    @property
    def airborne_m3(self):
        return self.parcels[:, 7].sum() + self.stream.volume[~self.stream.held].sum()

    @property
    def load_kg(self):
        """Soil on board: in the hopper's sections and at the belt's lip."""
        return self.bin.kg.sum() + self.stream.kg[self.stream.held].sum()

    @property
    def load_l(self):
        return self.bin.liters + 1000 * self.stream.volume[self.stream.held].sum()

    def lip(self, a):
        """The conveyor's end in the world, where an offload leaves the belt."""
        c, s = np.cos(self.angle), np.sin(self.angle)
        axes = a.R @ np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
        end = np.array([RELEASE_X[1], 0, RELEASE_Z[0]])
        robot = a.chassis.speed * a.R[:, 0]
        belt = axes @ [-self.load_speed, 0, 0]
        return Lip(a.base + a.R @ PIVOT + axes @ end, axes, belt + robot, robot, RELEASE_WIDTH)

    @property
    def held_back(self):
        """A pile that has reached the lip holds the load on the belt, more of it than
        a last smear."""
        slips = self.load_speed < 0.05 * self.belt_speed
        return self.belt_speed > 0 and slips and self.load_kg > SMEAR_KG

    @property
    def load_height(self):
        """Mean height (m) of the soil on the belt, where there is any."""
        at_lip = self.stream.volume[self.stream.held].sum()
        length = PITCH * np.count_nonzero(self.bin.volume) + HELD_M * (at_lip > 0)
        return (self.bin.volume.sum() + at_lip) / (length * RELEASE_WIDTH) if length else 0.0

    def drag_load(self, a, dt):
        """Speed of the load on the belt. The belt drags it along by friction and it
        has its own momentum. A pile that has grown up to the lip holds it back, and
        so does soil still on its way there."""
        if self.belt_speed <= 0 or a.cut_depth > 0 or not self.load_kg:
            return self.belt_speed
        grip = BELT_GRIP * G * np.cos(self.angle)
        in_flight = self.stream.push_back if self.stream.held.any() else 0.0
        held = max(in_flight, self.pile_push(a))
        free = self.load_speed - held / self.load_kg * dt
        # It pushes no harder than it can bear: soil that stands higher at the lip
        # than the load itself runs back over it.
        bears = earth_push(self.load_height)
        drive = grip if held <= bears else min(grip, bears / self.load_kg)
        # Friction takes it toward the belt's speed, whichever way it slips.
        speed = free + np.clip(self.belt_speed - free, -grip * dt, drive * dt)
        return float(np.clip(speed, 0.0, self.belt_speed))

    def pile_push(self, a):
        """Force (N) of the soil that stands right behind the lip, above the belt."""
        lip = self.lip(a).position
        back, across = np.meshgrid(np.linspace(-LIP_REACH_M, 0, 6), np.linspace(-0.4, 0.4, 9))
        x = lip[0] + back * a.R[0, 0] + across * RELEASE_WIDTH * a.R[0, 1]
        y = lip[1] + back * a.R[1, 0] + across * RELEASE_WIDTH * a.R[1, 1]
        rows = np.clip(np.rint(100 * y).astype(int), 0, a.z.shape[0] - 1)
        cols = np.clip(np.rint(100 * x).astype(int), 0, a.z.shape[1] - 1)
        height = np.maximum(0, a.z[rows, cols] - lip[2]).mean(axis=1)
        return float(earth_push(height).mean())

    def move_stream(self, a, dt):
        """Falling soil from an offload, and the part of it that comes to rest."""
        self.stream.move(a, dt)
        kg, volume = self.stream.settle(a)
        self.delivered += kg
        self.delivered_l += 1000 * volume

    def discharge(self, a, dt):
        self.belt += self.belt_speed * dt
        if self.belt_speed <= 0 and self.stream.held.any():
            self.bin.take_back(*self.stream.take_back())
        self.load_speed = self.drag_load(a, dt)
        kg, volume = self.bin.move(self.load_speed * dt, self.flow * dt, self.gate)
        self.shift_load(a, dt)
        offloading = kg > 0 and not a.cut_depth > 0
        if offloading or len(self.stream):
            lip = self.lip(a)
            self.stream.carry(lip)
            if offloading:
                self.stream.release(kg, volume, self.load_speed * dt, lip)
            self.move_stream(a, dt)
        if kg and not offloading:
            self.drop(a, kg, volume, self.belt_speed)
        self.fly(a, dt)
        self.swing_door(a, dt)

    def shift_load(self, a, dt):
        """The load slides as the hopper tips. It may push the door open and
        run out."""
        from .chassis import METRES_PER_MOTOR_REV

        pitch, roll = self.angle - np.arctan(a.grade[0]), np.arctan(a.grade[1])
        tracks = a.power.left.velocity, a.power.right.velocity
        ride = np.mean(np.abs(tracks)) * METRES_PER_MOTOR_REV
        if self.door.shut:
            self.door.press(self.bin.push_on_door(pitch, self.chain_speed, ride))
        # The running belt itself decides what leaves.
        loose = not self.door.shut and self.belt_speed == 0
        kg, volume = self.bin.slide(pitch, roll, self.chain_speed, dt, ride, loose)
        self.spilling = kg > 0.2 * dt
        if kg:
            self.drop(a, kg, volume, SLIDE_SPEED)

    def swing_door(self, a, dt):
        """The door hangs on the soil that is passing it."""
        lip = self.lip(a)
        hinge = a.base + a.R @ PIVOT
        soil = [self.stream.positions] if len(self.stream) else []
        soil.append(self.parcels[self.parcels[:, 8] == REAR_SPILL, :3])
        points = (np.vstack(soil) - hinge) @ lip.axes
        push = pushed_by(points)
        if self.load_speed > 0 or not self.door.shut:
            push = max(push, lifted_by(float(self.bin.profile(np.array([PAYLOAD_LENGTH])).mean())))
        lean = np.arctan(a.grade[0]) - self.angle
        self.door.swing(lean, push, dt)

    def drop(self, a, kg, volume, speed):
        """Soil leaves the end of the belt at a speed, as a thin ribbon."""
        # All parcels carry equal mass within a pulse, including the final
        # partial belt load.
        n = max(1, round(PARCELS * kg / PARCEL_PULSE_KG))
        p = np.empty((n, 9))
        width = (np.arange(n) + self.rng.random(n)) / n - 0.5
        # The head pulley sits at the rear hinge. Release just outside
        # its lip, with height and velocity in the lifted belt frame.
        local = np.column_stack(
            [
                self.rng.uniform(*RELEASE_X, n),
                width * RELEASE_WIDTH,
                self.rng.uniform(*RELEASE_Z, n),
            ]
        )
        c, s = np.cos(self.angle), np.sin(self.angle)
        belt = a.R @ np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
        p[:, :3] = a.base + a.R @ PIVOT + local @ belt.T
        # Resolve the loose and compact volumes already in the exiting
        # section. Stratification leaves at most one mixed parcel and
        # random permutation avoids sorting fines to one side of the lip.
        mobile = np.clip((COMPACT * volume - kg) / (COMPACT - DENSITY), 0, volume)
        fines = np.clip(n * mobile * DENSITY / kg - np.arange(n), 0, 1)
        self.rng.shuffle(fines)
        velocity = self.rng.normal(RELEASE_VELOCITY_MEAN, RELEASE_VELOCITY_SPREAD, (n, 3))
        # Clods leave with the common belt velocity. Only the loose
        # fraction picks up independent scatter from the head pulley.
        velocity = RELEASE_VELOCITY_MEAN + fines[:, None] * (velocity - RELEASE_VELOCITY_MEAN)
        velocity[:, 0] *= speed / BELT_SPEED
        p[:, 3:6] = velocity @ belt.T + a.chassis.speed * a.R[:, 0]
        p[:, 6] = kg / n
        p[:, 7] = p[:, 6] * (fines / DENSITY + (1 - fines) / COMPACT)
        p[:, 8] = REAR_SPILL
        self.rear_spill_kg += kg
        self.parcels = np.vstack([self.parcels, p])

    def fly(self, a, dt):
        """Soil in the air other than an offload's, until it lands."""
        p = self.parcels
        if not len(p):
            return
        # Keep the stream in world space when the robot drives away. Substep
        # so a parcel cannot pass through a retaining wall or stationary rock.
        steps = max(1, int(np.ceil(dt / 0.01)))
        h = dt / steps
        for _ in range(steps):
            old = p[:, :2].copy()
            p[:, :3] += h * p[:, 3:6]
            p[:, 2] -= 0.5 * 9.81 * h * h
            p[:, 5] -= 9.81 * h
            ij = np.rint(100 * p[:, 1::-1]).astype(int)
            np.clip(ij, 0, np.array(a.z.shape) - 1, out=ij)
            blocked = a.fixed[tuple(ij.T)]
            if blocked.any():
                p[blocked, :2] = old[blocked]
                p[blocked, 3:5] = 0
            p[:, :2] = np.clip(p[:, :2], 0, [a.width_m, a.height_m])
        iy, ix = np.rint(100 * p[:, 1::-1]).astype(int).T
        landed = p[:, 2] <= a.z[iy, ix]
        if landed.any():
            y, x = iy[landed], ix[landed]
            # Split each impact over a small footprint, reflected at boundaries.
            y = np.clip(y[:, None] + [-1, 0, 0, 0, 1], 0, len(a.z) - 1)
            x = np.clip(x[:, None] + [0, -1, 0, 1, 0], 0, a.z.shape[1] - 1)
            free = ~a.fixed[y, x]
            weights = free * np.array([1.0, 1.0, 2.0, 1.0, 1.0])
            # A release directly over a fixed column settles at the closest
            # available edge, never inside the obstacle.
            for i in np.flatnonzero(~free.any(axis=1)):
                yy, xx = np.nonzero(~a.fixed)
                j = np.argmin((yy - y[i, 2]) ** 2 + (xx - x[i, 2]) ** 2)
                y[i], x[i], weights[i] = yy[j], xx[j], 1.0
            kg = p[landed, 6, None]
            speed_squared = (p[landed, 3:6] ** 2).sum(axis=1, keepdims=True)
            bulk = impact_volume(kg, p[landed, 7, None], speed_squared)
            # An intermediate bulk density occupies a compact layer and a
            # loose veneer. Their two volumes must give the parcel mass.
            loose = np.clip((COMPACT * bulk - kg) / (COMPACT - DENSITY), 0, bulk)
            # Spray and front overflow land locally. Conveyor clods use
            # the larger stream footprint unless the strike point is fixed.
            core = np.zeros_like(weights)
            core[:, 2] = 1
            core[~free[:, 2]] = weights[~free[:, 2]]
            fines = weights * (loose / weights.sum(axis=1, keepdims=True))
            dense = core * ((bulk - loose) / core.sum(axis=1, keepdims=True))
            source = p[landed, 8]
            belt = (source > 0) & free[:, 2] & (bulk[:, 0] > loose[:, 0])
            if belt.any():
                _land_clods(
                    a,
                    y[belt, 2],
                    x[belt, 2],
                    (bulk - loose)[belt],
                    source[belt],
                    bulk[source > 0].sum(),
                )
                dense[belt] = 0
            mobile = fines / 0.0001
            height = (dense + fines) / 0.0001
            for code, name in ((-1, 'overflow'), (0, 'spray'), (1, 'discharge'), (2, 'rear_spill')):
                mask = source == code
                if mask.any():
                    np.add.at(a.deposits[name], (y[mask], x[mask]), height[mask])
            broken = mobile * packing.RATIO
            np.add.at(a.returned, (y, x), dense / 0.0001 + broken)
            np.add.at(a.damage, (y, x), broken)
            np.add.at(a.z, (y, x), height)
            np.add.at(a.loose, (y, x), mobile)
            a.peak[y[height > 0], x[height > 0]] = 0
            a.slides.landed(y, x)
            self.delivered_l += 1000 * (p[landed, 7] @ (source == 1))
            self.delivered += p[landed, 6] @ (source == 1)
            self.parcels = p[~landed]
