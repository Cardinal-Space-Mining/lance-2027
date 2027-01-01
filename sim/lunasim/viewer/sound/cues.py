"""What there is to hear in each physics step: the sounds that last, with their
loudness and pitch, and the knocks. It only reads the arena, so sound can't
change a run. Loudness runs from 0 to 1 and is a matter of taste, not measured."""

import math

import numpy as np

from ...parameters import value
from ...sim.chassis import METRES_PER_MOTOR_REV
from ...sim.excavation import PITCH as SCOOP_PITCH_M
from ...sim.hopper import BELT_DRIVE
from ...sim.mechanism import BELT_MAX, CHAIN_MAX, CHAIN_SPEED
from ...sim.stones import FALLING, IN_BED, IN_HOPPER

CLEAT_PITCH_M = value('tracks', 'cleat_pitch_m')
HALF_GAUGE_M = value('tracks', 'half_gauge_m')
TRACK_MAX_RPS = value('teleop', 'track_max_rps')
TRACK_LIMIT_A = value('power', 'track_limit_a')
CHAIN_LIMIT_A = value('excavation', 'chain_limit_a')

FULL_SPEED = TRACK_MAX_RPS * METRES_PER_MOTOR_REV  # of a belt, m/s
STILL = 0.01  # m/s: slower than this nothing scrapes
LEAST_KNOCK = 0.06  # m/s lost in a tick against something, to be heard as a hit
APART_S = 0.3  # without contact before touching the same thing is a new hit
JOLT = 1.5  # m/s2 upward: the suspension catching a drop
HARDEST_JOLT = 5.0
SETTLING_S = 0.5  # the robot settles onto the bed when a scene starts
LOUD_BITE_A = 16.0  # a full bite in compact soil
LOUD_FALL = 20.0  # kg m/s of soil falling in a dump
LOUD_SPRAY_KG = 1.5  # in the air around the cutter
LOUD_INTAKE_L_PER_S = 2.0
LOUD_SCRAPE_N = 250.0
AGAIN_S = 0.35  # least between two knocks of a kind: a jam is retried every tick


def share(amount, most):
    """amount on a scale from 0 to 1, as loudness: small amounts carry."""
    return math.sqrt(min(1.0, max(0.0, float(amount) / most)))


class Listener:
    """Compares the arena with what it was a step ago."""

    def __init__(self, a):
        self.apart_s = {}  # contact: how long since it was last touched
        self.since_s = {}  # knock: how long since it was last heard
        self.measured = np.zeros(2)  # m/s over the ground, in the world
        self.turn = self.lift_rate = 0.0  # rad/s
        self.elapsed_s = 0.0
        self.remember(a)

    def remember(self, a):
        self.pose = a.pose.copy()
        self.velocity = self.measured
        self.angle, self.position = a.rig.angle, a.rig.position
        self.intake_l = a.rig.bin.intake_l
        self.shut = a.rig.door.shut
        self.stalled = a.ladder.load.stalled
        self.tripped = [shaft.tripped for shaft in a.power.shafts]
        self.rocks = np.array([(body.x, body.y) for body in a.bodies]).reshape(-1, 2)
        self.torn, self.caught = int(a.ladder.torn.sum()), int(a.ladder.caught.sum())
        if a.stones:
            self.hits = int(a.stones.hits)
            self.where = a.stones.where.copy()

    def observe(self, a, dt, blocked=False):
        """(lasting, knocks) of the step the arena just took: {name: (loudness,
        pitch in Hz)} and [(name, loudness)]."""
        self.elapsed_s += dt
        self.measured = (a.pose[:2] - self.pose[:2]) / dt
        self.turn = float((a.pose[2] - self.pose[2] + math.pi) % (2 * math.pi) - math.pi) / dt
        self.lift_rate = (a.rig.angle - self.angle) / dt
        lasting = {**self.tracks(a), **self.tools(a, dt), **self.scraping(a, dt)}
        knocks = [*self.contact(a, dt, blocked), *self.robot(a), *self.stones(a)]
        self.remember(a)
        return {k: sound for k, sound in lasting.items() if sound[0] > 0.004}, self.fresh(
            knocks, dt
        )

    def fresh(self, knocks, dt):
        """The knocks not heard just before."""
        self.since_s = {k: t + dt for k, t in self.since_s.items() if t + dt < AGAIN_S}
        heard = [knock for knock in knocks if knock[0] not in self.since_s]
        self.since_s.update((name, 0.0) for name, _ in heard)
        return heard

    # --- Sounds that last -----------------------------------------------------

    def tracks(self, a):
        """Motors, shoes and the soil under them, left and right."""
        c, s = np.cos(a.pose[2]), np.sin(a.pose[2])
        forward = float(self.measured @ [c, s])
        sounds, churn = {}, 0.0
        for name, motor, side in (('left', a.power.left, -1), ('right', a.power.right, 1)):
            rps = abs(motor.velocity)
            sounds[f'track_{name}'] = motor_sound(motor, TRACK_MAX_RPS, TRACK_LIMIT_A)
            belt = motor.velocity * METRES_PER_MOTOR_REV
            ground = forward + side * self.turn * HALF_GAUGE_M
            churn += (0.6 * abs(belt) + abs(belt - ground)) / 2
            pace = share(rps, TRACK_MAX_RPS)
            sounds[f'shoes_{name}'] = 0.8 * pace, abs(belt) / CLEAT_PITCH_M
        carried = min(1.0, float(a.chassis.forces.sum()) / 300.0)
        skid = abs(self.turn) * HALF_GAUGE_M
        sounds['soil'] = carried * share(churn + 0.5 * skid, 1.2 * FULL_SPEED), 0.0
        return sounds

    def tools(self, a, dt):
        rig, load = a.rig, a.ladder.load
        chain = abs(rig.chain_speed) / CHAIN_SPEED
        belt_rps = abs(rig.belt_speed) / BELT_DRIVE
        stream = rig.stream
        falling = 0.0
        if len(stream):
            down = np.maximum(0.0, -stream.grains['velocity'][:, 2])
            falling = float((stream.kg * down)[~stream.held].sum())
        spray_kg = float(rig.parcels[:, 6].sum())
        # A loose scoop that caught on the ladder's cover rubs all the way up.
        jam = share(a.ladder.drag(), 400.0) if chain else 0.0
        biting = share(load.bite_a, LOUD_BITE_A) if a.active_cut and chain else 0.0
        intake = max(0.0, rig.bin.intake_l - self.intake_l) / dt
        return {
            'chain': motor_sound(a.power.chain, CHAIN_MAX, CHAIN_LIMIT_A),
            'scoops': (share(chain, 1.0), abs(rig.chain_speed) / SCOOP_PITCH_M),
            'dig': (biting * share(chain, 1.0), 0.0),
            'jam': (jam * share(chain, 1.0), 0.0),
            'patter': (share(intake, LOUD_INTAKE_L_PER_S), 0.0),
            'belt': (0.7 * share(belt_rps, BELT_MAX), belt_rps),
            'pour': (max(share(falling, LOUD_FALL), 0.5 * share(spray_kg, LOUD_SPRAY_KG)), 0.0),
            'lift': (0.8 * share(abs(self.lift_rate), 0.15), 60 + 200 * abs(self.lift_rate)),
        }

    def scraping(self, a, dt):
        """Sliding along a wall, dragging over rock or on the belly, and rocks
        shoved through the soil."""
        speed = float(np.hypot(*self.measured)) + abs(self.turn) * HALF_GAUGE_M
        pace = share(speed, FULL_SPEED) if speed > STILL else 0.0
        shoved = 0.0
        if len(a.bodies):
            now = np.array([(body.x, body.y) for body in a.bodies])
            shoved = float(np.hypot(*(now - self.rocks).T).max()) / dt
        rock = pace * share(getattr(a.chassis, 'rock_load', 0.0), LOUD_SCRAPE_N)
        pushed = 0.9 * share(shoved, FULL_SPEED) if shoved > STILL else 0.0
        return {
            'wall_scrape': (0.8 * pace if a.contact == 'wall' else 0.0, 0.0),
            'rock_scrape': (max(0.7 * rock, pushed), 0.0),
            'belly': (0.7 * pace * share(a.chassis.body_load, LOUD_SCRAPE_N), 0.0),
        }

    # --- Knocks ---------------------------------------------------------------

    def contact(self, a, dt, blocked):
        """Driving into the wall, a rock or the arena's structure: as loud as
        the speed it took away. Riding up on a rock knocks softly."""
        self.apart_s = {name: t + dt for name, t in self.apart_s.items() if t + dt < APART_S}
        name = a.contact
        if not name:
            return
        first = name not in self.apart_s
        self.apart_s[name] = 0.0
        lost = float(np.hypot(*(self.velocity - self.measured)))
        if blocked or name == 'wall':
            hit = lost
        else:
            hit = 0.5 * float(np.hypot(*self.velocity)) if first else 0.0
        if hit < LEAST_KNOCK or not (first or blocked):
            return
        kind = name if name in ('wall', 'rock') else 'structure'
        yield f'hit_{kind}', 0.25 + 0.75 * min(1.0, hit / FULL_SPEED)

    def robot(self, a):
        """The machine's own: suspension, lift, door, chain and thermal cutoff."""
        if a.chassis.vertical_accel > JOLT and self.elapsed_s > SETTLING_S:
            yield 'jolt', 0.3 + 0.7 * min(1.0, a.chassis.vertical_accel / HARDEST_JOLT)
        at_end = a.rig.position in (0.0, 1.0) and self.position not in (0.0, 1.0)
        if at_end and self.lift_rate:
            yield 'stop', 0.5
        if a.rig.door.shut != self.shut:
            yield 'door', 0.6 if a.rig.door.shut else 0.35
        if a.ladder.load.stalled and not self.stalled:
            yield 'stall', 0.9
        for shaft, was in zip(a.power.shafts, self.tripped):
            if shaft.tripped and not was:
                yield 'cutoff', 0.7

    def stones(self, a):
        """Hidden stones: struck, on board and landing. The scoops they knock
        loose, and those that catch on the cover."""
        if a.ladder.torn.sum() > self.torn:
            yield 'torn', 1.0
        if a.ladder.caught.sum() > self.caught:
            yield 'caught', 0.9
        if not a.stones:
            return
        if a.stones.hits > self.hits:
            yield 'stone', 0.8
        arrived = a.stones.where != self.where
        if (arrived & (a.stones.where == IN_HOPPER)).any():
            yield 'aboard', 0.6
        if (arrived & (self.where == FALLING) & (a.stones.where == IN_BED)).any():
            yield 'thud', 0.35


def motor_sound(motor, most_rps, most_a):
    """A motor's loudness and speed (rev/s). Held still under current it hums."""
    working = share(abs(motor.current), most_a)
    if not motor.velocity:
        return 0.35 * working if working > 0.3 else 0.0, 0.0
    return share(abs(motor.velocity), most_rps) * (0.55 + 0.45 * working), abs(motor.velocity)
