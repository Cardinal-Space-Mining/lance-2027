"""LANCE assisted teleop, driven by simulated encoders at the physics tick."""

import math

from ..parameters import value
from ..sim.chassis import METRES_PER_MOTOR_REV
from ..sim.excavation import HALF_WIDTH, RADIUS
from ..sim.mechanism import BELT_MAX, CHAIN_MAX, Tools

DEEP, MINE, TRANSPORT, TRAVERSE, OFFLOAD, TOL = value('teleop', 'assist_positions')
PLUNGE, EXTRACT, MAX_SPEED = value('teleop', 'assist_speeds')
MINING_RPS, OFFLOAD_RPS = value('teleop', 'assist_tracks_rps')
BELT_RPS, REST_S = value('teleop', 'assist_belt')
STALL_S = value('teleop', 'assist_stall_s')
INITIAL_L, CAPACITY_L, FOOTPRINT, BELT_LENGTH, UNLOAD, TRANSFER = value(
    'teleop', 'assist_collection'
)
TRACK_M, CHAIN_L = value('teleop', 'assist_odometry')
WIDTH = 2 * HALF_WIDTH


def impact(depth):
    """dynamics.hpp miningDepthToTrencherImpactVolume, in litres."""
    h = RADIUS - depth
    area = (
        math.pi * RADIUS**2 / 2 - h * RADIUS
        if h <= 0
        else (RADIUS**2 * math.acos(h / RADIUS) - h * math.sqrt(RADIUS**2 - h**2))
    )
    return area * WIDTH * 1000


class Collection:
    """collection_state.cpp estimator. Never change physical mass on its behalf."""

    def __init__(self):
        self.low = self.high = self.liters = 0.0
        self.depth = self.chain = self.turns = 0.0

    def observe(self, a):
        depth = a.cut_depth
        turns = sum(a.travel) / (2 * METRES_PER_MOTOR_REV)
        advanced = (turns - self.turns) * TRACK_M
        swept = advanced * (self.depth + depth) * 0.5 * WIDTH * 1000
        plunge = max(0.0, impact(depth) - impact(self.depth))
        incoming = min(swept + plunge, (a.rig.chain - self.chain) * CHAIN_L)
        self.depth, self.chain, self.turns = depth, a.rig.chain, turns
        belt = a.rig.belt
        if incoming > 0:
            if not self.liters:
                self.low, self.high = belt - FOOTPRINT, belt
            self.high = max(self.high, belt)
            self.low = max(self.low, self.high - BELT_LENGTH)
            self.liters += incoming * TRANSFER
        if not self.liters or belt - UNLOAD >= self.high:
            self.liters = 0.0
            self.low = self.high = belt
        else:
            if belt < self.high:
                self.low += belt - self.high
                self.high = belt
            if belt - UNLOAD > self.low:
                self.liters *= (self.high - (belt - UNLOAD)) / (self.high - self.low)
                self.low = belt - UNLOAD

    def advance_belt(self, belt):
        if self.liters < INITIAL_L and self.high - self.low <= FOOTPRINT:
            return False
        return belt < self.low + min(1.0, self.liters / CAPACITY_L) * BELT_LENGTH


def command(tracks=0.0, stroke=0.0, chain=0.0, belt=0.0):
    speed = tracks * METRES_PER_MOTOR_REV
    return speed, speed, Tools(stroke, chain, belt), False


class Assist:
    def __init__(self):
        self.collection = Collection()
        self.phase = ''
        self.gamepad = False
        self.limit_fill = True
        self.stalled_s = self.rest_s = 0.0
        self.feeding = False

    def toggle(self, mining, gamepad=False):
        if not self.phase:
            self.phase = 'Plunging' if mining else 'Lifting'
            self.gamepad = gamepad
        elif mining and self.phase in ('Plunging', 'Mining'):
            self.phase = 'Extracting'
        elif not mining and self.phase in ('Lifting', 'Offloading'):
            self.phase = 'Lowering'

    def cancel(self):
        self.phase = ''
        self.stalled_s = 0.0
        self.feeding = False

    def sample(self, a, dt, forward=0.0, height=0.0, right=0.0, left=0.0):
        """Port of shared/mining_controller.cpp and offload_controller.cpp."""
        pos = a.rig.position
        estimate = self.collection
        self.rest_s = max(0.0, self.rest_s - dt)
        if self.phase in ('Lifting', 'Offloading', 'Lowering'):
            tracks = forward * OFFLOAD_RPS
            if self.phase == 'Lifting':
                if pos < OFFLOAD:
                    return command(tracks, MAX_SPEED)
                self.phase = 'Offloading'
            if self.phase == 'Offloading':
                if estimate.liters and a.rig.belt < estimate.high + UNLOAD:
                    return command(tracks, belt=BELT_MAX)
                self.phase = 'Lowering'
            if pos > TRAVERSE:
                return command(tracks, -MAX_SPEED)
            self.cancel()
            return command(tracks)

        self.stalled_s = self.stalled_s + dt if a.ladder.load.stalled else 0.0
        full = estimate.liters >= CAPACITY_L or estimate.high - estimate.low >= BELT_LENGTH
        if (
            (full and self.limit_fill)
            or self.stalled_s >= STALL_S - 1.0e-9
            or getattr(a, 'contact', '')
        ):
            self.phase = 'Extracting'
        if self.phase == 'Extracting':
            if pos < TRANSPORT:
                return command(forward * MINING_RPS, EXTRACT, CHAIN_MAX)
            self.cancel()
            return command()

        target = MINE + height * (TRANSPORT - MINE if height > 0 else MINE - DEEP)
        if self.phase == 'Plunging':
            if pos > target:
                return command(stroke=-MAX_SPEED if pos > TRAVERSE else -PLUNGE, chain=CHAIN_MAX)
            self.phase = 'Mining'
        # Feed follows measured chain speed, one tick behind trigger changes.
        tracks = MINING_RPS
        if a.cut_depth > 0:
            flow = max(0.0, a.rig.chain_speed) * CHAIN_L
            tracks = min(tracks, flow / (1000 * WIDTH * a.cut_depth * TRACK_M))
        if abs(forward) >= 0.1:
            tracks += forward * (MINING_RPS - tracks if forward > 0 else tracks)
        belt = left * BELT_RPS
        if self.limit_fill:
            move = estimate.advance_belt(a.rig.belt) and not self.rest_s
            if self.feeding and not move:
                self.rest_s = REST_S
            self.feeding = move
            belt = BELT_RPS if move else 0.0
        stroke = 0.0 if abs(target - pos) < TOL else (MAX_SPEED if pos < target else -PLUNGE)
        return command(tracks, stroke, CHAIN_MAX * (1 - right), belt)
