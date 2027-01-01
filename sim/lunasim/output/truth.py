"""What a run really did, by the simulator's own knowledge (#10): soil in the
berm, rocks and craters touched, cycles, standstills and energy.

A Scorecard watches an arena and never changes it, so a run is the same with or
without one. `lunasim run` and `lunasim bridge --record` write its report as
truth.json; the bridge also publishes it under /sim/truth/. docs/data-contract.md
describes every field.
"""

import json
import math

import numpy as np

from ..parameters import ROBOT
from ..sim.competition import ObstacleCount, in_build, target_cells
from ..sim.ground import AREA
from .energy import PowerLog

TRUTH_FORMAT = 'lunasim-truth'
TRUTH_FORMAT_VERSION = 1
TICK_S = 0.05
# Less than this unloaded is spillage, not a dump that ends a cycle.
MIN_DUMP_KG = 1.0
# Moving less than this is standing still.
STILL_M, STILL_RAD = 0.02, math.radians(2)


def write_json(path, data):
    """Swap a file in whole, so that one read during a run is never half written."""
    temporary = path.with_name(path.name + '.part')
    temporary.write_text(json.dumps(data, indent=2))
    temporary.replace(path)


class Cycles:
    """Splits a run into cycles: dig, haul, unload, and back to the next dig.

    A cycle ends when digging starts again after a dump, or with the run."""

    def __init__(self):
        self.done = []
        self.intake_l = self.dumped_kg = 0.0
        self.open(0.0, 0.0, 0.0)

    def open(self, time_s, dumped_kg, berm_l):
        self.start_s, self.start_dumped_kg, self.start_berm_l = time_s, dumped_kg, berm_l
        self.dig = self.dump = None  # [first, last] second
        self.peak_kg = 0.0
        self.in_zone = False

    def update(self, arena, time_s, berm_l):
        """berm_l is a function: the volume is only worked out between cycles."""
        intake_l = arena.rig.bin.intake_l
        dumped_kg = arena.rig.bin.discharged_kg - arena.rig.rear_spill_kg
        if intake_l > self.intake_l + 1e-9:
            if self.dumped_kg - self.start_dumped_kg >= MIN_DUMP_KG:
                volume = berm_l()
                self.done.append(self.record(time_s, volume))
                self.open(time_s, self.dumped_kg, volume)
            self.dig = [self.dig[0] if self.dig else time_s, time_s]
        if dumped_kg > self.dumped_kg + 1e-9:
            self.dump = [self.dump[0] if self.dump else time_s, time_s]
            self.in_zone |= bool(in_build(arena.pose, arena.zones))
        self.peak_kg = max(self.peak_kg, float(arena.hopper))
        self.intake_l, self.dumped_kg = intake_l, dumped_kg

    def record(self, end_s, berm_l):
        dumped_kg = float(self.dumped_kg - self.start_dumped_kg)
        return dict(
            start_s=self.start_s,
            end_s=end_s,
            dig_s=self.dig,
            dump_s=self.dump,
            loaded_kg=self.peak_kg,
            dumped_kg=dumped_kg,
            berm_volume_l=berm_l - self.start_berm_l,
            completed=self.in_zone and dumped_kg >= MIN_DUMP_KG,
        )


class Scorecard:
    def __init__(self, arena, tick_s=TICK_S):
        self.arena = arena
        self.tick_s = tick_s
        self.ticks = 0
        self.start_pose = [float(v) for v in arena.pose]
        self.region, self.weights = target_cells(arena.zones.berm)
        self.obstacles = ObstacleCount()
        self.cycles = Cycles()
        self.power = PowerLog(arena.power)
        self.driven_m = 0.0
        self.blocked_s = 0.0
        self.still_since_s = 0.0
        self.still_pose = arena.pose.copy()
        self.longest_still = [0.0, 0.0]
        self.last_pose = arena.pose.copy()
        self.last_moved_soil = 0.0

    @property
    def time_s(self):
        return round(self.ticks * self.tick_s, 9)

    def berm_volume_l(self):
        """Soil gained in the target box, ruts and all, as the survey scores it."""
        gained = self.arena.z[self.region] - self.arena.initial[self.region]
        return max(0.0, float(np.sum(gained * self.weights)) * 1000)

    def update(self, blocked=False):
        """Take in the tick that the arena has just made."""
        arena = self.arena
        self.ticks += 1
        self.blocked_s += self.tick_s * bool(blocked)
        self.driven_m += math.dist(arena.pose[:2], self.last_pose[:2])
        self.last_pose = arena.pose.copy()
        self.obstacles.update(arena, self.time_s)
        self.cycles.update(arena, self.time_s, self.berm_volume_l)
        self.power.tick()
        self.watch_standstill()

    def watch_standstill(self):
        """A robot stands still if it neither moves nor digs nor unloads."""
        arena = self.arena
        soil = arena.rig.bin.intake_l + arena.rig.bin.discharged_kg
        moved = math.dist(arena.pose[:2], self.still_pose[:2]) > STILL_M
        turned = abs(arena.pose[2] - self.still_pose[2]) > STILL_RAD
        if moved or turned or soil > self.last_moved_soil + 1e-9:
            self.still_since_s = self.time_s
            self.still_pose = arena.pose.copy()
            self.last_moved_soil = soil
        elif self.time_s - self.still_since_s > self.longest_still[1] - self.longest_still[0]:
            self.longest_still = [self.still_since_s, self.time_s]

    def counts(self):
        """The few numbers the bridge publishes one by one."""
        done = [*self.cycles.done, self.cycles.record(self.time_s, 0.0)]
        return dict(
            berm_volume_l=self.berm_volume_l(),
            rock_contacts=len(self.obstacles.rocks.events),
            crater_crossings=len(self.obstacles.craters.events),
            cycles_completed=sum(cycle['completed'] for cycle in done),
        )

    def report(self):
        """Everything, as truth.json holds it."""
        arena = self.arena
        cycles = [*self.cycles.done, self.cycles.record(self.time_s, self.berm_volume_l())]
        if not (cycles[-1]['dig_s'] or cycles[-1]['dump_s']):
            cycles.pop()  # nothing happened since the last one
        return dict(
            format=TRUTH_FORMAT,
            format_version=TRUTH_FORMAT_VERSION,
            robot=ROBOT,
            time_s=self.time_s,
            start_pose=self.start_pose,
            end_pose=[float(v) for v in arena.pose],
            **self.counts(),
            obstacle_penalty=self.obstacles.penalty,
            obstacle_events=self.obstacles.events,
            cycles=cycles,
            dug_kg=float(arena.ladder.dug_kg),
            loaded_l=float(arena.rig.bin.intake_l),
            dumped_kg=float(arena.rig.bin.discharged_kg - arena.rig.rear_spill_kg),
            dumped_on_ground_l=float(arena.rig.delivered_l),
            lost_rear_kg=float(arena.rig.rear_spill_kg),
            hopper_kg=float(arena.hopper),
            driven_m=self.driven_m,
            blocked_s=self.blocked_s,
            longest_standstill_s=self.longest_still[1] - self.longest_still[0],
            longest_standstill_from_s=self.longest_still[0],
            power=self.power.result(),
            berm_box_m=[float(v) for v in arena.zones.berm],
            berm_area_m2=float(self.weights.sum()),
            cell_area_m2=float(AREA),
        )
