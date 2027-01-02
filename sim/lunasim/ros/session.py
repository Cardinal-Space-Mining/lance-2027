"""One simulated run, ticked by the ROS bridge.

A session owns the Arena and everything the bridge publishes, and has no ROS
imports. A tick is one 50 ms physics step and one LiDAR sweep, the same cadence
as `lunasim run`. Every random stream is seeded from (seed, stream), as the
recorder does, so a session given the same seed and the same commands tick by
tick repeats exactly on the CPU (tested in tests/ros/test_ros_core.py).
"""

import json
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from .. import SCENARIO_DIR
from ..output.truth import Scorecard
from ..sensors.scene import CAM, CR, LIDAR, LR, Scene, camera, intrinsics, scan
from ..sensors.shaking import drive_shares
from ..sim.arena import Arena
from . import scans
from .imu import ImuModel, ImuReading
from .talon import TalonBank
from .talon_readings import TalonReadings

TICK_S = 0.05
# Random streams, numbered after the recorder's (1 LiDAR, 2 camera).
LIDAR_STREAM, CAMERA_STREAM, IMU_STREAM, TALON_STREAM = 1, 2, 3, 4
CAMERA_FOV_DEG = 90.0  # across the picture, as `lunasim run` has it
# Its position and rotation (x right, y down, z forward) in lidar_link.
CAMERA_ON_LIDAR = LR.T @ (CAM - LIDAR), LR.T @ CR


@dataclass
class Tick:
    """What the bridge publishes after one physics step."""

    time_s: float  # its end, which everything but the sweep and the IMU describes
    sweep_start_s: float  # when the LiDAR fired the first beam of the scan
    base_position_m: np.ndarray  # base_link in the arena's frame
    base_rotation: np.ndarray  # 3x3
    bus_voltage_v: float
    hopper_kg: float
    intake_liters: float
    dumped_kg: float
    blocked: bool  # something stood in the robot's way
    scan: scans.Scan | None
    imu: list[ImuReading]  # oldest first
    talons: dict  # talon.Status by motor, as the robot's program reads it
    picture: dict | None  # scene.camera's, in the ticks that take one


def load_plan(scenario):
    """A plan from a path, or a scenario name in the package (crossing.json)."""
    path = Path(scenario)
    if not path.exists():
        path = SCENARIO_DIR / scenario
    return json.loads(path.read_text())


class SimSession:
    def __init__(
        self,
        seed=7,
        scenario='crossing.json',
        start=None,
        scene_options=None,
        lidar=True,
        clean=False,
        camera_hz=0.0,
        camera_size=(640, 360),
        arena=None,
    ):
        """camera_hz: how often the front camera takes a picture, 0 for never.
        It does so at the end of a tick, so at most 20 times a second.
        arena: one that is built already, instead of the seed's and the scenario's."""
        if arena is None:
            plan = dict(load_plan(scenario))
            options = dict(scene_options or {})
            if start is not None:
                options['start'] = list(start)
            arena = Arena.from_plan(seed, plan, **options)
        self.arena, seed = arena, arena.seed
        if self.arena.match is None:
            self.arena.add_fiducial_boards()
        self.talons = TalonBank()
        # The controllers' reports as the program gets them; clean ones are the motors' own.
        rng = np.random.default_rng([seed, TALON_STREAM])
        self.readings = None if clean else TalonReadings(rng)
        self.lidar = lidar
        self.clean = clean
        self.lidar_rng = np.random.default_rng([seed, LIDAR_STREAM])
        self.camera_ticks = max(1, round(1 / (camera_hz * TICK_S))) if camera_hz else 0
        self.camera_size = tuple(camera_size)
        self.camera_matrix = intrinsics(*self.camera_size, CAMERA_FOV_DEG)
        self.camera_rng = np.random.default_rng([seed, CAMERA_STREAM])
        self.imu = ImuModel(
            LR,
            LIDAR,
            np.random.default_rng([seed, IMU_STREAM]),
            noisy=not clean,
        )
        self.num_ticks = 0
        self.scanned = None  # the last sweep, as scene.scan gives it
        self.truth = Scorecard(self.arena, TICK_S)

    @property
    def time_s(self):
        return self.num_ticks * TICK_S

    def step(self):
        """Advance one tick with the current commands."""
        arena = self.arena
        previous_pose = arena.R, arena.base
        sweep_start_s = self.time_s
        left_mps, right_mps, tools, stroke = self.talons.prepare(arena, TICK_S)
        blocked = arena.step(left_mps, right_mps, tools, dt=TICK_S, actuator=stroke)
        self.num_ticks += 1
        self.truth.update(blocked)
        pictured = self.camera_ticks and self.num_ticks % self.camera_ticks == 0
        scene = Scene(arena) if self.lidar or pictured else None
        return Tick(
            time_s=self.time_s,
            sweep_start_s=sweep_start_s,
            base_position_m=arena.base.copy(),
            base_rotation=arena.R.copy(),
            bus_voltage_v=arena.power.voltage,
            hopper_kg=arena.hopper,
            intake_liters=arena.rig.bin.intake_l,
            dumped_kg=arena.rig.bin.discharged_kg - arena.rig.rear_spill_kg,
            blocked=blocked,
            scan=self.sweep(scene, previous_pose) if self.lidar else None,
            imu=self.imu.update(arena.R, arena.base, TICK_S, drive_shares(arena)),
            talons=self.read_talons(),
            picture=self.take_picture(scene) if pictured else None,
        )

    def read_talons(self):
        """Each controller's report on the tick."""
        reports = self.talons.observe(self.arena, TICK_S)
        if self.readings is None:
            return reports
        power = self.arena.power
        return self.readings.read(reports, power.mean_a, power.battery.ohm, TICK_S)

    def sweep(self, scene, previous_pose):
        self.scanned = scan(scene, previous_pose, self.lidar_rng, self.clean)
        return scans.as_image(self.scanned)

    def take_picture(self, scene):
        return camera(scene, self.camera_matrix, *self.camera_size, self.camera_rng, self.clean)
