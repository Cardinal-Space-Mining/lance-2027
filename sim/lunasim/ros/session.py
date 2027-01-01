"""One simulated LANCE-2 run, ticked by the ROS bridge (LS-01 to LS-03).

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
from ..sensors.scene import CAM, CR, KSC, LIDAR, LR, Scene, camera, intrinsics, scan
from ..sensors.shaking import drive_shares
from ..sim.arena import Arena
from ..sim.chassis import METRES_PER_MOTOR_REV
from ..sim.mechanism import Tools
from . import lidar_layout, robot_interface
from .actuation import Commands, LanceActuation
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
    sweep_start_s: float  # when the LiDAR fired the first beam of lidar_points
    base_position_m: np.ndarray  # base_link in the arena (= lance map) frame
    base_rotation: np.ndarray  # 3x3
    left_travel_m: float
    right_travel_m: float
    left_speed_mps: float
    right_speed_mps: float
    hopper_joint_rad: float
    hopper_joint_radps: float
    hopper_kg: float
    intake_liters: float
    dumped_kg: float
    trencher_torque_nm: float
    trencher_current_a: float
    bus_voltage_v: float
    trencher_temperature_c: float
    trencher_speed_rps: float
    left_current_a: float
    right_current_a: float
    left_temperature_c: float
    right_temperature_c: float
    trencher_stalled: bool
    blocked: bool
    lidar_points: np.ndarray | None  # lidar_layout.POINT_DTYPE, lidar_link frame
    imu: list[ImuReading]  # oldest first
    talons: dict | None  # talon.Status by motor as lance reads it, with Talon commands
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
        talons=False,
        camera_hz=0.0,
        camera_size=(640, 360),
    ):
        """talons: take the motors' commands as TalonBank does, not as Commands.
        camera_hz: how often the front camera takes a picture, 0 for never. It
        does so at the end of a tick, so at most 20 times a second."""
        plan = dict(load_plan(scenario))
        options = dict(scene_options or {})
        if start is not None:
            options['start'] = list(start)
        self.arena = Arena.from_plan(seed, plan, **options)
        if self.arena.match is None:
            self.arena.add_fiducial_boards()
        self.actuation = LanceActuation()
        self.commands = Commands()
        self.talons = TalonBank() if talons else None
        # The controllers' reports as lance gets them; clean ones are the motors' own.
        noisy = talons and not clean
        rng = np.random.default_rng([seed, TALON_STREAM])
        self.readings = TalonReadings(rng) if noisy else None
        self.lidar = lidar
        self.clean = clean
        self.lidar_rng = np.random.default_rng([seed, LIDAR_STREAM])
        self.beam_indices = lidar_layout.beam_indices(KSC)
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
        self.truth = Scorecard(self.arena, TICK_S)

    @property
    def time_s(self):
        return self.num_ticks * TICK_S

    def step(self):
        """Advance one tick with the current commands."""
        arena = self.arena
        previous_pose = arena.R, arena.base
        sweep_start_s = self.time_s
        left_mps, right_mps, tools, stroke = self.inputs()
        blocked = arena.step(left_mps, right_mps, tools, dt=TICK_S, actuator=stroke)
        self.follow_joint()
        self.num_ticks += 1
        self.truth.update(blocked)
        pictured = self.camera_ticks and self.num_ticks % self.camera_ticks == 0
        scene = Scene(arena) if self.lidar or pictured else None
        return Tick(
            time_s=self.time_s,
            sweep_start_s=sweep_start_s,
            base_position_m=arena.base.copy(),
            base_rotation=arena.R.copy(),
            left_travel_m=float(arena.travel[0]),
            right_travel_m=float(arena.travel[1]),
            left_speed_mps=arena.power.left.velocity * METRES_PER_MOTOR_REV,
            right_speed_mps=arena.power.right.velocity * METRES_PER_MOTOR_REV,
            hopper_joint_rad=self.actuation.hopper_joint_rad,
            hopper_joint_radps=self.actuation.hopper_joint_radps,
            hopper_kg=arena.hopper,
            intake_liters=arena.rig.bin.intake_l,
            dumped_kg=arena.rig.bin.discharged_kg - arena.rig.rear_spill_kg,
            trencher_torque_nm=arena.ladder.load.torque_nm,
            trencher_current_a=arena.ladder.load.current_a,
            bus_voltage_v=arena.power.voltage,
            trencher_temperature_c=arena.power.chain.temperature,
            trencher_speed_rps=arena.power.chain.velocity,
            left_current_a=arena.power.left.current,
            right_current_a=arena.power.right.current,
            left_temperature_c=arena.power.left.temperature,
            right_temperature_c=arena.power.right.temperature,
            trencher_stalled=arena.ladder.load.stalled,
            blocked=blocked,
            lidar_points=self.sweep(scene, previous_pose, sweep_start_s) if self.lidar else None,
            imu=self.imu.update(arena.R, arena.base, TICK_S, drive_shares(arena)),
            talons=self.read_talons() if self.talons else None,
            picture=self.take_picture(scene) if pictured else None,
        )

    def read_talons(self):
        """Each controller's report on the tick."""
        reports = self.talons.observe(self.arena, TICK_S)
        if self.readings is None:
            return reports
        power = self.arena.power
        return self.readings.read(reports, power.mean_a, power.battery.ohm, TICK_S)

    def inputs(self):
        """Arena.step's belts, tools and stroke for the commands received."""
        if self.talons:
            return self.talons.prepare(self.arena, TICK_S)
        inputs = self.actuation.prepare(self.commands, TICK_S)
        return (
            inputs.left_mps,
            inputs.right_mps,
            Tools(0, self.commands.trencher_rps, self.commands.hopper_belt_rps),
            robot_interface.joint_angle_to_actuator(self.actuation.hopper_joint_rad),
        )

    def follow_joint(self):
        """The hopper's joint is where the arena's is: a blocked downstroke
        stops it, and Talon commands move it directly."""
        joint, was = self.actuation, self.actuation.hopper_joint_rad
        actual = robot_interface.actuator_to_joint_angle(self.arena.rig.position)
        if abs(actual - was) > 1.0e-9:
            joint.hopper_joint_rad = actual
            joint.hopper_joint_radps = (actual - was) / TICK_S if self.talons else 0.0
        elif self.talons:
            joint.hopper_joint_radps = 0.0

    def sweep(self, scene, previous_pose, sweep_start_s):
        result = scan(scene, previous_pose, self.lidar_rng, self.clean)
        return lidar_layout.pack_sweep(result, KSC, self.beam_indices, round(sweep_start_s * 1e6))

    def take_picture(self, scene):
        return camera(scene, self.camera_matrix, *self.camera_size, self.camera_rng, self.clean)
