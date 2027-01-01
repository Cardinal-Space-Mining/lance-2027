"""Turn the Gazebo-level actuator commands from lance motor_sim into Arena inputs.

motor_sim (lance `src/motor_sim.cpp`, preset `lance2_gz_sim`) publishes what the
Gazebo plugins consume, and the bridge takes the same messages (LS-02, #3):

- `/cmd_vel` twist -> left and right belt speeds (m/s);
- `/dump_cmd_vel` hopper joint velocity (rad/s) -> joint angle -> cutter depth;
- `/trencher_vel` motor turns/s -> cut only while the trencher spins;
- `/hopper_belt_vel` motor turns/s -> the shared conveyor: belt travel moves the
  load rearward in bins. Material at the lip discharges at the calibrated rate.

No ROS imports here, so the model is tested without a ROS install.
"""

from dataclasses import dataclass

from . import robot_interface


@dataclass
class Commands:
    """Latest command values, as received. Units follow the topics."""

    linear_mps: float = 0.0
    angular_radps: float = 0.0
    hopper_joint_radps: float = 0.0
    trencher_rps: float = 0.0
    hopper_belt_rps: float = 0.0


@dataclass
class StepInputs:
    """Arguments for one Arena.step."""

    left_mps: float
    right_mps: float
    cut_depth_m: float


class LanceActuation:
    """Hopper joint and differential drive for one simulated LANCE-2."""

    def __init__(self, actuator_position=robot_interface.ACTUATOR_START_POSITION):
        self.hopper_joint_rad = robot_interface.actuator_to_joint_angle(actuator_position)
        self.hopper_joint_radps = 0.0

    def prepare(self, commands, dt):
        """Advance the joint and return this step's Arena inputs."""
        self.move_hopper_joint(commands.hopper_joint_radps, dt)
        half_separation_m = robot_interface.TRACK_SEPARATION_M / 2
        return StepInputs(
            left_mps=commands.linear_mps - commands.angular_radps * half_separation_m,
            right_mps=commands.linear_mps + commands.angular_radps * half_separation_m,
            cut_depth_m=self.cut_depth(commands.trencher_rps),
        )

    def move_hopper_joint(self, velocity_radps, dt):
        target_rad = self.hopper_joint_rad + velocity_radps * dt
        clamped_rad = min(
            max(target_rad, robot_interface.MIN_JOINT_ANGLE_RAD),
            robot_interface.MAX_JOINT_ANGLE_RAD,
        )
        self.hopper_joint_radps = velocity_radps if clamped_rad == target_rad else 0.0
        self.hopper_joint_rad = clamped_rad

    def cut_depth(self, trencher_rps):
        if abs(trencher_rps) < robot_interface.TRENCHER_DEADZONE_RPS:
            return 0.0
        actuator_position = robot_interface.joint_angle_to_actuator(self.hopper_joint_rad)
        return robot_interface.actuator_to_mining_depth(actuator_position)
