"""The robot's actuation, as the ROS bridge needs it for the csm-sim topic contract.

The profile supplies LANCE's gearing and joint limits, csm-sim's belt
geometry and dead zones, and the calibrated soil response.
"""

import math

from ..parameters import value

# --- Tracks ------------------------------------------------------------------
TRACK_SEPARATION_M = value('actuation', 'track_separation_m')

# --- Hopper joint and cutter depth -------------------------------------------
HOPPER_JOINT_NAME = value('actuation', 'hopper_joint_name')
# linearActuatorToJointAngle: actuator 0 (fully extended) is the lowest angle.
ACTUATOR_LOWEST_ANGLE_DEG, ACTUATOR_HIGHEST_ANGLE_DEG = value('actuation', 'actuator_angle_deg')
# Mining depth ~ MINING_DEPTH_FX_SLOPE * (normalized actuator) + OFFSET.
MINING_DEPTH_FX_OFFSET, MINING_DEPTH_FX_SLOPE = value('actuation', 'mining_depth_fit')
MINING_MAX_DEPTH_M = value('actuation', 'mining_max_depth_m')
# motor_sim starts the hopper actuator here.
ACTUATOR_START_POSITION = value('actuation', 'actuator_start_position')

# --- Trencher ----------------------------------------------------------------
TRENCHER_DEADZONE_RPS = value('actuation', 'trencher_deadzone_rps')

# --- Soil --------------------------------------------------------------------
# Loose regolith density in LunaSIM's arena (parameters.json).
LOOSE_DENSITY_KG_PER_M3 = float(value('soil', 'loose_density_kg_per_m3'))


def actuator_to_joint_angle(actuator_position):
    """Normalized actuator position [0, 1] to hopper joint angle (rad)."""
    range_deg = ACTUATOR_HIGHEST_ANGLE_DEG - ACTUATOR_LOWEST_ANGLE_DEG
    return math.radians(ACTUATOR_LOWEST_ANGLE_DEG + actuator_position * range_deg)


def joint_angle_to_actuator(angle_rad):
    """Inverse of actuator_to_joint_angle."""
    range_deg = ACTUATOR_HIGHEST_ANGLE_DEG - ACTUATOR_LOWEST_ANGLE_DEG
    return (math.degrees(angle_rad) - ACTUATOR_LOWEST_ANGLE_DEG) / range_deg


def actuator_to_mining_depth(actuator_position):
    """Cutter depth (m) below the track contact plane, 0 when raised."""
    depth_m = MINING_DEPTH_FX_OFFSET + MINING_DEPTH_FX_SLOPE * actuator_position
    return min(max(depth_m, 0.0), MINING_MAX_DEPTH_M)


MIN_JOINT_ANGLE_RAD = actuator_to_joint_angle(1.0)
MAX_JOINT_ANGLE_RAD = actuator_to_joint_angle(0.0)
