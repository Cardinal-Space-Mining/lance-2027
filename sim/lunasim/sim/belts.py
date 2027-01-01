"""The tracks' dimensions, from the robot's profile (lunasim/robots/<name>.json)."""

import numpy as np

from ..parameters import value

HALF_GAUGE = value('tracks', 'half_gauge_m')
SHOE_HALF_WIDTH = value('tracks', 'shoe_half_width_m')
CONTACT_HALF_LENGTH = value('tracks', 'contact_half_length_m')
CLEAT_PITCH = value('tracks', 'cleat_pitch_m')
CLEAT_LENGTH = value('tracks', 'cleat_length_m')
CLEAT_HEIGHT = value('tracks', 'cleat_height_m')
SPOIL_EDGE_OFFSET = value('tracks', 'spoil_edge_offset_m')
BELT_HALF_WIDTH = value('tracks', 'belt_half_width_m')
BELT_REAR_X = value('tracks', 'belt_rear_x_m')
BELT_FRONT_X = value('tracks', 'belt_front_x_m')
BELT_FLAT_HALF_LENGTH = value('tracks', 'belt_flat_half_length_m')
BELT_END_RISE = value('tracks', 'belt_end_rise_m_per_m')
BELT_END_COMPLIANCE = value('tracks', 'belt_end_compliance_m')
ROLLER_RADIUS = value('tracks', 'support_roller_radius_m')
BELT_HEIGHT = 2 * ROLLER_RADIUS
# The point the robot turns about, ahead of its origin.
TURN_CENTER_X = value('vehicle', 'turn_center_x_m')
# The most a belt pulls, as a share of the load on it.
TRACK_PULL = value('rocks', 'track_pull_coefficient')
# Effective belt support stations per side, not a count of physical axles.
AXLES = np.linspace(
    *value('tracks', 'support_station_span_m'), value('tracks', 'num_support_stations')
)
SIDES = np.array([HALF_GAUGE, -HALF_GAUGE])
U, V = np.meshgrid(AXLES, SIDES)
