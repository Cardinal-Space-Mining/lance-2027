"""How the running drives shake the LiDAR on its mount.

Its IMU reads some of that (ros/imu.py), and its beams swing with it (scene.scan):
by about 0.08 degrees at KSC 2026 with the robot at speed, 4 mm of height at 3 m,
in no order from one 4 ms to the next. Perception cannot undo it with the IMU,
whose attitude showed no trace of the same motion (docs/calibration.md, The
multiScan136).
"""

import numpy as np

from ..parameters import value
from ..sim.mechanism import BELT_MAX, CHAIN_MAX

TRACK_MAX = value('teleop', 'track_max_rps')
GROWTH = value('sensors', 'imu_vibration_growth')
BEAM_SHAKING = np.radians(value('sensors', 'lidar_shaking_deg'))
SPELLS = 12  # of a sweep, from one jolt to the next


def drive_shares(arena):
    """How fast the tracks, chain and belt run, of full speed."""
    power = arena.power
    tracks = max(abs(power.left.velocity), abs(power.right.velocity))
    return np.array(
        [tracks / TRACK_MAX, power.chain.velocity / CHAIN_MAX, power.belt.velocity / BELT_MAX]
    )


def strength(shares, by_drive):
    """The RMS of the shaking, for a row of by_drive each for the tracks, chain
    and belt at full speed."""
    shares = np.abs(shares)
    grown = np.clip(shares, 0, 1) ** GROWTH * (shares > 0.01)
    return np.sqrt((grown**2) @ np.square(by_drive))


def swing(rng, at, size):
    """The small turn (rad, about three axes) of each beam fired at a share `at`
    of a sweep: size is its RMS about each axis, averaged over a spell."""
    # A spell's average of two jolts is 1 / sqrt(2) of one.
    jolts = rng.normal(0, np.sqrt(2) * size, (SPELLS + 1, 3))
    spells = np.arange(SPELLS + 1) / SPELLS
    return np.stack([np.interp(at, spells, axis) for axis in jolts.T], axis=1)
