"""A sweep as the robot's LiDAR driver gives it (src/lidar/scan.hpp): an image of 14 layers by
360 columns. Every beam always points the same way, so a distance for each says everything.

The firing table from KSC (sensors/data/ksc136.npz) lands on that grid to 0.006 degrees.
"""

from dataclasses import dataclass

import numpy as np

from ..sensors.scene import KSC

NUM_LAYERS, NUM_COLUMNS = 14, 360
NUM_BEAMS = NUM_LAYERS * NUM_COLUMNS
REFLECTOR = 1  # LidarScan.FLAG_REFLECTOR
# The sensor counts return strength to 65535 in steps of 128.
INTENSITY_STEP, INTENSITY_STEPS = 128, 512


def cells_of(beams):
    """Which cell of the image each row of a beam table fills (columns: time in the turn,
    layer, direction)."""
    _, layers = np.unique(beams[:, 1], return_inverse=True)
    columns = np.floor(beams[:, 0] * NUM_COLUMNS).astype(int)
    return layers * NUM_COLUMNS + columns


CELLS = cells_of(KSC)


@dataclass
class Scan:
    """One turn. 0 mm is no return."""

    range_mm: np.ndarray
    intensity: np.ndarray
    flags: np.ndarray


def as_image(sweep):
    """A scene.scan() result as a Scan."""
    cells = CELLS[sweep['beam']]
    range_mm = np.linalg.norm(sweep['pts_mm'], axis=1)
    strength = np.where(sweep['reflective'], 1.0, sweep['intensity'])
    steps = np.rint(strength * INTENSITY_STEPS)

    scan = Scan(
        np.zeros(NUM_BEAMS, np.uint16),
        np.zeros(NUM_BEAMS, np.uint16),
        np.zeros(NUM_BEAMS, np.uint8),
    )
    scan.range_mm[cells] = np.rint(range_mm)
    scan.intensity[cells] = np.maximum(0, INTENSITY_STEP * steps - 1)
    scan.flags[cells] = REFLECTOR * sweep['reflective']
    return scan
