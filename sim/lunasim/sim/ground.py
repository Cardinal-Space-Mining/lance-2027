"""The bed's grid, the soil constants that most of the simulation shares, and
turning between the arena's frame and the robot's."""

import numpy as np
from scipy.spatial.transform import Rotation

from ..parameters import value

CELL = 0.01
AREA = CELL**2
FLOOR = -0.45
# The KSC arena's soil bed (m), and where its cells are.
W, H = 6.88, 5.0
Y, X = np.mgrid[:501, :689] * CELL
# Physical constants, with units and sources, are in parameters.json.
COMPACT_DENSITY = value('soil', 'compact_density_kg_per_m3')
LOOSE_DENSITY = value('soil', 'loose_density_kg_per_m3')
RATIO = LOOSE_DENSITY / COMPACT_DENSITY
LOOSE_REPOSE_SLOPE = value('soil', 'loose_repose_slope')
COMPACT_REPOSE_SLOPE = value('soil', 'compact_repose_slope')


def rotation(yaw, pitch=0, roll=0):
    if not pitch and not roll:
        # As SciPy rounds it, by way of the quaternion, but without its checks.
        half_cos, half_sin = np.cos(yaw / 2), np.sin(yaw / 2)
        c = -(half_sin * half_sin) + half_cos * half_cos
        s = 2 * (half_sin * half_cos)
        one = half_sin * half_sin + half_cos * half_cos
        return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, one]])
    return Rotation.from_euler('ZYX', [yaw, pitch, roll]).as_matrix()


def local(x, y, a):
    """Offsets x, y in the arena's frame, in one turned by a."""
    return np.cos(a) * x + np.sin(a) * y, -np.sin(a) * x + np.cos(a) * y


def box(center, size):
    """The corners of a box."""
    return np.indices((2, 2, 2)).reshape(3, -1).T * size + np.array(center) - np.array(size) / 2
