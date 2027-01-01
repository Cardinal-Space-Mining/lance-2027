"""Track shear mobilization at the common CPU/CUDA contact boundary."""

import numpy as np

from ..parameters import value
from . import packing
from .belts import (
    AXLES,
    CONTACT_HALF_LENGTH,
    HALF_GAUGE,
    SHOE_HALF_WIDTH,
    TRACK_PULL,
    TURN_CENTER_X,
)
from .ground import AREA, COMPACT_REPOSE_SLOPE, LOOSE_REPOSE_SLOPE

LENGTH = value('soil', 'shear_length_m')


def mobilize(previous, displacement):
    """Vector Janosi-Hanamoto response. A reversal first unloads prior shear."""
    distance = np.linalg.norm(displacement, axis=1, keepdims=True)
    direction = displacement / np.maximum(distance, 1e-15)
    return previous + (direction - previous) * (-np.expm1(-distance / LENGTH))


class Shear:
    def __init__(self, shape):
        self.state = np.zeros((*shape, 2))
        self.cells = np.array([], int), np.array([], int)
        self.force = np.zeros(2)
        self.capacity = None
        self.heading = 0.0

    def update(self, a, s, left, right, speed, omega, dt):
        yaw = a.pose[2]
        rows, cols, u, v = a.nearby.around_belts(a, s)
        belts = (abs(u) < CONTACT_HALF_LENGTH) & (abs(abs(v) - HALF_GAUGE) < SHOE_HALF_WIDTH)
        belts &= ~a.fixed[s][rows, cols]
        rows, cols, u, v = rows[belts], cols[belts], u[belts], v[belts]
        cells = rows + s[0].start, cols + s[1].start
        old = self.state[cells]
        # Only uninterrupted contact retains elastic shear. Pore closure and
        # peak pressure remain in the terrain on leaving the footprint.
        self.state[self.cells] = 0.0
        self.cells = cells
        self.mobilized = np.zeros(a.z[s].shape)
        self.capacity = 0.0
        angle = self.heading - yaw
        self.heading = yaw
        c, sine = np.cos(angle), np.sin(angle)
        prior = old @ np.array([[c, sine], [-sine, c]])
        for k, (side, belt) in enumerate(((1, left), (-1, right))):
            self.force[k] = 0.0
            select = side * v > 0
            r, j = rows[select], cols[select]
            load = a.chassis.forces[k]
            if not len(r) or load.sum() < 1:
                continue
            along = u[select]
            support = np.interp(along, AXLES, load)
            normal = support * (load.sum() / max(support.sum(), 1e-12))
            slip = belt - (speed - omega * side * HALF_GAUGE)
            sideways = omega * (along - TURN_CENTER_X)
            delta = np.column_stack((np.full_like(along, slip), sideways)) * dt
            stress = mobilize(prior[select], delta)
            stress[normal <= 0] = 0
            self.state[r + s[0].start, j + s[1].start] = stress
            self.mobilized[r, j] = np.linalg.norm(stress, axis=1)
            packed = packing.strength(a.loose[s][r, j], a.damage[s][r, j])
            friction = LOOSE_REPOSE_SLOPE + (COMPACT_REPOSE_SLOPE - LOOSE_REPOSE_SLOPE) * packed
            strength = normal * friction + AREA * packing.COHESION * packed * (normal > 0)
            self.capacity += strength.sum() * TRACK_PULL / COMPACT_REPOSE_SLOPE
            self.force[k] = max(0.0, np.sign(belt) * (strength @ stress[:, 0]))
