"""The door behind the hopper: a panel that hangs from its top edge. Weak
magnets hold it shut. The soil pushes it open, off the belt in an offload or
when the load slides back against it, and it falls shut behind the soil."""

import math

import numpy as np

from ..parameters import value

LENGTH, MASS_KG, MAGNETS_NM, DAMPING = value('hopper', 'door')
HINGE = np.array(value('motion', 'gate_hinge_m'))
WIDTH = value('motion', 'payload')[1]
OVER_BELT = HINGE[2] - value('motion', 'payload')[3]  # of the hinge
G = 9.81
FURTHEST = 2.0  # rad
SUBSTEP_S = 0.005
GRAIN_M = 0.005  # soil this close to the bottom edge has got past it
AT_REST = 0.02  # rad


def soil_push(height, density, friction, lean):
    """The moment (N m) about the hinge of soil that stands to a height against
    the shut door: active earth pressure, up to that of a liquid when the floor
    leans toward the door by as much as the soil holds."""
    holds = max(0.0, math.atan(friction) - lean)
    share = math.tan(math.pi / 4 - holds / 2) ** 2
    force = 0.5 * share * density * G * height**2 * WIDTH
    return force * max(0.0, LENGTH - height / 3)


class Trapdoor:
    def __init__(self):
        self.angle = self.rate = 0.0  # rad from shut, outward
        self.shut = True

    def press(self, moment):
        """Soil leans on the shut door with a moment, and may push it open."""
        if moment > MAGNETS_NM:
            self.shut = False

    def swing(self, plumb, soil, dt):
        """Hang and swing for dt. plumb is the angle at which the door would
        hang still, soil the least angle that leaves room for the soil in it."""
        if soil > 0:
            self.shut = False
        if self.shut:
            # Leaning back far enough, the door's own weight pulls it open.
            self.press(MASS_KG * G * LENGTH / 2 * math.sin(max(0.0, plumb)))
        steps = max(1, round(dt / SUBSTEP_S))
        h = dt / steps
        for _ in range(0 if self.shut else steps):
            pull = -1.5 * G / LENGTH * math.sin(self.angle - plumb) - DAMPING * self.rate
            self.rate += h * pull
            self.angle += h * self.rate
            least = min(soil, FURTHEST)
            if self.angle <= least:  # rests on the soil, or on its frame
                self.rate = max(0.0, (least - self.angle) / h) if soil > 0 else 0.0
                self.rate = min(self.rate, 6.0)
                self.angle = least
            self.angle = min(self.angle, FURTHEST)
        if not self.shut and soil <= 0 and self.angle < AT_REST and plumb < AT_REST:
            self.shut, self.angle, self.rate = True, 0.0, 0.0


def lifted_by(height):
    """The angle at which the door clears a load of this height that the belt
    carries out under it. A door longer than that hangs behind the end of the
    belt and meets only what falls there."""
    if LENGTH > OVER_BELT or height < GRAIN_M:
        return 0.0
    return math.acos(max(-1.0, min(1.0, (OVER_BELT - height) / LENGTH)))


def pushed_by(points):
    """The angle at which the door clears soil at points in the hopper's frame."""
    if not len(points):
        return 0.0
    behind = HINGE[0] - points[:, 0]
    below = HINGE[2] - points[:, 2]
    inside = (np.hypot(behind, below) < LENGTH - GRAIN_M) & (behind > 0) & (below > 0)
    inside &= abs(points[:, 1]) < WIDTH / 2 + 0.02
    if not inside.any():
        return 0.0
    # A few stray grains don't hold a door up.
    return float(np.percentile(np.arctan2(behind[inside], below[inside]), 95))
