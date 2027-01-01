"""Belts in loose soil: they sink into it at any speed, crumble a rim they would
otherwise balance on, and leave no moved soil standing like the bed."""

import unittest

import numpy as np

from lunasim.sim.arena import Arena
from lunasim.sim.belts import U, V
from lunasim.sim.chassis import STRIPS
from lunasim.sim.ground import local


def bed(loose_m, start=(1.8, 2.5, 0.0)):
    a = Arena.from_plan(3, dict(start=list(start), roughness=0, features=[], loose_m=loose_m))
    a.z.fill(0)
    a.loose.fill(loose_m)
    a.attitude()
    return a


def drive(a, speed, travel_m):
    """The mean height of the soles over the level bed for the last half."""
    ticks = round(travel_m / speed * 20)
    soles = []
    for tick in range(ticks):
        a.step(speed, speed)
        if tick > ticks / 2:
            soles.append((a.base[2] + a.grade[0] * U + a.grade[1] * V).mean())
    return np.mean(soles)


class SinkingTests(unittest.TestCase):
    def test_the_belts_sink_at_any_speed(self):
        slow, fast = (drive(bed(0.2), speed, 1.4) for speed in (0.3, 1.0))
        self.assertLess(slow, -0.012)
        self.assertLess(fast, 0.6 * slow)

    def test_firm_ground_below_holds_thin_cover(self):
        self.assertGreater(drive(bed(0.03), 0.3, 0.8), -0.012)

    def test_mass_is_kept(self):
        a = bed(0.2)
        before = a.mass()
        drive(a, 0.6, 1.0)
        self.assertAlmostEqual(a.mass(), before, places=6)

    def test_a_rim_crumbles_under_a_belt(self):
        a = bed(0.04)
        a.step(0, 0)
        u, _ = local(a.X - a.pose[0], a.Y - a.pose[1], a.pose[2])
        # Soil someone heaped up in front of the robot, across its way.
        rim = np.maximum(0, 0.07 - 0.6 * abs(u - 0.75))
        a.z += rim
        a.loose += rim
        a.chassis.ground[:] = 0
        highest, pitch = 0.0, [a.grade[0]]
        for _ in range(50):
            a.step(0.6, 0.6)
            highest = max(highest, a.base[2])
            pitch.append(a.grade[0])
        # The nose does not jump up over it either.
        self.assertLess(highest, 0.012)
        self.assertLess(np.degrees(abs(np.diff(pitch)).max()), 2.0)
        under = abs(abs(a.Y - a.pose[1]) - abs(V[0, 0])) < STRIPS.max()
        crest = under & (abs(u - 0.75) < 0.05)
        self.assertLess(a.z[crest].mean(), 0.035)

    def test_pressed_spoil_does_not_stand_like_the_bed(self):
        """A bank of the bed stands; one of soil that was moved slides, however
        hard it was pressed."""
        steepest = {}
        for name in ('bed', 'moved'):
            a = bed(0.0, start=(4.6, 2.5, 0.0))
            if name == 'moved':
                a.step(0, 0)
            bank = (abs(a.X - 4.6) < 0.3) & (abs(a.Y - 1.6) < 0.12)
            a.z[bank] += 0.08
            for _ in range(60):
                a.step(0, 0)
            drop = abs(np.diff(a.z[:, 460]))[120:200]
            steepest[name] = drop.max() / 0.01
        self.assertGreater(steepest['bed'], 3)
        self.assertLess(steepest['moved'], 1.5)


if __name__ == '__main__':
    unittest.main()
