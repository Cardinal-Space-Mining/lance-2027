"""The door behind the hopper, and the load that runs out under it."""

import unittest

import numpy as np

from lunasim.sim.arena import Arena
from lunasim.sim.hopper import SETTLED, Hopper
from lunasim.sim.mechanism import CARRY
from lunasim.sim.trapdoor import HINGE, LENGTH, Trapdoor, pushed_by

FAST = 0.4  # m/s of belt, where the ride is roughest


def bed(start=(4.3, 2.4, 0.0)):
    plan = dict(start=list(start), roughness=0, features=[], loose_m=0.01)
    return Arena.from_plan(3, plan)


def bank_ahead(a, slope_deg):
    rise = np.tan(np.radians(slope_deg)) * (a.X - a.pose[0] - 0.6)
    a.z[:] = np.clip(rise, 0, 0.7)
    a.attitude()


class DoorTests(unittest.TestCase):
    def test_magnets_hold_it_until_the_soil_pushes_harder(self):
        door = Trapdoor()
        door.press(2.0)
        door.swing(-0.1, 0.0, 0.05)
        self.assertTrue(door.shut)
        door.press(4.0)
        self.assertFalse(door.shut)

    def test_it_rides_on_the_soil_and_falls_shut_behind_it(self):
        door = Trapdoor()
        for _ in range(10):
            door.swing(-0.1, 0.8, 0.05)
        self.assertGreaterEqual(door.angle, 0.8)
        for _ in range(30):
            door.swing(-0.1, 0.0, 0.05)
        self.assertTrue(door.shut)
        self.assertEqual(door.angle, 0)

    def test_its_own_weight_opens_it_only_when_tipped_far_back(self):
        # The magnets hold 3 N m, more than the hanging door can ever pull.
        door = Trapdoor()
        door.swing(0.6, 0.0, 0.05)
        self.assertTrue(door.shut)
        door.shut = False
        for _ in range(100):
            door.swing(0.4, 0.0, 0.05)
        self.assertAlmostEqual(door.angle, 0.4, delta=0.03)  # hangs plumb

    def test_soil_beyond_its_reach_does_not_push_it(self):
        inside = HINGE + 0.8 * LENGTH * np.array([-np.sin(0.7), 0, -np.cos(0.7)])
        below = HINGE + 1.1 * LENGTH * np.array([-np.sin(0.7), 0, -np.cos(0.7)])
        self.assertAlmostEqual(pushed_by(inside[None]), 0.7)
        self.assertEqual(pushed_by(below[None]), 0)
        self.assertEqual(pushed_by(np.empty((0, 3))), 0)


class LoadTests(unittest.TestCase):
    def test_a_preset_load_lies_as_the_ladder_leaves_it(self):
        for kg in (15.0, 30.0, 55.0):
            hopper = Hopper()
            hopper.heap(kg)
            self.assertAlmostEqual(hopper.kg.sum(), kg)
            np.testing.assert_allclose(hopper.kg, hopper.volume * SETTLED)
            self.assertGreater(hopper.volume[8], 1.5 * hopper.volume[-1])

    def lost(self, kg, nose_up_deg, belt_speed):
        """What runs out in 6 s with the nose held up."""
        hopper, door = Hopper(), Trapdoor()
        hopper.heap(kg)
        pitch = CARRY - np.radians(nose_up_deg)
        out = 0.0
        for _ in range(120):
            if door.shut:
                door.press(hopper.push_on_door(pitch, 0.0, belt_speed))
            slid, _ = hopper.slide(pitch, 0, 0.0, 0.05, belt_speed, not door.shut)
            door.swing(-pitch, 0.4 if slid else 0.0, 0.05)
            out += slid
        self.assertAlmostEqual(out + hopper.kg.sum(), kg)
        return out

    def test_the_load_runs_out_when_tipped_too_far(self):
        # KSC 2026 never held more than 25 kg beyond 16 degrees nose up.
        self.assertEqual(self.lost(55.0, 16, FAST), 0)
        self.assertGreater(self.lost(55.0, 26, FAST), 8)
        self.assertGreater(self.lost(55.0, 32, FAST), self.lost(30.0, 32, FAST))
        self.assertEqual(self.lost(55.0, 26, 0.0), 0)  # standing still it holds

    def test_a_steep_climb_leaves_a_trail_behind_the_robot(self):
        a = bed()
        a.hopper = 58.0
        bank_ahead(a, 28)
        before = a.mass()
        for _ in range(90):
            a.step(FAST, FAST)
        self.assertLess(a.hopper, 52)
        self.assertGreater(a.rig.rear_spill_kg, 5)
        self.assertEqual(a.rig.delivered, 0)  # it is no offload
        self.assertAlmostEqual(a.mass(), before, places=7)

    def test_the_soil_of_an_offload_opens_the_door(self):
        a = bed()
        a.hopper = 40.0
        angles = []
        for _ in range(100):
            a.step(0, 0, 0, True)
            angles.append(a.rig.door.angle)
        self.assertGreater(max(angles), 0.5)
        self.assertLess(max(angles), 1.4)
        self.assertEqual(angles[-1], 0)
        self.assertTrue(a.rig.door.shut)


if __name__ == '__main__':
    unittest.main()
