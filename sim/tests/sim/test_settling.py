"""Soil that comes to rest: piles behind the lip, slides the robot drove away
from, gaps beside rocks, and banks against the hull."""

import unittest

import numpy as np
from scipy.ndimage import distance_transform_edt

from lunasim.sim import finish
from lunasim.sim.arena import Arena
from lunasim.sim.ground import CELL, RATIO
from lunasim.sim.plough import bank_push

STEEP = 1.4  # m/m, where of moved soil only faces of a centimetre or two stand


def bed(start, loose_m=0.02, features=()):
    plan = dict(start=start, roughness=0, features=list(features), loose_m=loose_m)
    return Arena.from_plan(3, plan)


def steep_cells(a, where):
    """Open cells within a mask that drop steeply to a neighbour."""
    count = 0
    for axis in (0, 1):
        drop = abs(np.diff(a.z, axis=axis)) / CELL > STEEP
        one, other = np.s_[:-1], np.s_[1:]
        if axis:
            one, other = np.s_[:, :-1], np.s_[:, 1:]
        open_ground = where[one] & where[other] & ~a.fixed[one] & ~a.fixed[other]
        count += (drop & open_ground).sum()
    return count


class PileTests(unittest.TestCase):
    def ridge(self, a, crest_behind_m, top_m):
        """Earlier dumps have left a ridge: its crest so far behind the lip, its top
        above the lip."""
        while not a.rig.unloading:
            a.step(0, 0, 0, True)  # raises the lip and opens the gate
        lip = a.rig.lip(a).position
        away = np.hypot(a.X - lip[0] + crest_behind_m, np.maximum(abs(a.Y - lip[1]) - 0.3, 0))
        behind = a.X < a.pose[0] - 0.5
        a.z[:] = np.where(behind, np.maximum(lip[2] + top_m - 0.7 * away, 0), 0)
        a.loose[:] = np.maximum(a.z, 0.02)
        return behind

    def test_a_load_pushes_onto_a_pile_until_the_pile_stands_above_it(self):
        a = bed([4.6, 2.5, 0.0])
        behind = self.ridge(a, 0.1, -0.03)
        for _ in range(4):
            a.rig.bin.preload(45)
            before, held_back = a.mass(), []
            for _ in range(60):
                a.step(0, 0, 0, True)
                held_back.append(a.rig.held_back)
            self.assertAlmostEqual(a.mass(), before, places=6)
        above = a.z[behind] - a.rig.lip(a).position[2]
        # Its momentum and the belt carry it onto a crest as high as the lip, but not
        # onto one that is higher than the load on the belt.
        self.assertGreater(np.sort(above)[-100], 0.04)
        self.assertLess(np.sort(above)[-100], 0.24)
        self.assertTrue(any(held_back[-20:]))  # it creeps on in bursts
        self.assertGreater(a.hopper, 1.5)

        # Driving on a little makes room again.
        kept, x = a.hopper, a.pose[0]
        while a.pose[0] < x + 0.08:
            a.step(0.2, 0.2, 0, True)
        for _ in range(60):
            a.step(0, 0, 0, True)
        self.assertLess(a.hopper, 0.2 * kept)

    def test_only_the_soil_at_the_lip_holds_a_load_back(self):
        a = bed([4.6, 2.5, 0.0])
        # The robot has driven on from a pile higher than its lip: 14 cm of room.
        self.ridge(a, 0.22, 0.02)
        a.rig.bin.preload(45)
        for _ in range(10):
            a.step(0, 0, 0, True)
            self.assertFalse(a.rig.held_back)
        self.assertGreater(a.rig.load_speed, 0.9 * a.rig.belt_speed)

    def test_soil_that_has_come_to_rest_no_longer_pushes_on_a_load(self):
        a = bed([4.6, 2.5, 0.0])
        a.rig.stream.push_back = 40.0  # of the last grains of an earlier dump
        a.rig.bin.preload(2)
        for _ in range(100):
            a.step(0, 0, 0, True)
        self.assertLess(a.hopper, 0.1)

    def test_a_pile_goes_on_sliding_after_the_robot_has_left(self):
        a = bed([4.6, 2.5, 0.0])
        a.z.fill(0)
        a.attitude()
        pile = (abs(a.X - 2.6) < 0.15) & (abs(a.Y - 2.5) < 0.15)
        a.z[pile] = a.loose[pile] = 0.25
        a.damage[pile] = 0.25 * RATIO  # moved here
        a.slides.landed(*np.nonzero(pile))
        before = a.mass()
        a.step(0, 0)
        steep = steep_cells(a, a.X < 3.2)
        self.assertGreater(steep, 500)
        slid = a.slides.moving.sum()
        for _ in range(100):
            a.step(0, 0)
        self.assertLess(steep_cells(a, a.X < 3.2), 0.2 * steep)
        self.assertAlmostEqual(a.mass(), before, places=7)
        self.assertLess(a.slides.moving.sum(), 0.35 * slid)  # and comes to rest


class GapTests(unittest.TestCase):
    def test_soil_squeezed_against_a_rock_stays_a_heap(self):
        # A fin 30 cm high once rose between the belt and the rock.
        rock = ['rock', 5.35, 3.12, 0.38, 0.34, 0.24, 'block']
        a = bed([5.0, 2.5, 0.0], loose_m=0.09, features=[rock])
        ground, before = a.z.copy(), a.mass()
        near = (distance_transform_edt(~a.fixed) < 8) & ~a.fixed
        highest = 0.0
        for left, right, ticks in ((-0.25, 0.25, 40), (0.25, -0.25, 80)):
            for _ in range(ticks):
                a.step(left, right)
                highest = max(highest, (a.z - ground)[near].max())
        self.assertLess(highest, 0.18)
        self.assertAlmostEqual(a.mass(), before, places=7)


class BankTests(unittest.TestCase):
    def test_a_higher_bank_pushes_back_harder(self):
        a = bed([5.6, 3.6, 0.0], loose_m=0.09)
        push = []
        for height in (0.0, 0.1, 0.2, 0.3):
            a.z[:] = np.where(a.X < a.pose[0] - 0.49, height, 0)
            push.append(bank_push(a, -1))
            self.assertEqual(bank_push(a, 1), 0)  # nothing ahead
        self.assertEqual(push[0], 0)
        self.assertTrue(np.all(np.diff(push[1:]) > 50), push)

    def test_the_hull_does_not_back_through_a_bank(self):
        # It once drove its tail 50 cm into one and the soil swelled up to the
        # level of the ground around the pit.
        a = bed([5.1, 3.5, 0.0])
        out = np.hypot(np.maximum(abs(a.X - 5.3) - 1.0, 0), np.maximum(abs(a.Y - 3.5) - 0.62, 0))
        a.z[:] = np.minimum(0, 0.75 * out - 0.35)
        a.loose[:] = np.minimum(0.2, a.z + 0.45)
        a.attitude()
        before = a.mass()
        for _ in range(120):
            a.step(-0.15, -0.15)
        self.assertGreater(a.pose[0], 4.45)
        self.assertLess(a.chassis.speed, 0.02)
        self.assertAlmostEqual(a.mass(), before, places=6)

    def test_a_loose_slope_ahead_is_still_climbed(self):
        # 27 degrees. From 31 on, near the angle at which loose soil slides, it digs in.
        a = bed([4.3, 2.4, 0.0])
        start = a.pose[0]
        a.z[:] = np.clip(0.5 * (a.X - start - 0.75), 0, 0.3)
        a.loose[:] = np.maximum(a.z, 0.03)
        a.attitude()
        for _ in range(130):
            a.step(0.29, 0.29)
        self.assertGreater(a.pose[0], start + 1.1)
        self.assertGreater(a.base[2], 0.12)


class CrumbTests(unittest.TestCase):
    def test_moved_soil_shows_new_crumbs_and_still_soil_keeps_its_own(self):
        a = bed([4.6, 2.5, 0.0])
        a.finish.cells.fill(0)
        a.rig.bin.preload(25)
        ground = a.z.copy()
        for _ in range(130):
            a.step(0, 0, 0, True)
        rise = a.z - ground
        turned = a.finish.cells[..., finish.TURNED]
        self.assertGreater(np.median(turned[rise > 0.05]), 0.02)
        still = a.X > a.pose[0] + 0.8
        self.assertEqual(turned[still].max(), 0)


if __name__ == '__main__':
    unittest.main()
