"""How the load lies in the hopper: heaps, slides and soil on its way in."""

import unittest

import numpy as np

from lunasim.sim import heap
from lunasim.sim.hopper import (
    AREA,
    CEILING,
    CHAIN_SPEED,
    LENGTH,
    LOOSE,
    PITCH,
    SECTIONS,
    SETTLED,
    Hopper,
)

ROLL = 0.2  # rad


def loaded(section=12, liters=4.0, lane=0.0):
    """A hopper with one pile of settled soil on the belt."""
    hopper = Hopper(3)
    addition = np.zeros(SECTIONS)
    addition[section - 1 : section + 2] = liters / 3000
    hopper._land(addition, 0.0, lane)
    hopper.volume += addition
    hopper.kg[:] = hopper.volume * SETTLED
    return hopper


def rest(hopper, pitch=0.0, roll=0.0, speed=0.0, ticks=80):
    for _ in range(ticks):
        hopper.slide(pitch, roll, speed, 0.05)
    return hopper


def middle(hopper):
    """Where the load's centre lies along and across the belt."""
    cells = hopper.volume[:, None] * hopper.spread.share
    along = (cells.sum(axis=1) * np.arange(SECTIONS)).sum() / cells.sum()
    return along, (cells.sum(axis=0) * heap.Y).sum() / cells.sum()


class HeapTest(unittest.TestCase):
    def test_a_cliff_slides_until_it_holds_and_loses_nothing(self):
        hopper = loaded()
        kg, volume = hopper.kg.sum(), hopper.volume.sum()
        rest(hopper)
        self.assertAlmostEqual(hopper.kg.sum(), kg, places=12)
        self.assertAlmostEqual(hopper.volume.sum(), volume, places=15)
        np.testing.assert_allclose(hopper.spread.share.sum(axis=1), 1)
        self.assertGreaterEqual(hopper.spread.share.min(), 0)
        steepest = np.abs(np.diff(hopper.volume / AREA)).max() / PITCH
        self.assertGreater(steepest, 0.5)
        self.assertLess(steepest, 1.0)
        self.assertGreater(np.count_nonzero(hopper.volume > 1e-6), 5)
        settled = hopper.volume.copy()
        rest(hopper, ticks=5)
        np.testing.assert_allclose(hopper.volume, settled, atol=1e-7)

    def test_the_load_moves_the_way_the_hopper_leans(self):
        level = middle(rest(loaded()))
        front_down = middle(rest(loaded(), pitch=0.3))
        left_up = middle(rest(loaded(), roll=ROLL))
        self.assertLess(front_down[0], level[0] - 0.2)
        self.assertLess(left_up[1], level[1] - 0.004)

    def test_empty_sections_give_nothing_however_far_the_hopper_leans(self):
        for lean in (0.4, -0.4):
            hopper = loaded()
            hopper.kg[:] = hopper.volume * LOOSE  # the weakest soil
            kg = hopper.kg.sum()
            for _ in range(60):
                hopper.slide(lean, lean, CHAIN_SPEED, 0.05)
                self.assertGreaterEqual(hopper.volume.min(), 0)
                self.assertGreaterEqual(hopper.spread.share.min(), 0)
            self.assertAlmostEqual(hopper.kg.sum(), kg, places=12)
            np.testing.assert_allclose(hopper.kg, hopper.volume * LOOSE)

    def test_a_running_ladder_shakes_the_heap_flatter(self):
        still, shaken = Hopper(1), Hopper(1)
        for hopper, speed in ((still, 0.0), (shaken, CHAIN_SPEED)):
            hopper.receive(6.0, 6.0 / 1500, 0.0, speed)
            rest(hopper, speed=speed)
        self.assertLess(shaken.profile(0.1).max(), still.profile(0.1).max())

    def test_nothing_stands_above_the_walls(self):
        hopper = Hopper()
        for _ in range(60):
            hopper.receive(1.5, 1.5 / 1500, 0.25, CHAIN_SPEED, 0.1)
            hopper.slide(0.25, ROLL, CHAIN_SPEED, 0.05)
            height = hopper.volume[:, None] / AREA * hopper.spread.share * heap.ACROSS
            self.assertTrue(np.all(height <= CEILING[:, None] + 1e-9))
        self.assertGreater(hopper.liters, 25)

    def test_each_scoop_heaps_soil_on_its_own_side(self):
        for lane in (-0.09, 0.09):
            hopper = Hopper()
            hopper.receive(1.0, 1.0 / 1500, 0.0, CHAIN_SPEED, lane)
            self.assertGreater(middle(hopper)[1] * np.sign(lane), 0.04)

    def test_the_drawn_load_rides_the_belt_without_jumps(self):
        hopper = rest(loaded(section=8))
        along = np.linspace(0, LENGTH, 200)
        crest, highest = [], []
        for _ in range(30):
            hopper.move(PITCH / 7, 0.0)
            profile = hopper.profile(along).mean(axis=1)
            crest.append((profile * along).sum() / profile.sum())
            highest.append(profile.max())
        np.testing.assert_allclose(np.diff(crest), PITCH / 7, rtol=0.35)
        self.assertLess(np.ptp(highest), 0.012)

    def test_soil_falls_from_the_crest_onto_the_load(self):
        hopper = Hopper()
        hopper.receive(1.0, 1.0 / 1500, 0.0, CHAIN_SPEED)
        falling = hopper.falling
        self.assertAlmostEqual(falling.volume.sum(), 1.0 / 1500)
        kg = hopper.kg.sum()
        highest = [falling.points[:, 2].max()]
        for _ in range(12):
            hopper.slide(0.0, 0.0, CHAIN_SPEED, 0.05)
            if len(falling.volume):
                highest.append(falling.points[:, 2].max())
        self.assertGreater(len(highest), 3)
        self.assertLess(highest[-1], highest[0] - 0.1)
        self.assertEqual(len(falling.volume), 0)
        self.assertAlmostEqual(hopper.kg.sum(), kg, places=12)

    def test_the_same_seed_heaps_the_same(self):
        piles = [rest(loaded(), ticks=10).spread.share for _ in range(2)]
        np.testing.assert_array_equal(*piles)


if __name__ == '__main__':
    unittest.main()
