"""Checks for material carried through the bucket, hopper and belt."""

import unittest

import numpy as np
from scipy.ndimage import median_filter

from lunasim.sim import hopper as geometry
from lunasim.sim.arena import Arena
from lunasim.sim.hopper import (
    AREA,
    BRIM,
    CEILING,
    COMPACT,
    CREST_KEEP,
    CUT_KEEP,
    HEIGHT,
    LOOSE,
    PITCH,
    SETTLED,
    Hopper,
    crumble,
)
from lunasim.sim.mechanism import CHAIN_SPEED, Tools, pitch_for_depth
from lunasim.viewer.controls import ManualInput


class HopperTests(unittest.TestCase):
    def test_clods_and_vibration(self):
        hopper = Hopper()
        kg = 10.0
        cut = crumble(kg, kg / COMPACT, CUT_KEEP)
        crest = crumble(kg, cut, CREST_KEEP)
        self.assertLess(kg / COMPACT, cut)
        self.assertLess(cut, crest)
        self.assertLess(crest, kg / LOOSE)
        self.assertEqual(hopper.receive(kg, crest, 0.0, CHAIN_SPEED), 0.0)
        hopper.settle(0)
        self.assertAlmostEqual(hopper.liters, crest * 1000)
        hopper.settle(3)
        self.assertLess(hopper.liters, hopper.intake_l)
        self.assertGreater(hopper.liters, 1000 * kg / SETTLED)
        hopper.settle(1000)
        self.assertAlmostEqual(hopper.liters, 1000 * kg / SETTLED)
        self.assertAlmostEqual(hopper.kg.sum(), kg)

    def test_rearward_slide_extends_the_front_heap(self):
        # A release aimed exactly at the front rim has no flight distance
        # over the belt. Its horizontal momentum still carries soil rearward.
        drop = geometry.LIP_Z + geometry.LIP_RADIUS - geometry.BASE - HEIGHT
        release = (geometry.LIP_X - geometry.RIM_X) / np.sqrt(2 * drop / 9.81)
        hopper = Hopper()
        at_rest = hopper.capacity_l
        hopper.aim(0.0, release / geometry.RELEASE)
        self.assertGreater(hopper.capacity_l, at_rest + 0.01)
        self.assertLess(hopper.capacity_l, BRIM * 1000)

    def test_wedge_and_belt(self):
        hopper = Hopper()
        angle = pitch_for_depth(0.07683)
        hopper.aim(angle, 0)
        slow = hopper.capacity_l
        overflow = hopper.receive(BRIM * LOOSE, BRIM, angle, CHAIN_SPEED)
        self.assertTrue(hopper.full)
        self.assertGreater(hopper.liters, slow)
        self.assertLess(hopper.liters, 1000 * BRIM)
        self.assertAlmostEqual(hopper.kg.sum() + overflow, BRIM * LOOSE)
        heights = hopper.volume / AREA
        self.assertTrue(np.all(heights <= CEILING + 1.0e-12))
        peak = np.argmax(heights)
        self.assertGreater(peak, 0)
        self.assertEqual(heights[-1], 0.0)
        rear = heights[peak + 1 :]
        slope = np.diff(rear[rear > 0])
        np.testing.assert_allclose(slope, slope[0])
        self.assertLess(slope[0], 0)
        self.assertLessEqual(heights[peak], HEIGHT)
        held = hopper.liters
        self.assertEqual(hopper.move(3 * PITCH, 1.0), (0.0, 0.0))
        self.assertFalse(hopper.full)
        self.assertGreater(hopper.capacity_l, held)
        self.assertAlmostEqual(hopper.liters, held)
        self.assertEqual(hopper.receive(1.0, 1 / LOOSE, angle, CHAIN_SPEED), 0.0)

    def test_increment_only_releases_the_swept_part_of_the_rear_section(self):
        h = Hopper()
        h.kg[-2] = 0.25
        h.volume[-2] = 0.25 / SETTLED
        self.assertEqual(h.move(PITCH, 1), (0.0, 0.0))
        self.assertAlmostEqual(h.move(PITCH / 4, 1)[0], 0.0625)
        self.assertEqual(h.move(0, 1), (0.0, 0.0))
        self.assertAlmostEqual(h.move(3 * PITCH / 4, 1)[0], 0.1875)
        self.assertAlmostEqual(h.discharged_kg, 0.25)
        self.assertAlmostEqual(h.liters, 0.0)

    def test_same_mass_offloads_into_less_volume_with_settled_clods(self):
        def pile(density):
            a = Arena(11, 0, [])
            a.z.fill(0)
            a.loose.fill(0)
            a.attitude()
            # Use the same initial mass and distribution for both runs.
            a.rig.bin.volume[:] = CEILING * AREA * (37.7 / (BRIM * density))
            a.rig.bin.kg[:] = a.rig.bin.volume * density
            initial = a.mass()
            for _ in range(130):
                a.step(0, 0, 0, True)
            self.assertAlmostEqual(a.mass(), initial, places=7)
            self.assertAlmostEqual(a.rig.delivered, 37.7)
            z = a.z[~a.fixed]
            if density == SETTLED:
                # Clods stand on the pile, but no narrow spike: at its highest
                # it is a few centimetres across.
                spike = a.z - median_filter(a.z, 5)
                self.assertLess(spike[~a.fixed].max(), 0.03)
            return z.sum(), z.max()

        loose, settled = pile(LOOSE), pile(SETTLED)
        self.assertLess(settled[0], loose[0])
        # LiDAR: KSC run 2's first dump stood 153 mm high at its 98th percentile.
        for _, top in (loose, settled):
            self.assertGreater(top, 0.11)
            self.assertLess(top, 0.23)

    def test_offload_bursts_beyond_the_pile(self):
        def far_share(density):
            a = Arena(11, 0, [])
            a.pose[:] = [1.9, 3.55, 0]
            a.z.fill(0)
            a.loose.fill(0)
            a.attitude()
            a.rig.bin.volume[:] = CEILING * AREA * (37.7 / (BRIM * density))
            a.rig.bin.kg[:] = a.rig.bin.volume * density
            initial = a.mass()
            for _ in range(105):
                a.step(0, 0, 0, True)
            self.assertAlmostEqual(a.mass(), initial, places=7)
            raised = np.maximum(0, a.z) * ~a.fixed
            j, i = np.unravel_index(raised.argmax(), raised.shape)
            far = np.hypot(a.Y - a.Y[j, i], a.X - a.X[j, i]) > 0.35
            return raised[far].sum() / raised.sum()

        loose, settled = far_share(LOOSE), far_share(SETTLED)
        # KSC run 2 dumps leave a thin apron well beyond the pile.
        for share in (loose, settled):
            self.assertGreater(share, 0.05)
            self.assertLess(share, 0.3)

    def test_clod_impact_stops_at_thin_wall(self):
        a = Arena(11, 0, [])
        a.fixed[:, 204] = True
        initial = a.mass()
        a.rig.parcels = np.array([[2, 2, 0, 0, 0, -1, 0.2, 0.2 / COMPACT, 1]])
        a.rig.discharge(a, 0.05)
        self.assertAlmostEqual(a.mass() - initial, 0.2)
        self.assertEqual(a.deposits['discharge'][:, 204:].sum(), 0)
        self.assertGreater(a.deposits['discharge'][200, 203], 0)
        self.assertAlmostEqual(a.rig.delivered, 0.2)

    def test_rear_spill_is_classified_before_lifting(self):
        a = Arena(11, 0, [])
        rig = a.rig
        rig.bin.kg[-1] = 0.4
        rig.bin.volume[-1] = 0.4 / SETTLED
        initial = a.mass()
        a.cut_depth = 0.075
        rig.gate = geometry.OPEN_ANGLE
        rig.belt_speed = PITCH / 0.05
        rig.discharge(a, 0.05)
        self.assertAlmostEqual(rig.rear_spill_kg, 0.4)
        self.assertAlmostEqual(rig.parcels[:, 7].sum(), 0.4 / SETTLED)
        density = rig.parcels[:, 6] / rig.parcels[:, 7]
        self.assertAlmostEqual(density.min(), LOOSE)
        self.assertAlmostEqual(density.max(), COMPACT)
        a.cut_depth = rig.belt_speed = 0.0
        for _ in range(15):
            rig.discharge(a, 0.05)
        self.assertEqual(len(rig.parcels), 0)
        self.assertEqual(rig.delivered, 0)
        self.assertEqual(rig.delivered_l, 0)
        self.assertEqual(a.deposits['discharge'].sum(), 0)
        self.assertGreater(a.deposits['rear_spill'].sum(), 0)
        self.assertAlmostEqual(a.mass(), initial, places=7)

    def test_keyboard_hold_and_reverse(self):
        a = Arena(11, 0, [])
        keys = ManualInput()
        start = a.rig.position
        for key in '57zcn':
            keys.press(key)
        command = keys.sample(a.chassis)
        self.assertEqual(command[2], Tools(-1, 157.5, 121.5))
        a.step(*command)
        pos = a.rig.position
        self.assertLess(pos, start)
        keys.clear()
        a.step(*keys.sample(a.chassis))
        self.assertEqual(a.rig.position, pos)
        self.assertEqual(a.rig.chain_speed, 0.0)
        self.assertEqual(a.rig.belt_speed, 0.0)
        for key in 'xbm':
            keys.press(key)
        a.step(*keys.sample(a.chassis))
        self.assertGreater(a.rig.position, pos)
        self.assertLess(a.rig.chain_speed, 0.0)
        self.assertLess(a.rig.belt_speed, 0.0)

    def test_repeated_impacts(self):
        a = Arena(11, 0, [])
        for _ in range(6):
            for position in [0.0] * 6 + [0.5] * 6:
                a.step(0.06, 0.06, Tools(0, 175), actuator=position)
                self.assertLess(a.base[2], 0.025)
                self.assertLess(abs(a.grade[0]), np.tan(np.deg2rad(6)))
                self.assertGreater(a.chassis.forces.sum(), 0)
            self.assertEqual(a.chassis.cutter_load, 0.0)
        self.assertAlmostEqual(a.mass(), a.original_mass, places=7)
