"""Continuous packing, clod breakup, and clearances at both ends of travel."""

import unittest

import numpy as np

from lunasim.robot.moving_cad import payload
from lunasim.sim import packing
from lunasim.sim.arena import Arena
from lunasim.sim.chassis import underside
from lunasim.sim.ground import CELL, COMPACT_REPOSE_SLOPE, LOOSE_REPOSE_SLOPE
from lunasim.sim.hopper import AREA, BASE, BRIM, CEILING, FRONT_SLOPE, HEIGHT, LOOSE, RIM_X, Hopper
from lunasim.sim.mechanism import CARRY, RAISED, Tools
from lunasim.sim.settling import relax


class PackingTests(unittest.TestCase):
    def test_mixed_slice_and_partial_expansion(self):
        depth = 0.005
        layers = np.linspace(0, 2 * packing.MIX, 101)
        top = packing.removed(layers, depth, 0.45)
        bulk, mobile = packing.displace(depth, top, packing.BREAKUP / 10)
        self.assertTrue(np.all(np.diff(top) >= -1e-15))
        self.assertGreater(len(np.unique(top)), 50)
        self.assertGreater(bulk[0], depth)
        self.assertLess(bulk[0], depth / packing.RATIO)
        self.assertAlmostEqual(bulk[-1], depth)
        np.testing.assert_allclose(
            bulk - (1 - packing.RATIO) * mobile, depth - (1 - packing.RATIO) * top
        )
        np.testing.assert_allclose(packing.removed(layers, 0.02, 0.02), layers)

    def test_mobile_grains_shed_before_the_core(self):
        # The compact face alone is stable. Add enough moved soil to run off it.
        z = np.array([[0.052, 0.0, 0.0]])
        loose = np.array([[0.04, 0.0, 0.0]])
        damage = loose * packing.RATIO
        mass = z - loose * (1 - packing.RATIO)
        relax(z, loose, np.array([[False, False, True]]), 1, damage)
        self.assertGreater(z[0, 1], 0)
        self.assertGreater(loose[0, 1], 0.99 * z[0, 1])
        self.assertAlmostEqual(z[0, 0] - loose[0, 0], 0.012)
        self.assertLess(z.sum(), 0.052)
        self.assertAlmostEqual((z - loose * (1 - packing.RATIO)).sum(), mass.sum())

    def standing(self, height, part):
        """How much of a vertical face is left standing: of soil that was moved (0), loose (1)
        or firm (2)."""
        z = np.zeros((9, 16))
        z[:, :8] = height
        loose = np.zeros_like(z) if part == 2 else z.copy()
        damage = z * packing.RATIO if part == 0 else np.zeros_like(z)
        for _ in range(40):
            relax(z, loose, np.zeros_like(z, bool), 6, damage)
        return z[4, 7] / height

    def test_cohesion_holds_faces_as_high_as_culmanns_wedge(self):
        # A step from one cell to the next is as steep as the grid can hold, not quite vertical.
        for part, slope in ((1, LOOSE_REPOSE_SLOPE), (2, COMPACT_REPOSE_SLOPE)):
            heights = np.arange(0.01, 0.2, 0.0001)
            face, friction = np.arctan(heights / CELL), np.arctan(slope)
            most = 4 * packing.HEADS[part] * np.sin(face) * np.cos(friction)
            highest = heights[heights * (1 - np.cos(face - friction)) <= most].max()
            with self.subTest(part=part):
                self.assertEqual(self.standing(0.98 * highest, part), 1)
                self.assertLess(self.standing(1.02 * highest, part), 0.95)

    def test_moved_soil_lies_at_its_angle_of_repose(self):
        self.assertLess(self.standing(0.03, 0), 0.7)

    def test_a_bank_sheds_its_veneer_without_losing_its_core(self):
        # A 30 mm face of firm soil with 10 mm of moved soil on it, and one of nothing else.
        for firm in (True, False):
            z = np.zeros((9, 10))
            z[:, :5] = 0.04
            loose = z / 4 if firm else z.copy()
            damage = loose * packing.RATIO
            mass = (z - (1 - packing.RATIO) * loose).sum()
            for _ in range(5):
                relax(z, loose, np.zeros_like(z, bool), 6, damage)
            self.assertAlmostEqual((z - (1 - packing.RATIO) * loose).sum(), mass)
            self.assertGreater(z[4, 5], 0)
            if firm:
                self.assertAlmostEqual(z[4, 4], 0.03, delta=1e-4)
            else:
                self.assertLess(z[4, 4], 0.029)

    def test_hopper_mesh_within_swept_clearance(self):
        hopper = Hopper()
        hopper.preload(BRIM * LOOSE)
        for speed in [0] + [135] * 12 + [-135] * 25:
            hopper.drive(speed, 0.05)
            self.assertTrue(np.all(hopper.volume <= CEILING * AREA + 1e-12))
            faces, _ = payload(hopper)
            x, _, z = faces.reshape(-1, 3).T
            ceiling = BASE + HEIGHT - FRONT_SLOPE * np.maximum(x - RIM_X, 0)
            self.assertTrue(np.all(z <= ceiling + 1e-10))
            p, q, r = faces.transpose(1, 0, 2)
            area = np.abs(np.cross(q - p, r - p)[:, 2]) * 0.5
            # Between two sections the load is drawn part of the way along.
            drawn = np.sum(area * (faces[:, :, 2].mean(1) - BASE))
            self.assertAlmostEqual(drawn, hopper.volume.sum(), delta=0.03 * BRIM)

    def test_raised_tip_clears_bank(self):
        u = np.array([0.5])
        v = np.array([0.0])
        self.assertLess(underside(u, v, 0, CARRY)[0], 0.055)
        self.assertGreater(underside(u, v, 0, RAISED)[0], 0.055)
        a = Arena(4, 0, [])
        # A broad, flat-topped bank with no track contact.
        a.z[354:377, 141:164] = 0.055
        a.loose.fill(0.0)
        mass = a.mass()
        for _ in range(3):
            a.step(0.05, 0.05, Tools(), actuator=1.0)
        self.assertAlmostEqual(a.z[365, 150], 0.055)
        self.assertEqual(a.chassis.body_load, 0.0)
        self.assertAlmostEqual(a.mass(), mass, places=7)

    def test_breakup_depends_on_work_not_transfer_count(self):
        depth = 0.01
        top = 0.0
        for _ in range(20):
            depth, top = packing.displace(depth, top, 0.0)
        self.assertEqual((depth, top), (0.01, 0.0))
        split = packing.displace(depth, top, packing.BREAKUP / 4)
        split = packing.displace(*split, packing.BREAKUP / 4)
        np.testing.assert_allclose(split, packing.displace(depth, top, packing.BREAKUP / 2))

    def test_passive_teeth_stop_lowering_and_push_without_collecting(self):
        a = Arena(11, 0, [])
        for _ in range(50):
            a.step(0, 0, Tools(), actuator=0)
        position = a.rig.position
        self.assertGreater(a.cut_depth, 0)
        self.assertGreater(position, 0.1)
        self.assertGreater(a.chassis.body_load, 0.0)
        for _ in range(10):
            a.step(0, 0, Tools(), actuator=0)
        self.assertAlmostEqual(a.rig.position, position, places=4)
        before = a.z.copy()
        for _ in range(25):
            a.step(0.08, 0.08, Tools(0, -30))
        self.assertGreater(a.deposits['hull'].sum(), 0)
        self.assertGreater(np.max(before[355:375, 147:160] - a.z[355:375, 147:160]), 0.002)
        self.assertEqual(a.ladder.dug_kg, 0)
        self.assertAlmostEqual(a.mass(), a.original_mass, places=7)

    def test_passive_teeth_can_enter_an_empty_cut(self):
        a = Arena(11, 0, [])
        a.z[335:396, 128:171] = -0.15
        a.step(0, 0, Tools(), actuator=0.1)
        self.assertAlmostEqual(a.rig.position, 0.1)

    def test_fragmented_face_slides_and_transports_returned_mass(self):
        height, moved = 0.05, 0.04  # m, packed again since it was moved
        z = np.array([[height, 0.0, 0.0]])
        loose = np.zeros_like(z)
        damage = np.array([[moved, 0.0, 0.0]])
        tagged = damage.copy()
        relax(z, loose, np.array([[False, False, True]]), 1, damage, tagged)
        self.assertGreater(tagged[0, 1], 0.0)
        self.assertAlmostEqual(tagged.sum(), moved)
        self.assertAlmostEqual((z - (1 - packing.RATIO) * loose).sum(), height)

    def test_recut_budget_and_spill_sources(self):
        a = Arena(11, 0, [])
        a.hopper = BRIM * LOOSE
        mass = a.mass()
        for _ in range(80):
            a.step(0.07, 0.07, 0.07683)
        self.assertGreater(a.ladder.recut_kg, 0)
        returned = a.returned.sum() * 0.0001 * packing.COMPACT
        # Brim-full, it also loses some of the load under the door.
        launched = a.ladder.spill_kg + a.ladder.overflow_kg + a.rig.rear_spill_kg
        self.assertAlmostEqual(
            returned + a.ladder.recut_kg + a.rig.parcels[:, 6].sum(), launched, places=7
        )
        self.assertGreater(a.deposits['overflow'].sum(), 0)
        self.assertGreater(a.deposits['spray'].sum(), 0)
        self.assertEqual(a.deposits['discharge'].sum(), 0)
        self.assertEqual(a.rig.delivered, 0)
        self.assertAlmostEqual(a.mass(), mass, places=7)
