"""Bucket phasing, swept volume and loads on a level bed without track disturbance."""

import unittest

import numpy as np

from lunasim.robot.moving_cad import LADDER, NUM_SCOOPS, loop
from lunasim.sim import hopper
from lunasim.sim.arena import Arena
from lunasim.sim.excavation import (
    BOTTOM,
    COVER,
    COVER_MOUTH,
    FILL_M3,
    HALF_WIDTH,
    IDLE,
    LENGTH,
    LIMIT,
    PULLEY,
    RADIUS,
    REFILL,
    crossings,
    tip_x,
)
from lunasim.sim.ground import AREA, COMPACT_DENSITY
from lunasim.sim.mechanism import PIVOT, Tools, pitch_for_depth
from lunasim.sim.motors import MotorBank


class BucketTests(unittest.TestCase):
    def setUp(self):
        a = self.a = Arena(11, 0, [])
        a.z.fill(0)
        a.loose.fill(0)
        a.grade = (0.0, 0.0)
        a.base[2] = 0
        a.cut_depth = 0.05
        a.rig.angle = pitch_for_depth(a.cut_depth)
        self.mass = a.mass()

    def test_full_loop_matches_visible_scoops(self):
        angle = self.a.rig.angle
        events = list(crossings(0, LENGTH, angle))
        self.assertEqual(len(events), 3 * NUM_SCOOPS)
        crest = np.array(LADDER[0][:2])
        for fraction, i, place in events:
            pos, theta = loop(LADDER, -fraction * LENGTH, NUM_SCOOPS, 0.0)
            if place == COVER:
                # On the straight run up, near its lower end.
                run = np.hypot(*(np.array(LADDER[-1][:2]) - crest))
                up = np.hypot(*(pos[i, [0, 2]] - crest))
                self.assertAlmostEqual(np.sqrt(up**2 - PULLEY**2), run - COVER_MOUTH)
                continue
            self.assertAlmostEqual(np.sin(theta[i] - angle), -1 if place == BOTTOM else 1)
            if place == BOTTOM:
                self.assertAlmostEqual(
                    pos[i, 0] * np.cos(angle) + pos[i, 2] * np.sin(angle) + PIVOT[0], tip_x(angle)
                )

    def test_rotated_plunge_volume_and_refeed(self):
        a = self.a
        a.pose[2] = 0.73
        d = a.cut_depth
        for i in [0, 1]:
            a.ladder.bite(a, i, a.pose, d, 0, 1e6)
        h = RADIUS - d
        segment = RADIUS**2 * np.arccos(h / RADIUS) - h * np.sqrt(RADIUS**2 - h**2)
        expected = 2 * HALF_WIDTH * segment * COMPACT_DENSITY
        self.assertAlmostEqual(a.ladder.dug_kg, expected, delta=0.02 * expected)
        self.assertAlmostEqual(a.ladder.volumes.sum(), 2 * FILL_M3)
        self.assertAlmostEqual(a.ladder.spill_kg, a.ladder.dug_kg - a.ladder.buckets.sum())
        self.assertAlmostEqual(a.mass(), self.mass, places=7)
        # A repeat bite at the same height is empty. Lowering or advancing
        # puts fresh compact material in the swept volume.
        a.ladder.bite(a, 2, a.pose, d, 0, 1e6)
        self.assertAlmostEqual(a.ladder.buckets[2], 0)
        a.ladder.bite(a, 4, a.pose, d + 0.005, 0, 1e6)
        self.assertGreater(a.ladder.buckets[4], 0)
        a.pose[:2] += 0.01 * np.array([np.cos(0.73), np.sin(0.73)])
        a.ladder.bite(a, 3, a.pose, d, 0, 1e6)
        self.assertGreater(a.ladder.buckets[3], 0)

    def test_spray_before_overflow_and_flat_return(self):
        a = self.a
        a.rig.chain_speed = 0.8
        # The second scoop stands 5 cm further on, so that some trench is open behind it.
        a.ladder.bite(a, 0, a.pose, a.cut_depth, 0, 1e6)
        a.pose[0] += 0.05
        a.ladder.bite(a, 1, a.pose, a.cut_depth, 0, 1e6)
        self.assertGreater(a.ladder.thrown_kg, 0)
        spray = a.rig.parcels[:, 8] == 0
        self.assertAlmostEqual(a.rig.parcels[spray, 6].sum(), a.ladder.thrown_kg)
        # The rest that the scoops drop lies on the cut behind them or is pushed ahead.
        dropped = a.ladder.spill_kg - a.ladder.thrown_kg
        ahead = a.rig.parcels[~spray, 6].sum()
        behind = a.returned.sum() * AREA * COMPACT_DENSITY
        self.assertGreater(ahead, 0)
        self.assertGreater(behind, 0)
        self.assertAlmostEqual(ahead + behind, dropped)
        self.assertTrue(np.all(a.rig.parcels[:, 3] > 0))
        self.assertEqual(a.ladder.overflow_kg, 0.0)
        self.assertEqual(a.hopper, 0.0)
        # What does not fit out under the ladder's cover in one pass fills the trench.
        layer = a.z[a.returned > 0] + a.cut_depth
        self.assertGreater(len(layer), 1)
        self.assertLess(layer.max(), a.cut_depth + 0.02)
        self.assertAlmostEqual(a.mass(), self.mass, places=7)

    def dig(self, loose_m, ticks, hopper_full=False, depth_m=0.08, slopes=None, cuts=None):
        """Dig ahead at KSC's pace on a flat bed; the arena and the height along
        the robot's axis from its start, in mm per cm. Adds the robot's slope at
        each tick to `slopes`, and where the scoops' lowest points are, along the
        axis (m) and in height (mm), to `cuts`."""
        plan = dict(start=[1.3, 3.55, 0.0], roughness=0, features=[], loose_m=loose_m)
        a = Arena.from_plan(11, plan)
        a.z.fill(0)
        a.attitude()
        if hopper_full:
            a.rig.bin.volume[:] = hopper.CEILING * hopper.AREA
            a.rig.bin.kg[:] = a.rig.bin.volume * 1700
        before = a.mass()
        for _ in range(ticks):
            a.step(0.07, 0.07, depth_m, motor_feedback=True)
            if slopes is not None:
                slopes.append(a.grade[0])
            if cuts is not None:
                tip = tip_x(a.rig.angle)
                cuts.append((a.pose[0] + tip, 1000 * (a.base[2] + a.grade[0] * tip - a.cut_depth)))
        self.assertAlmostEqual(a.mass(), before, places=7)
        return a, 1000 * np.median(a.z[350:360], axis=0)

    def test_trench_follows_the_cut(self):
        # Trenches of KSC 2026 are 24 mm deep where the scoops cut 50 to 70 mm, 34 mm at 70 to
        # 90 (docs/calibration.md, What the scoops lift), as deep at their end as at their start.
        # Scoops that kept all they cut left 75 mm, then 23 mm once full.
        trenches = []
        for depth_m in (0.05, 0.11):
            cuts = []
            a, height = self.dig(0.03, 640, depth_m=depth_m, cuts=cuts)
            at, cut = np.array(cuts).T
            for start, end in ((190, 240), (300, 350)):
                trenches.append(np.median(height[start:end]))
                reached = np.median(cut[(at > start / 100) & (at < end / 100)])
                self.assertGreater(trenches[-1] - reached, 0)
                self.assertLess(trenches[-1] - reached, 1000 * REFILL + 5)
            self.assertGreater(a.hopper, 18)
            self.assertLess(a.hopper, 45)
        shallow, deep = trenches[:2], trenches[2:]
        self.assertLess(max(deep), min(shallow) - 5)
        self.assertGreater(min(deep), -58)
        self.assertLess(max(shallow), -15)

    def test_soil_left_on_the_cut_is_as_thick_in_any_trench(self):
        # Up to 30 December 2026 more stayed behind the deeper the scoops cut.
        a = self.a
        for depth_m in (0.06, 0.11, 0.16):
            with self.subTest(depth_m=depth_m):
                a.z.fill(-depth_m)
                a.returned.fill(0)
                before = a.mass()
                share = a.ladder.leave_behind(a, depth_m, 20, 20 / 1500)
                self.assertAlmostEqual((a.z + depth_m).max(), REFILL, delta=0.002)
                self.assertGreater(share, 0)
                self.assertLess(share, 0.5)
                self.assertAlmostEqual(a.mass(), before + 20 * share, places=7)

    def test_the_end_that_leads_stands_higher(self):
        # KSC: the nose stands 1.2 degrees above the average of both ways going
        # forward and as much below it going back, cutter up. Digging, 2.4 (the model 1.6).
        def pitch_deg(speed):
            a = Arena.from_plan(
                11, dict(start=[3.0, 3.55, 0.0], roughness=0, features=[], loose_m=0.03)
            )
            for _ in range(60):
                a.step(speed, speed, motor_feedback=True)
            return np.degrees(np.arctan(a.grade[0]))

        self.assertAlmostEqual(pitch_deg(0.3), 1.2, delta=0.4)
        self.assertAlmostEqual(pitch_deg(-0.3), -1.2, delta=0.4)
        slopes = []
        self.dig(0.03, 400, slopes=slopes)
        self.assertAlmostEqual(np.degrees(np.arctan(np.mean(slopes[100:]))), 2.0, delta=0.6)

    def reverse(self, loose_m, chain_rps):
        """Lower the running cutter, then back up 1.4 m with it down."""
        plan = dict(start=[4.3, 3.3, 0.0], roughness=0.3, features=[], loose_m=loose_m)
        a = Arena.from_plan(11, plan)
        before = a.mass()
        for k in range(40):
            a.step(0, 0, Tools(0, 175, 0), actuator=max(0.05, 0.45 - 0.02 * k), motor_feedback=True)
        nose_deg = []
        for _ in range(100):
            a.step(-0.3, -0.3, Tools(0, chain_rps, 0), actuator=0.05, motor_feedback=True)
            nose_deg.append(np.degrees(np.arctan(a.grade[0])))
        self.assertAlmostEqual(a.mass(), before, places=7)
        self.assertLess(a.pose[0], 3.1)
        return a, np.array(nose_deg)

    def test_reverse_dig_fills_the_trench_ahead(self):
        # The soil the scoops lost once fell behind the cutter, onto what they
        # were about to cut: a wall 23 cm high that lifted the robot 7 degrees.
        for loose_m in (0.03, 0.09):
            with self.subTest(loose_m=loose_m):
                a, nose_deg = self.reverse(loose_m, 175)
                raised = a.z - a.initial
                # Lowering the cutter leaves a crescent of up to 8 cm ahead.
                self.assertLess(raised.max(), 0.10)
                self.assertLess(raised[:, : round(100 * a.pose[0]) + 100].max(), 0.08)
                self.assertLess(raised.min(), -0.07)
                self.assertLess(abs(nose_deg).max(), 3)

    def test_backing_up_fills_an_old_trench(self):
        # The team saw it in every test. Nothing holds the soil in the scoops on that side of
        # the pulley, so it stays in the ground: the scoops once dug the trench deeper instead.
        a, height = self.dig(0.03, 320)
        lifted, before = a.hopper, a.mass()
        self.assertGreater(lifted, 8)
        for _ in range(280):
            a.step(-0.07, -0.07, 0.08, motor_feedback=True)
        trench = slice(210, 270)
        self.assertLess(np.median(height[trench]), -25)
        after = 1000 * np.median(a.z[350:360], axis=0)
        self.assertGreater(np.median(after[trench]), np.median(height[trench]) + 3)
        self.assertLess(a.hopper, lifted + 3)
        self.assertAlmostEqual(a.mass(), before, places=7)

    def test_stopped_cutter_drags_through_the_soil(self):
        # KSC run 1 at 1518 s and run 2 at 762 s: backed up at full speed with
        # the stopped cutter 8 cm deep, the nose rose 1 to 1.5 degrees, once by 3 to 4.5.
        # Deep fluff doesn't pack: it squeezes up between the ladder and a belt.
        for loose_m, highest_m in ((0.045, 0.13), (0.12, 0.21)):
            with self.subTest(loose_m=loose_m):
                a, nose_deg = self.reverse(loose_m, 0)
                self.assertLess(nose_deg.max(), 4.5)
                self.assertLess((a.z - a.initial).max(), highest_m)

    def test_full_hopper_pushes_a_lobe_ahead(self):
        a, height = self.dig(0.09, 480, hopper_full=True)
        self.assertGreater(a.ladder.overflow_kg, 5)
        cutter = round(100 * (a.pose[0] + tip_x(a.rig.angle)))
        self.assertGreater(height[cutter + 10 : cutter + 25].max(), 10)
        self.assertLess(abs(height[cutter + 45 : cutter + 60]).max(), 5)

    def test_stalled_tool_loses_support_after_retreat(self):
        a = self.a
        a.ladder.step(a, a.pose, a.cut_depth, 175, 0.05, IDLE + 1)
        self.assertTrue(a.ladder.load.stalled)
        a.base[2] = 0.2
        a.ladder.step(a, a.pose, a.cut_depth, 0, 0.05)
        self.assertFalse(a.ladder.load.stalled)
        self.assertEqual(a.ladder.load.upward_n, 0)

    def test_stall_holds_soil_and_recovers(self):
        a = self.a
        for _ in range(3):
            a.ladder.step(a, a.pose, a.cut_depth, 175, 0.05, IDLE + 1)
            self.assertTrue(a.ladder.load.stalled)
            self.assertEqual(a.ladder.load.current_a, IDLE + 1)
            self.assertEqual(a.ladder.dug_kg, 0)
            self.assertGreater(a.ladder.load.upward_n, 0)
            self.assertGreater(a.ladder.load.forward_n, 0)
        bank = MotorBank('r2', 0.1)
        feedback = bank.step([20, 20, -1, 175, 0], 0.05, extra_load_a=a.ladder.load.motor_loads())
        self.assertGreater(feedback[3].current_a, IDLE)
        a.ladder.step(a, a.pose, a.cut_depth, 175, 0.05, LIMIT)
        self.assertFalse(a.ladder.load.stalled)
        self.assertGreater(a.ladder.buckets.sum(), 0)
        self.assertEqual(a.hopper, 0)
        a.cut_depth = 0
        chain = a.rig.chain
        a.ladder.step(a, a.pose, 0, 0, 1)
        self.assertEqual(a.rig.chain, chain)
        a.ladder.step(a, a.pose, 0, 175, 2)
        self.assertGreater(a.hopper, 0)
        self.assertEqual(a.ladder.buckets.sum(), 0)
        self.assertAlmostEqual(a.mass(), self.mass, places=7)

    def test_depth_fit_and_speed(self):
        a = self.a
        for _ in range(12):
            a.step(0, 0, 0.103, actuator=0.1, trencher_rps=100)
        self.assertAlmostEqual(a.cut_depth, 0.07683)
        self.assertAlmostEqual(a.rig.angle, pitch_for_depth(0.07683))
        self.assertAlmostEqual(a.rig.chain, 100 * 0.6 * 2 * np.pi * 0.04826 / 64)
        self.assertAlmostEqual(a.mass(), self.mass, places=7)

    def test_rounding_residue_on_level_ground_stays_finite(self):
        # A full scoop's spill fills the strip exactly level. The next return
        # can be a residue too small to change any height.
        a = self.a
        a.rig.chain_speed = 1.0
        a.z.fill(-0.2)
        before = a.mass()
        a.ladder.return_soil(a, 1.5e-16, 1e-19)
        self.assertTrue(np.isfinite(a.z).all())
        self.assertTrue(np.isfinite(a.loose).all())
        self.assertAlmostEqual(a.mass(), before, places=9)

    def test_reverse_returns_carried_mass(self):
        a = self.a
        a.ladder.step(a, a.pose, a.cut_depth, 175, 0.1)
        self.assertGreater(a.ladder.buckets.sum(), 0)
        a.ladder.step(a, a.pose, a.cut_depth, -175, 0.2)
        self.assertEqual(a.hopper, 0)
        self.assertEqual(a.ladder.buckets.sum(), 0)
        self.assertAlmostEqual(a.ladder.dug_kg, a.ladder.spill_kg)
        self.assertAlmostEqual(a.mass(), self.mass, places=7)

    def test_buried_scoop_stalls_motor_bank(self):
        a = self.a
        a.z.fill(0.45)
        before = a.z.copy()
        a.ladder.step(a, a.pose, a.cut_depth, 175, 0.05)
        self.assertTrue(a.ladder.load.stalled)
        bank = MotorBank('r2', 0.1)
        state = bank.step([20, 20, -1, 175, 0], 0.05, extra_load_a=a.ladder.load.motor_loads())
        self.assertEqual(state[3].current_a, 120)
        self.assertEqual(state[3].velocity, 0)
        self.assertEqual(state[2].velocity, 0)
        np.testing.assert_array_equal(a.z, before)

    def test_the_pull_is_earth_pressure(self):
        # KSC 2026: the chain's current grows with the square of the height of the soil ahead, at
        # any speed, and is about half as large in ground that was dug before.
        pulls = {}
        for height, loose in ((0.05, 0), (0.10, 0), (0.10, 1)):
            a = Arena(11, 0, [])
            a.z.fill(0)
            a.loose.fill(0)
            a.damage.fill(loose)
            a.base[2], a.grade = 0, (0.0, 0.0)
            a.cut_depth = height
            a.rig.angle = pitch_for_depth(height)
            for way in (0.004, 0.012):
                a.ladder.slice_m = way
                s, mask, _, _, soft, hard = a.ladder.contact(a, a.pose, height, 0)
                a.ladder.firm = 1.0 - loose
                pull = a.ladder.resistance(a, s, mask, a.pose, height, soft, hard)
                pulls[height, loose, way] = pull
            self.assertEqual(pulls[height, loose, 0.004], pulls[height, loose, 0.012])
        self.assertAlmostEqual(pulls[0.10, 0, 0.004] / pulls[0.05, 0, 0.004], 4, delta=0.5)
        self.assertAlmostEqual(pulls[0.10, 1, 0.004] / pulls[0.10, 0, 0.004], 0.5, delta=0.1)
        # About 7 to 10 A over idling at 9 to 11 cm in fresh ground at KSC.
        self.assertTrue(100 < pulls[0.10, 0, 0.004] < 200, pulls)

    def test_a_buried_cover_keeps_the_soil_in_the_trench(self):
        for soil, out in ((0.0, True), (0.2, False)):
            a = Arena(11, 0, [])
            a.z.fill(soil)
            a.base[2], a.grade = 0, (0.0, 0.0)
            a.cut_depth = 0.08
            a.rig.angle = pitch_for_depth(a.cut_depth)
            a.rig.chain_speed = 0.8
            mass = a.mass()
            self.assertEqual(a.ladder.gap(a) > 0, out)
            before = len(a.rig.parcels)
            a.ladder.pour(a, 0.05, 0.04e-3)
            self.assertEqual(len(a.rig.parcels) > before, out)
            self.assertEqual(a.returned.any(), not out)
            self.assertAlmostEqual(a.mass(), mass + 0.05, places=7)

    def test_fixed_columns_and_tip_alignment(self):
        a = self.a
        a.pose[2] = np.pi / 2
        # Looking along +Y, the right scoop is on the +X side.
        x, y, _ = a.pose
        tip_y = y + tip_x(a.rig.angle)
        a.fixed[round(tip_y * 100), round((x + 0.06) * 100)] = True
        a.ladder.bite(a, 0, a.pose, a.cut_depth, 0, 1e6)
        self.assertTrue((a.z[a.fixed] == 0).all())
        self.assertGreater(a.ladder.dug_kg, 0)
        low = a.z < -0.049
        self.assertTrue(low.any())
        self.assertTrue((a.X[low] > x).all())
        self.assertAlmostEqual(a.Y[low].mean(), tip_y, delta=0.01)
        self.assertAlmostEqual(a.mass(), self.mass, places=7)
