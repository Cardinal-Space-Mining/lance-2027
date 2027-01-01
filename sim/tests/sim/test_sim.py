import unittest

import numpy as np

from lunasim.sensors.scene import KSC, LIDAR, LR, Scene, camera, intrinsics, scan
from lunasim.sim.arena import Arena
from lunasim.sim.belts import HALF_GAUGE
from lunasim.sim.clearing import FIRM_LIFT, clear_soil
from lunasim.sim.ground import CELL, RATIO, box
from lunasim.sim.settling import relax


class SurfaceTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.a = Arena(7, 0, [])

    def test_exact_plane_and_nearest_solid(self):
        a = Arena(3, 0, [])
        a.geom.add(box([2, 2, 0.2], [0.2, 0.2, 0.4]), 100)
        s = Scene(a, robot=False)
        r, xyz, n, c, inst, *_ = s.trace(
            [1, 2, 0.3], np.array([[1, 0, 0], [0, 0, -1], [0, 0.6, -0.8]])
        )
        np.testing.assert_allclose(r, [0.9, 0.3, 0.375])
        np.testing.assert_allclose(n, [[-1, 0, 0], [0, 0, 1], [0, 0, 1]])
        np.testing.assert_array_equal(c, [2, 1, 1])
        np.testing.assert_array_equal(inst, [1, 0, 0])

    def test_cross_sensor_plane(self):
        s = Scene(self.a)
        rng = np.random.default_rng(70)
        f = camera(s, intrinsics(81, 51, 90), 81, 51, rng, True)
        self.assertAlmostEqual(f['depth'][25, 40], 0.69 / np.sin(np.deg2rad(20)), places=5)
        sweep = scan(s, (self.a.R, self.a.base), rng, True)
        soil = sweep['semantic'] == 1
        self.assertGreater(soil.sum(), 100)
        pts = sweep['pts_mm'][soil] / 1000 @ LR.T + LIDAR + self.a.base
        np.testing.assert_allclose(pts, sweep['truth_xyz'][soil], atol=0.0009)
        np.testing.assert_allclose(pts[:, 2], 0, atol=0.0009)
        self.assertEqual(len(KSC), 5040)
        self.assertEqual(len(set(KSC[:, 1])), 14)

    def test_detailed_mesh(self):
        a = Arena(13, 0, [['rock', 2, 2, 0.45, 0.34, 0.27, 'block']])
        v, f = a.rocks[0][1][0]
        self.assertEqual(len(f), 20480)
        edges = np.sort(np.stack([f, np.roll(f, 1, axis=1)], axis=-1).reshape(-1, 2), axis=1)
        self.assertTrue(np.all(np.unique(edges, axis=0, return_counts=True)[1] == 2))
        # Brute-force intersections along the vertical line through the rock.
        tri = v[f]
        m = (tri[:, 1:, :2] - tri[:, :1, :2]).transpose(0, 2, 1)
        uv = np.linalg.solve(m, (2 - tri[:, 0, :2])[:, :, None])[:, :, 0]
        z = tri[:, 0, 2] + np.sum(uv * (tri[:, 1:, 2] - tri[:, :1, 2]), axis=1)
        expected = z[(uv >= 0).all(1) & (uv.sum(1) <= 1)].max()
        r, xyz, n, c, inst, *_ = Scene(a, False).trace([2, 2, 1], np.array([[0, 0, -1]]))
        self.assertEqual((c[0], inst[0]), (2, 1))
        self.assertAlmostEqual(xyz[0, 2], expected, places=8)
        self.assertGreater(n[0, 2], 0)

    def test_default_rock_scale(self):
        from scipy.spatial import ConvexHull
        from scipy.spatial.distance import pdist

        a = Arena(7, 0)
        # The divider's barrier rocks come last and are larger.
        for _, parts in a.rocks[: len(a.rocks) - a.num_barrier_rocks]:
            v = np.vstack([p for p, _ in parts])
            footprint = v[ConvexHull(v[:, :2]).vertices, :2]
            self.assertLessEqual(pdist(footprint).max(), 0.445001)
            self.assertLessEqual(v[:, 2].max(), 0.225001)
        custom = Arena(7, 0, [['rock', 2, 2, 0.7, 0.6, 0.48, 'block']])
        self.assertGreater(custom.rocks[0][1][0][0][:, 2].max(), 0.225)

    def test_repeatability(self):
        a, b = Arena(21), Arena(21)
        np.testing.assert_array_equal(a.z, b.z)
        np.testing.assert_array_equal(a.geom.planes, b.geom.planes)
        self.assertGreater(np.std(a.z), 0.01)
        self.assertGreater(len(set(s for s, _ in a.rocks)), 1)

    def test_track_settles_and_responds_to_soil(self):
        a = Arena(4, 0, [])
        a.loose.fill(0.12)
        for _ in range(200):
            a.step(0, 0)
        prior = a.z.copy()
        for _ in range(20):
            a.step(0, 0)
        self.assertLess(np.abs(a.z - prior).max(), 0.0005)
        b = Arena(4, 0, [])
        b.loose.fill(0.004)
        b.step(0, 0)
        # Away from the divider rocks, which sit in sockets in the soil.
        soil = ~a.fixed
        self.assertLess(a.z[soil].min(), b.z[soil].min())
        self.assertGreater(a.z[soil].max(), 0.002)

    def test_high_center_and_scrape(self):
        a = Arena(4, 0, [])
        a.loose.fill(0.01)
        # A narrow ridge fits entirely between the belts.
        a.z[357:374, 84:117] = 0.135
        initial = a.mass()
        a.attitude()
        self.assertGreater(a.chassis.body_load, 300)
        self.assertLess(a.chassis.forces.sum(), 300)
        self.assertGreater(a.base[2], 0.015)
        for _ in range(8):
            a.step(0.25, 0.25)
        self.assertLess(a.z[365, 90], 0.135)
        self.assertGreater(a.pose[0], 1.0)
        self.assertAlmostEqual(a.mass(), initial, places=7)

    def test_raised_cutter_contacts_without_collecting(self):
        a = Arena(4, 0, [])
        a.z[355:376, 149:157] = 0.055
        initial = a.mass()
        a.step(0.2, 0.2)
        self.assertGreater(a.chassis.body_load, 10)
        self.assertGreater(a.grade[0], 0)
        self.assertLess(a.z[365, 150], 0.055)
        self.assertEqual(a.hopper, 0.0)
        self.assertAlmostEqual(a.mass(), initial, places=7)

    def test_bank_loses_what_was_moved(self):
        # A step of 5 cm of firm soil stands, with a crust of moved soil too thin to fail. A
        # thicker one slides off, until the whole step lies at its angle of repose.
        drops = []
        for layer in (0.0, 0.0004, 0.01, 0.02, 0.04, 0.05):
            z = np.array([[0.05, 0.0, 0.0, 0.0, 0.0, 0.0]])
            loose = np.array([[layer, 0.0, 0.0, 0.0, 0.0, 0.0]])
            damage = loose * RATIO
            before = (z - (1 - RATIO) * loose).sum()
            for _ in range(20):
                relax(z, loose, np.array([[False] * 5 + [True]]), 6, damage)
            self.assertAlmostEqual((z - (1 - RATIO) * loose).sum(), before)
            drops.append(0.05 - z[0, 0])
        self.assertEqual(drops[0], 0.0)
        self.assertEqual(drops[1], 0.0)
        self.assertTrue(np.all(np.diff(drops) > -1e-9), drops)
        self.assertGreater(drops[-1], 0.02)

    def test_ksc_straight_and_pivot(self):
        from lunasim.sim.chassis import METRES_PER_MOTOR_REV, TRACK_GAUGE

        belt = 20 * METRES_PER_MOTOR_REV
        self.assertAlmostEqual(belt, 0.07069, places=4)
        for depth, low, high in [(0.02, 0.60, 0.85), (0.15, 0.10, 0.35)]:
            a = Arena.from_plan(
                11, dict(start=[1.35, 3.55, 0], roughness=0, features=[], loose_m=depth)
            )
            for _ in range(70):
                a.step(-0.18, 0.18)
            efficiency = a.pose[2] / (0.36 * 3.5 / TRACK_GAUGE)
            self.assertGreater(efficiency, low)
            self.assertLess(efficiency, high)
            self.assertAlmostEqual(a.mass(), a.original_mass, places=7)
        b = Arena.from_plan(11, dict(start=[1.35, 3.55, 0], roughness=0, features=[], loose_m=0.02))
        for _ in range(60):
            b.step(belt, belt)
        self.assertAlmostEqual(b.chassis.speed, belt, delta=0.003)

    def test_ksc_offload_duration(self):
        a = Arena(11, 0, [])
        a.hopper = 37.7
        initial = a.mass()
        for _ in range(12):
            a.step(0, 0, 0, True)
            self.assertAlmostEqual(a.hopper, 37.7)
        self.assertTrue(a.rig.lifting)
        self.assertLess(a.rig.angle, 0.175)
        for _ in range(10):
            a.step(0, 0, 0, True)
            if a.rig.unloading:
                break
        self.assertTrue(a.rig.unloading)
        for _ in range(4):  # until the belt is up to speed and the first soil past the lip
            a.step(0, 0, 0, True)
        self.assertTrue(0 < a.hopper < 37.7)
        # The open gate can only discharge material that reaches the lip.
        for _ in range(round(3.35 / 0.05)):
            if not a.hopper:
                break
            a.step(0, 0, 0, True)
        self.assertEqual(a.hopper, 0)
        self.assertGreater(len(a.rig.stream), 0)
        self.assertAlmostEqual(a.mass(), initial, places=7)
        for _ in range(65):
            a.step(0, 0)
        self.assertAlmostEqual(a.rig.delivered, 37.7)
        self.assertFalse(len(a.rig.stream))
        self.assertGreater(a.z[340:390, :60].max(), 0.05)
        self.assertAlmostEqual(a.mass(), initial, places=7)

    def test_partial_dump_stops_and_falling_mass_lands(self):
        a = Arena(7, 0, [])
        a.hopper = 15.0
        initial = a.mass()
        for _ in range(60):
            a.step(0, 0, 0, True)
            if len(a.rig.stream) > 2000:
                break
        remaining = a.hopper
        self.assertTrue(0 < remaining < 15)
        self.assertGreater(len(a.rig.stream), 0)
        self.assertTrue(a.rig.stream.held.any())
        for _ in range(65):
            a.step(0.2, 0.2)
        # Soil at the lip when the belt stopped is still on board.
        lost = a.rig.rear_spill_kg  # shaken off the open end by the ride
        self.assertLess(lost, 1.0)
        self.assertAlmostEqual(a.hopper, remaining - lost)
        self.assertFalse(len(a.rig.stream))
        self.assertAlmostEqual(a.rig.angle, 0.175)
        self.assertAlmostEqual(remaining + a.rig.delivered, 15.0)
        self.assertAlmostEqual(a.mass(), initial, places=7)

    def test_isolated_peak_cannot_launch_chassis(self):
        a = Arena(1, 0, [])
        # A single outlier under a shoe used to lift every wheel at once.
        a.z[397, 115] = 0.28
        initial = a.mass()
        clear_soil(a)
        self.assertLess(a.base[2], 0.01)
        self.assertAlmostEqual(a.mass(), initial, places=7)
        a.chassis.forces.fill(0)
        speed, yaw = a.chassis.drive(a, 0.3, 0.1, 0.05)
        self.assertEqual((speed, yaw), (0, 0))

    def test_steep_bank_no_launch(self):
        # The soil can't hold a face this high (geometry.h, bankStands). It crumbles to a
        # ramp, and the robot drives up without a jump.
        for step_m in (0.20, 0.25):
            with self.subTest(step_m=step_m):
                a = Arena(1, 0, [])
                a.z[:, 166:] = step_m
                initial = a.mass()
                for _ in range(105):
                    height = a.base[2]
                    a.step(0.29, 0.29)
                    self.assertLess(a.base[2] - height, 0.035)
                    self.assertLess(a.base[2] - a.chassis.ground.max(), 0.045)
                self.assertGreater(a.base[2], 0.04)
                self.assertAlmostEqual(a.mass(), initial, places=7)

    def test_hopper_mesh_volume(self):
        from lunasim.robot.moving_cad import payload

        for kg in [0.2, 15.0, 37.7]:
            from lunasim.sim.hopper import Hopper

            bin = Hopper()
            bin.receive(kg, kg / 1450, 0, 0)
            f, _ = payload(bin)
            p, q, r = f.transpose(1, 0, 2)
            area = np.abs(np.cross(q - p, r - p)[:, 2]) * 0.5
            drawn = 1450 * np.sum(area * (f[:, :, 2].mean(1) - 0.030))
            # Two flat triangles stand in for each twisted cell.
            self.assertAlmostEqual(drawn, kg, delta=0.01 * kg)

    def test_pivot_sinks_and_builds_ridges(self):
        from lunasim.sim.chassis import belt_envelope
        from lunasim.sim.ground import X, Y, local

        a = Arena(11, 0, [])
        for _ in range(100):
            a.step(-0.22, 0.22)
        self.assertLess(a.base[2], -0.015)
        self.assertGreater(a.z.max(), 0.025)
        self.assertGreater(a.z.clip(0).sum() * CELL**2, 0.004)
        x, y, yaw = a.pose
        u, v = local(X - x, Y - y, yaw)
        gap = a.z - a.base[2] - a.grade[0] * u - a.grade[1] * v
        belt = a.belts(u, v)
        end = np.maximum(0.038 * np.maximum(0, abs(u) - 0.165), belt_envelope(u, v))
        # Soil that the belly rests on spills back under the belts' edges until the next tick.
        self.assertLessEqual(np.percentile(gap[belt] - end[belt], 75), 0.002001)
        self.assertLess(np.max(gap[belt] - end[belt]), 0.016)
        self.assertAlmostEqual(a.mass(), a.original_mass, places=7)

    def test_blocked_tracks_recirculate_soil(self):
        # Full belt motion against a wall should leave a finite rut, even
        # though the command continues after the chassis stops moving.
        a = Arena.from_plan(
            11, dict(start=[6.265, 3.55, 0], roughness=0, features=[], loose_m=0.02)
        )
        blocked = 0
        for tick in range(200):
            blocked += a.step(0.29, 0.29)
            if tick == 0:
                start = a.z.copy()
            if tick == 99:
                halfway = a.z.copy()
        self.assertGreater(blocked, 150)  # it pitches a little on its spinning belts
        self.assertEqual(a.contact, 'wall')
        np.testing.assert_allclose(a.travel, [2.9, 2.9])
        # Away from the divider rocks, which sit in sockets in the soil.
        soil = ~a.fixed
        self.assertLess(a.z[soil].min(), -0.01)
        self.assertGreater(a.z[soil].max(), 0.01)
        self.assertLess(np.max(np.abs(a.z[soil])), 0.04)
        self.assertLess(np.max(np.abs(a.z - halfway)), 0.005)
        # A stalled belt cannot keep exporting fresh soil down an established rut.
        raised_l = [(z - start).clip(0).sum() * CELL**2 * 1000 for z in (halfway, a.z)]
        self.assertLess(raised_l[1] - raised_l[0], 0.2)
        # Net bulk change hides soil displaced into a ring around the chassis.
        raised_l = (a.z - start).clip(0) * CELL**2 * 1000
        self.assertLess(raised_l.sum(), 2.5)
        self.assertLess(raised_l[abs(a.Y - a.pose[1]) < 0.15].sum(), 0.02)
        self.assertLess(abs(a.z[soil].sum() * CELL**2), 0.0005)
        self.assertAlmostEqual(a.mass(), a.original_mass, places=7)
        self.assertGreaterEqual(a.loose.min(), 0)
        x = a.pose[0]
        for _ in range(20):
            a.step(-0.29, -0.29)
        self.assertLess(a.pose[0], x - 0.1)
        self.assertAlmostEqual(a.mass(), a.original_mass, places=7)

    def test_shoe_squeeze_preserves_local_packing_and_tracers(self):
        a = Arena(11, 0, [])
        x, y, _ = a.pose
        a.loose.fill(0)
        left = (round((y + HALF_GAUGE) / CELL), round(x / CELL))
        right = (round((y - HALF_GAUGE) / CELL), round(x / CELL))
        a.z[left] += 0.018
        a.z[right] += 0.018
        a.loose[left] = a.returned[left] = a.damage[right] = 0.01
        initial = a.mass()
        clear_soil(a)
        self.assertAlmostEqual(a.mass(), initial, places=7)
        for field, opposite, source in (
            (a.loose, a.Y < y, left),
            (a.returned, a.Y < y, left),
            (a.damage, a.Y > y, right),
        ):
            self.assertLess(field[source], 0.01)
            self.assertAlmostEqual(field.sum(), 0.01)
            self.assertEqual(field[opposite].sum(), 0.0)

    def test_belts_at_rest_do_not_plane_the_ground(self):
        # In KSC replays the robot stopped for a tick here and there while it dug. The last
        # trace of a turn then counted as sweeping sideways, and the belts planed firm
        # ground that carried them: the robot sank by 5 cm and the scoops cut as much deeper.
        def planed_m(turn):
            a = Arena(11, 0, [])
            a.z.fill(0)
            a.loose.fill(0)
            a.attitude()
            ahead = a.X - a.pose[0]
            a.z[(ahead > 0.2) & (ahead < 0.45)] += 0.02
            a.chassis.offset[:, :2] = 0
            a.chassis.offset[:, -2:] = 0.02  # the front rollers stand on it
            a.chassis.speed, a.chassis.turn = 0.0, turn
            before = a.z.copy()
            clear_soil(a)
            return (before - a.z).max()

        self.assertEqual(planed_m(0.0), 0)
        self.assertEqual(planed_m(-1e-4), 0)
        self.assertGreater(planed_m(0.3), 0.01)

    def test_rolling_belts_climb_firm_ground_and_push_loose_soil_aside(self):
        def left_standing_m(loose_m):
            a = Arena(11, 0, [])
            a.z.fill(0)
            a.loose.fill(0)
            a.attitude()
            step = abs(a.X - a.pose[0] - 0.3) < 0.03
            a.z[step] += 0.03
            a.loose[step] = loose_m
            a.chassis.offset.fill(0)
            a.chassis.speed, a.chassis.turn = 0.07, 0.0
            clear_soil(a)
            belt = step & (abs(a.Y - a.pose[1] - HALF_GAUGE) < 0.03)
            return a.z[belt].mean()

        self.assertAlmostEqual(left_standing_m(0.0) - left_standing_m(0.03), FIRM_LIFT)

    def test_trapped_shoe_cannot_send_soil_to_other_track(self):
        a = Arena(11, 0, [])
        # Pin all destinations around one isolated bump under the left shoe.
        x, y, _ = a.pose
        bump = (round((y + HALF_GAUGE) / CELL), round(x / CELL))
        a.z[bump] += 0.03
        a.fixed |= (abs(a.X - x) < 0.18) & (abs(a.Y - y - HALF_GAUGE) < 0.18)
        a.fixed[bump] = False
        before = a.z.copy()
        clear_soil(a)
        np.testing.assert_array_equal(a.z, before)

    def test_rolling_tracks_leave_shallow_ridges(self):
        a = Arena.from_plan(11, dict(start=[1.35, 3.55, 0], roughness=0, features=[], loose_m=0.02))
        for _ in range(100):
            a.step(0.29, 0.29)
        self.assertGreater(a.pose[0], 2.6)
        self.assertLess(a.z.max(), 0.012)
        # Soil gives way to the sides, it doesn't pack: at most what the soles displaced.
        self.assertLess(a.z.clip(0).sum() * CELL**2, 0.003)
        self.assertAlmostEqual(a.mass(), a.original_mass, places=7)

    def test_front_overflow(self):
        from lunasim.sim.hopper import BRIM, LOOSE, SETTLED

        a = Arena(11, 0, [])
        a.rig.bin.preload(BRIM * LOOSE)
        a.rig.bin.kg[:] = a.rig.bin.volume * SETTLED
        initial = a.mass()
        for _ in range(60):
            a.step(0, 0, 0.09)
        self.assertAlmostEqual(a.hopper, BRIM * SETTLED)
        self.assertGreater(a.ladder.overflow_kg, 0)
        self.assertGreater(a.ladder.thrown_kg, 0)
        self.assertEqual(a.rig.delivered, 0)
        self.assertAlmostEqual(a.mass(), initial, places=7)

    def test_loaded_idle_settles(self):
        a = Arena(4, 0, [])
        a.hopper = 37.7
        for _ in range(200):
            a.step(0, 0)
        prior = a.base[2]
        for _ in range(20):
            a.step(0, 0)
        # The start is on fluff: the robot sinks into it and then holds.
        self.assertGreater(a.base[2], -0.06)
        self.assertAlmostEqual(a.base[2], prior, delta=0.001)

    def test_roll_across_adjacent_cuts(self):
        # Cross two bucket-width cuts, leaving a narrow supporting bank.
        a = Arena(11, 0, [])
        a.loose.fill(0.02)
        slots = (abs(a.X - 2) < 0.13) | (abs(a.X - 2.5) < 0.13)
        a.z[slots] = -0.077
        a.loose[slots] = 0
        a.attitude()
        initial = a.mass()
        heights = []
        for _ in range(116):
            a.step(0.32, 0.32)
            heights.append(a.base[2])
        self.assertGreater(a.pose[0], 2.5)
        self.assertGreater(min(heights), -0.035)
        self.assertLess(min(heights), -0.005)
        # The center of the intervening bank remains load bearing.
        tracks = abs(abs(a.Y - 3.65) - HALF_GAUGE) < 0.05
        bank = tracks & (abs(a.X - 2.25) < 0.05)
        self.assertGreater(a.z[bank].mean(), -0.03)
        self.assertAlmostEqual(a.mass(), initial, places=7)

    def test_trench_crossing(self):
        # Median band is wide enough to support both belts on the bottom.
        a = Arena(11, 0, [['trench', 2.35, 3.65, 1.9, 1.1, 0.12, np.pi / 2]])
        motion = []
        for _ in range(230):
            a.step(0.32, 0.32)
            motion.append(
                [a.pose[0], a.base[2], a.grade[0], a.chassis.speed, a.chassis.vertical_accel]
            )
        x, z, pitch, speed, accel = np.array(motion).T
        self.assertLess(z.min(), -0.105)
        self.assertLess(pitch.min(), -0.12)
        self.assertGreater(pitch.max(), 0.12)
        self.assertGreater(abs(accel).max(), 0.2)
        # It slows on the way out, though LANCE-2 lost only 9% on such climbs.
        self.assertLess(speed[(x > 2.5) & (x < 3)].min(), 0.24)
        self.assertGreater(x[-1], 3.35)
        self.assertGreater((a.z - a.initial).clip(0).sum() * CELL**2, 0.008)
        self.assertLess(abs(z[-1]), 0.025)
        self.assertGreater(speed[-1], 0.25)
        self.assertAlmostEqual(a.mass(), a.original_mass, places=7)

    def test_bridge_and_one_sided_contact(self):
        a = Arena(8, 0, [['trench', 1.0, 3.65, 1.7, 0.26, 0.10, np.pi / 2]])
        self.assertLess(abs(a.base[2]), 0.025)
        self.assertTrue((a.chassis.forces[:, 3] == 0).all())
        b = Arena(8, 0, [['trench', 1.0, 3.966, 1.3, 0.36, 0.09, 0]])
        self.assertLess(b.grade[1], -0.10)
        self.assertLess(b.base[2], -0.03)
        self.assertGreater(b.base[2], -0.07)

    def test_observers_and_sensor_pose(self):
        from lunasim.sensors.observer import observe

        a = Arena(5, 0, [['trench', 1.0, 3.966, 1.3, 0.36, 0.09, 0]])
        for follow in [False, True]:
            view = observe(a, 160, 100, follow)
            self.assertGreater((view['semantic'] == 8).sum(), 150)
            self.assertLessEqual(view['semantic'].max(), 8)
            preview = observe(a, 160, 100, follow, preview=True)
            self.assertGreater(np.mean(view['semantic'] == preview['semantic']), 0.995)
        front = camera(Scene(a), intrinsics(81, 51, 90), 81, 51, None, True)
        self.assertAlmostEqual(front['T_world_camera'][2, 3], (a.base + a.R @ [0.575, 0, 0.69])[2])
        self.assertGreater(abs(front['T_world_camera'][2, 0]), 0.08)

    def test_relaxation(self):
        z = np.zeros((51, 51))
        z[21:30, 21:30] = 0.15
        L = z.copy()
        initial = (z - (1 - RATIO) * L).sum()
        relax(z, L, np.zeros_like(z, bool), 120, L * RATIO)  # moved here, so nothing binds it
        self.assertAlmostEqual((z - (1 - RATIO) * L).sum(), initial)
        # Its foot stands steeper than its sides: low faces hold by what cohesion is left.
        self.assertLess(np.max(abs(z[5:] - z[:-5])) / (5 * CELL), 1.1)
        self.assertLess(np.max(abs(np.diff(z, axis=0))) / CELL, 1.6)

    def test_drive_dig_dump(self):
        from lunasim.sim.ground import AREA, LOOSE_DENSITY, X, Y, local

        a = Arena(12)
        before = a.z.copy()
        for _ in range(140):
            a.step(0.08, 0.08, 0.09)
        self.assertGreater(a.hopper, 3)
        self.assertGreater(a.ladder.buckets.sum(), 0)
        self.assertAlmostEqual(
            a.ladder.dug_kg, a.hopper + a.ladder.buckets.sum() + a.ladder.spill_kg
        )
        self.assertLess((a.z - before).min(), -0.05)
        # The initial plunge leaves a lip, but no overflow ahead.
        self.assertEqual(a.ladder.overflow_kg, 0)
        self.assertAlmostEqual(a.mass(), a.original_mass, places=7)
        for _ in range(15):
            a.step(-0.2, 0.2)
        before_release = a.z.copy()
        load = a.hopper
        x, y, yaw = a.pose
        along, _ = local(X - x, Y - y, yaw)
        for _ in range(70):
            a.step(0, 0, 0, True)
        self.assertEqual(a.hopper, 0)
        # The load lands behind the robot. Its loose share may run out between
        # the tracks, but not past the chassis' centre.
        rear_kg = (a.z - before_release)[along < 0].sum() * AREA * LOOSE_DENSITY
        self.assertAlmostEqual(rear_kg, load, delta=0.1 * load)
        self.assertGreaterEqual(a.loose.min(), 0)
        self.assertAlmostEqual(a.mass(), a.original_mass, places=7)
        self.assertTrue(a.blocked([3.4, 2.4, 0]))
        self.assertTrue(a.blocked([0.1, 1, 0]))


if __name__ == '__main__':
    unittest.main()
