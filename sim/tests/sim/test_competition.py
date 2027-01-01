import unittest

import numpy as np

from lunasim.sensors.scene import Scene, scan
from lunasim.sim.arena import Arena
from lunasim.sim.competition import POLES, TARGET, Match, Zones, in_build, zone
from lunasim.sim.hopper import LOOSE, SETTLED
from lunasim.viewer.settings import load_scene

# The middle of the berm's box.
BERM_X = (TARGET[0] + TARGET[2]) / 2
BERM_Y = (TARGET[1] + TARGET[3]) / 2


class CompetitionTests(unittest.TestCase):
    def setUp(self):
        self.a = Arena(7, 0, [])
        self.a.match = Match()

    def test_reference_and_marker(self):
        a, _ = load_scene('KSC')
        np.testing.assert_allclose(a.pose, [1.001869, 1.138087, 1.649896])
        self.assertEqual(zone(*a.pose[:2]), 'Start / mine')
        self.assertEqual(len(a.pits), 3)
        self.assertEqual(len(a.rocks), 6 + a.num_barrier_rocks)
        a.pose[2] = 3.92
        a.attitude()
        data = scan(Scene(a), (a.R, a.base), None, True)
        mask = data['reflective']
        self.assertGreater(mask.sum(), 300)
        self.assertTrue(np.all(data['semantic'][mask] == 7))
        self.assertTrue(np.all(data['intensity'][mask] == 1))
        for axis in (0, 1):
            self.assertGreater(np.sum(data['truth_xyz'][mask, axis] < 0.01), 80)

    def test_survey_rods(self):
        a, _ = load_scene('KSC')
        scene = Scene(a, robot=False)
        origins = np.array([[x, y, 0.45] for x, y in POLES])
        r, _, _, cls, *_ = scene.trace(origins + [0, 0.2, 0], np.tile([0, -1, 0], (4, 1)))
        np.testing.assert_allclose(r, 0.192, atol=0.0001)
        np.testing.assert_array_equal(cls, [7] * 4)
        self.assertEqual(np.isnan(a.match.before).sum(), 4)
        self.assertTrue(0.999 < a.match.report(a)['scan_coverage'] < 1)

    def test_untimed_match_never_finishes(self):
        a = self.a
        a.match = Match(duration_s=np.inf)
        a.match.elapsed = 5000.0
        a.step(0, 0)
        self.assertFalse(a.match.finished)
        self.assertEqual(a.match.report(a)['remaining_s'], np.inf)
        a.match.duration = 900.0
        self.assertTrue(a.match.finished)

    def test_drive_over_berm(self):
        a = self.a
        a.pose[:] = [BERM_X, BERM_Y + 0.59, np.pi / 2]
        a.hopper = 0.026 * LOOSE
        a.attitude()
        for _ in range(110):
            a.step(0, 0, 0, True)
        prior = a.match.report(a)
        for _ in range(65):
            a.step(-0.2, -0.2)
        after = a.match.report(a)
        # Part of the 26 L bursts out of the target, most of it stays.
        self.assertGreater(prior['scored_l'], 20.0)
        self.assertLess(prior['scored_l'], 25.8)
        # The belts press the pile down and ride over it.
        self.assertLess(after['scored_l'], prior['scored_l'] - 0.05)
        self.assertEqual(after['unloaded_l'], prior['unloaded_l'])
        self.assertAlmostEqual(after['scored_l'], after['grid_net_l'], delta=0.03)

    def test_ruts_offset_ridges(self):
        a = self.a
        a.z[60:80, 500:550] = 0.01
        a.z[90:110, 500:550] = -0.006
        r = a.match.report(a)
        self.assertAlmostEqual(r['above_grade_l'], 1.0)
        self.assertAlmostEqual(r['scored_l'], 0.4)
        self.assertEqual(r['unloaded_l'], 0.0)

    def test_partial_and_boundaries(self):
        a = self.a
        a.rig.delivered = 37.7
        a.z[a.match.region] = 0.01
        a.z[5:25, 500:550] = 0.5  # beside the box
        r = a.match.report(a, energy_wh=20)
        self.assertAlmostEqual(r['scored_l'], 19.8)
        self.assertAlmostEqual(r['bcp_mass'], 4.4 * 19800 / 15 / 61)
        self.assertAlmostEqual(r['bcp_energy'], 1.5 * 19800 / 15 / 20)
        self.assertAlmostEqual(r['autonomy_multiplier'], 0.792)
        a.z[:] = -0.1
        self.assertEqual(a.match.report(a)['scored_l'], 0)

    def test_practice_on_a_ucf_half(self):
        # The match takes its zones from the layout (ucf_right: mine below
        # y = 4, offload and berm at the far end).
        import json

        from lunasim import SCENARIO_DIR

        plan = json.loads((SCENARIO_DIR / 'ksc27.json').read_text())
        a = Arena.from_plan(42, plan, layout='ucf_right')
        zones = Zones.of(a.layout.zones)
        self.assertEqual(a.match.zones, zones)
        self.assertEqual(zone(*a.pose[:2], zones), 'Start / mine')
        self.assertEqual(zone(3.57, 6.84, zones), 'Offload')
        self.assertTrue(in_build([3.57, 6.84, 0.0], zones))
        self.assertTrue(a.match.in_excavation_zone([2.0, 2.0, np.pi / 2]))
        self.assertFalse(a.match.in_excavation_zone([2.0, 3.6, np.pi / 2]))  # cutter past y = 4
        self.assertTrue(0.999 < a.match.report(a)['scan_coverage'] <= 1)

    def test_zone_controls_and_timeout(self):
        a = self.a
        a.pose[:] = [2.2, 3.5, 0]
        a.attitude()
        a.step(0, 0, 0.103)
        self.assertFalse(a.match.warning)
        self.assertGreater(a.requested_cut, 0)
        self.assertEqual(a.hopper, 0.0)
        a.hopper = 5.0
        a.step(0, 0, 0, True)
        self.assertFalse(a.match.warning)
        self.assertTrue(a.rig.lifting)
        self.assertTrue(in_build([BERM_X, 1.8, np.pi / 2]))
        a.match.elapsed = 899.95
        a.step(0, 0)
        self.assertTrue(a.match.finished)
        z = a.z.copy()
        a.step(0.2, 0.2, 0.103)
        np.testing.assert_array_equal(z, a.z)

    def test_rock_penalty_only_in_traverse(self):
        for x, penalty in [(1.0, 0), (4.0, 50)]:
            a = self.a
            a.fixed[350, round(100 * (x + 0.60))] = True
            a.pose[:] = [x, 3.5, 0]
            a.attitude()
            for _ in range(3):
                self.assertTrue(a.step(0.1, 0.1))
            self.assertEqual(a.match.report(a)['obstacle_penalty'], penalty)

    def test_a_rock_that_stops_the_robot_counts_once(self):
        a = self.a
        a.fixed[350, 460] = True  # solid, and never under the robot
        a.pose[:] = [4.0, 3.5, 0]
        a.attitude()
        for speed in (0.1, 0, 0.1, 0, 0.1):  # rubs against it
            a.step(speed, speed)
        self.assertEqual(len(a.match.report(a)['events']), 1)

    def test_crater_contact_count(self):
        a = self.a
        a.pits = [dict(x=5.0, y=3.0, diameter=0.4)]
        for expected in [50, 75, 100, 100]:
            a.pose[:] = [5.0, 3.316, 0]
            a.attitude()
            for _ in range(2):
                a.step(0, 0)
            self.assertEqual(a.match.report(a)['obstacle_penalty'], expected)
            a.pose[0] = 4.0
            a.attitude()
            for _ in range(22):  # clear of it for over a second
                a.step(0, 0)

    def test_real_partial_offload(self):
        a = self.a
        a.pose[:] = [TARGET[0], BERM_Y + 0.58, np.pi / 2]
        a.hopper = 7.25
        a.attitude()
        initial = a.mass()
        for _ in range(110):
            a.step(0, 0, 0, True)
        r = a.match.report(a)
        self.assertAlmostEqual(r['unloaded_l'], 1000 * 7.25 / SETTLED)  # as settled on board
        self.assertTrue(1.0 < r['scored_l'] < 4.0)
        self.assertAlmostEqual(a.mass(), initial, places=7)
