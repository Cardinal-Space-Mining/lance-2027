"""Stones hidden in the soil, and what they do to the cutter."""

import unittest
from unittest import mock

import numpy as np

from lunasim.robot import moving_cad
from lunasim.sensors.scene import Scene
from lunasim.sim import excavation, stones
from lunasim.sim.arena import Arena
from lunasim.sim.excavation import tip_x
from lunasim.sim.geology import fragment
from lunasim.sim.hopper import BELT_DRIVE
from lunasim.sim.mechanism import DEPTH_OFFSET, DEPTH_SLOPE, Tools

PLAN = dict(start=[1.5, 1.2, np.pi / 2], features=[])
SMALL, BIG = (0.022, 0.015, 0.012), (0.10, 0.047, 0.04)  # half axes, m; BIG is KSC's
CHAIN_RPS = 175


def position(depth):
    return (depth - DEPTH_OFFSET) / DEPTH_SLOPE


class HiddenTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.a = Arena.from_plan(4, PLAN, stones=stones.KSC)

    def test_the_bed_has_none_unless_asked(self):
        plain = Arena.from_plan(4, PLAN)
        self.assertIsNone(plain.stones)
        np.testing.assert_array_equal(plain.z, self.a.z)
        with self.assertRaises(ValueError):
            Arena.from_plan(4, PLAN, stones='gravel')

    def test_big_ones_lie_deeper_and_none_show(self):
        s = self.a.stones
        top = s.at[:, 2] + s.half_height
        buried = self.a.z[s.cells(self.a, s.at[:, :2])] - top
        long = 2 * s.half[:, 0]
        self.assertGreaterEqual(buried.min(), -1e-9)
        # None of 10 cm at the surface, big ones only well below it.
        self.assertLess(long[buried < 0.02].max(), 0.065)
        self.assertLess(long[buried < 0.079].max(), 0.10)
        self.assertGreater(long.max(), 0.15)
        self.assertTrue(200 < (long > 0.10).sum() < 450)
        self.assertGreater((long <= 0.10).sum(), 120)
        self.assertFalse(self.a.fixed[s.cells(self.a, s.at[:, :2])].any())

    def test_the_seed_places_them(self):
        again = stones.Stones(self.a)
        np.testing.assert_array_equal(again.at, self.a.stones.at)
        with mock.patch.object(self.a, 'seed', 5):
            self.assertNotEqual(len(stones.Stones(self.a)), len(again))

    def test_a_fragment_is_closed(self):
        for levels in (1, 2, 3):
            points, faces = fragment(np.random.default_rng(levels), levels)
            corners = np.unique(
                np.round(points[faces].reshape(-1, 3), 7), axis=0, return_inverse=True
            )
            index = corners[1].reshape(-1, 3)
            edges = np.concatenate([index[:, [0, 1]], index[:, [1, 2]], index[:, [2, 0]]])
            forward = {tuple(edge) for edge in edges}
            self.assertEqual(len(forward), len(edges))
            self.assertTrue(all((b, a) in forward for a, b in forward))
            np.testing.assert_allclose([points.min(0), points.max(0)], [[-1] * 3, [1] * 3])


class DiggingTests(unittest.TestCase):
    """One stone at a time, straight ahead of the cutter."""

    @classmethod
    def setUpClass(cls):
        cls.arena = Arena.from_plan(4, PLAN, stones=stones.KSC)

    def setUp(self):
        self.a = a = self.arena
        self.bed = {name: getattr(a, name).copy() for name in ('z', 'loose', 'damage')}
        self.addCleanup(self.restore)
        self.s = s = a.stones
        s.condition = stones.KSC
        self.repair()
        s.where[:] = stones.IN_HOPPER  # out of the way
        s.aboard[:] = 0
        a.pose, a.hopper = np.array(PLAN['start']), 0
        a.attitude()

    def restore(self):
        for name, before in self.bed.items():
            getattr(self.a, name)[:] = before

    def repair(self):
        ladder = self.a.ladder
        ladder.torn[:] = ladder.hanging[:] = ladder.caught[:] = False
        ladder.wedged = ladder.off_drive = False

    def put(self, half, ahead=0.18, depth=0.075):
        a, s = self.a, self.s
        s.half[0], s.size[0] = half, 2 * np.cbrt(np.prod(half))
        s.turn[0], s.hold[0], s.where[0] = np.eye(3), 1.0, stones.IN_BED
        x, y = 1.53, 1.2 + tip_x(0) + ahead
        s.at[0] = x, y, a.z[s.cells(a, [[x, y]])][0] - depth

    def dig(self, ticks, until=lambda: False):
        """Lower the cutter over 2.5 s and drive on."""
        most = 0.0
        for k in range(ticks):
            depth = min(0.10, 0.002 * k)
            self.a.step(0.12, 0.12, Tools(0, CHAIN_RPS, 0), actuator=position(depth))
            most = max(most, self.a.ladder.load.stone_a)
            if until():
                break
        return most

    def turn_chain(self, rps, ticks):
        for _ in range(ticks):
            self.a.step(0, 0, Tools(0, rps, 0), actuator=0.6)

    def met(self):
        return self.s.where[0] != stones.IN_BED

    def test_most_are_flung_out_ahead(self):
        self.put(SMALL)
        with mock.patch.object(stones, 'KEPT', 0.0):
            pull = self.dig(170, self.met)
        self.assertTrue(0.3 < pull < 15, pull)
        front = self.a.pose[1] + tip_x(self.a.rig.angle)
        while self.s.where[0] == stones.FALLING:
            self.a.step(0, 0, Tools(0, 0, 0), actuator=0.6)
        self.assertTrue(0.1 < self.s.at[0, 1] - front < 0.6)
        on_bed = self.s.at[0, 2] - self.a.z[self.s.cells(self.a, self.s.at[:1, :2])][0]
        self.assertTrue(-0.01 < on_bed < 0.02)

    def test_a_small_one_goes_through_the_hopper(self):
        self.put(SMALL)
        with mock.patch.object(stones, 'KEPT', 1.0):
            self.dig(170, self.met)
        self.assertEqual(self.s.where[0], stones.IN_SCOOP)
        self.turn_chain(CHAIN_RPS, 24)
        self.assertEqual(self.s.where[0], stones.IN_HOPPER)
        for _ in range(200):
            self.a.step(0, 0, Tools(0, 0, 0.5 / BELT_DRIVE), actuator=0.75)
            if self.s.where[0] == stones.IN_BED:
                break
        self.assertEqual(self.s.where[0], stones.IN_BED)
        self.assertLess(self.s.at[0, 1], self.a.pose[1] - 0.4)

    def test_only_pebbles_fit_into_a_scoop(self):
        with mock.patch.object(stones, 'KEPT', 1.0):
            for half, where in ((SMALL, stones.IN_SCOOP), (BIG, stones.FALLING)):
                self.put(half)
                self.s.dig_up(self.a, 0, 3, 0.6)
                self.assertEqual(self.s.where[0], where)

    def current(self, rps, ticks, limit_a=120):
        """Of the chain running in the air, over the ticks."""
        amps = []
        for _ in range(ticks):
            self.a.step(0, 0, Tools(0, rps, 0), actuator=0.6, chain_limit_a=limit_a)
            amps.append(self.a.power.chain.current)
        return np.array(amps)

    def test_a_big_one_loads_the_chain_until_it_is_scraped_loose(self):
        self.s.condition = stones.HARMLESS
        self.put(BIG, ahead=0.13, depth=0.08)
        amps = []
        for k in range(200):
            self.a.step(0.07, 0.07, Tools(0, CHAIN_RPS, 0), actuator=position(min(0.10, 0.004 * k)))
            amps.append(self.a.power.chain.current)
            if self.met():
                break
        self.assertEqual(self.s.where[0], stones.FALLING)
        pulled = np.array(amps) > 20
        # KSC run 2: 39 A instead of 8 for at least 2.5 s.
        self.assertTrue(30 < np.median(np.array(amps)[pulled]) < 50)
        self.assertTrue(8 <= pulled.sum() <= 90, pulled.sum())
        self.assertFalse(self.a.ladder.torn.any())

    def test_a_hard_pull_shears_rivets_and_a_soft_one_does_not(self):
        ladder = self.a.ladder
        for pull, least, most in ((excavation.RIVETS, 0, 0), (excavation.LIFT_LIMIT, 1, 15)):
            self.repair()
            for i in range(48):
                ladder.strike(self.a, i, pull)
            self.assertTrue(least <= ladder.torn.sum() <= most, ladder.torn.sum())
            np.testing.assert_array_equal(ladder.torn, ladder.hanging)
        self.repair()
        self.s.condition = stones.HARMLESS
        ladder.strike(self.a, 0, excavation.LIFT_LIMIT)
        self.assertFalse(ladder.torn.any())

    def loosen_one(self):
        ladder = self.a.ladder
        ladder.torn[:] = ladder.hanging[:] = np.arange(len(ladder.torn)) == 5

    def loose(self, **chances):
        """The model's constants for a loose scoop, for the rest of the test."""
        for name, chance in chances.items():
            patch = mock.patch.object(excavation, name, chance)
            patch.start()
            self.addCleanup(patch.stop)

    def test_a_loose_scoop_rubs_on_the_cover_when_it_catches(self):
        self.loosen_one()
        self.loose(CATCHES=1.0, WEDGES=0.0, COMES_OFF=0.0)
        up, down = (self.current(rps, 86)[43:] for rps in (CHAIN_RPS, -CHAIN_RPS))
        # Two seconds are a loop: it rubs for the third of it under the cover.
        self.assertAlmostEqual((up > 25).mean(), 0.33, delta=0.1)
        self.assertLess(down.max(), 12)
        self.loose(CATCHES=0.0)
        self.assertLess(self.current(CHAIN_RPS, 86)[43:].max(), 12)

    def test_a_loose_scoop_comes_off(self):
        self.loosen_one()
        self.loose(CATCHES=1.0, WEDGES=0.0, COMES_OFF=1.0)
        self.current(CHAIN_RPS, 60)
        self.assertTrue(self.a.ladder.torn[5])
        self.assertFalse(self.a.ladder.hanging.any())
        self.assertLess(self.current(CHAIN_RPS, 50).max(), 12)

    def test_a_wedged_scoop_jams_the_chain_until_it_is_reversed(self):
        self.loosen_one()
        self.loose(CATCHES=1.0, WEDGES=1.0, DRIVE_SLIP_S=np.inf)
        ladder = self.a.ladder
        self.current(CHAIN_RPS, 60)
        self.assertTrue(ladder.wedged and ladder.load.stalled)
        self.assertEqual(self.a.rig.chain_speed, 0)
        self.assertGreater(self.a.power.chain.current, 100)
        self.current(-CHAIN_RPS, 4)
        self.assertFalse(ladder.wedged or ladder.load.stalled)
        self.assertLess(self.a.rig.chain_speed, 0)
        self.assertFalse(ladder.off_drive)

    def test_forcing_a_jammed_chain_pulls_the_belt_off_its_drive(self):
        self.loosen_one()
        self.loose(CATCHES=1.0, WEDGES=1.0, DRIVE_SLIP_S=0.01)
        self.current(CHAIN_RPS, 60)
        self.assertTrue(self.a.ladder.off_drive)
        for rps in (CHAIN_RPS, -CHAIN_RPS):
            chain = self.a.rig.chain
            self.assertLess(np.median(self.current(rps, 10)), 12)  # the motor turns alone
            self.assertEqual(self.a.rig.chain, chain)

    def test_a_belt_off_its_drive_sits_crooked(self):
        axes = np.eye(3)
        base, askew = moving_cad.crooked(np.zeros(3), axes)
        (top_x, top_z, _), (x, z, _) = moving_cad.DRAWN_LADDER[0], moving_cad.DRAWN_LADDER[-1]
        np.testing.assert_allclose(base + askew @ [x, 0, z], [x, 0, z], atol=1e-12)
        moved = base + askew @ [top_x, 0, top_z] - [top_x, 0, top_z]
        self.assertTrue(0.03 < abs(moved[1]) < 0.09, moved)

    def test_a_torn_scoop_digs_nothing(self):
        ladder = self.a.ladder
        ladder.torn[:] = True
        dug = ladder.dug_kg
        self.dig(80)
        self.assertEqual(ladder.dug_kg, dug)

    def test_one_left_hanging_falls_into_the_hole(self):
        self.put(BIG, ahead=0.5)
        rows, cols = self.s.cells(self.a, self.s.at[:1, :2])
        self.a.z[rows[0] - 14 : rows[0] + 15, cols[0] - 14 : cols[0] + 15] -= 0.25
        floor = self.a.z[rows, cols][0]
        self.a.step(0, 0)
        self.assertAlmostEqual(self.s.at[0, 2], floor + 0.02, delta=0.02)

    def test_the_robot_presses_one_in(self):
        self.put(BIG)
        self.s.at[0, :2] = self.a.pose[:2]
        self.s.at[0, 2] = self.a.base[2] + 0.25
        self.s.press_in(self.a)
        self.assertLess(self.s.at[0, 2] + BIG[2], self.a.base[2] + 0.2)

    def test_the_sensors_see_it_where_it_lies(self):
        a, s = self.a, self.s
        k = int(np.argmax(s.half[:, 0]))
        s.where[k], s.turn[k] = stones.IN_BED, np.eye(3)
        s.at[k] = 1.5, 3.0, a.z[300, 150] + 0.02
        s.redraw(a)
        above = s.at[k] + [0, 0, 1.0]
        distance, _, _, classes, instance, *_ = Scene(a).trace(above, np.array([[0.0, 0.0, -1.0]]))
        self.assertEqual(classes[0], 2)
        self.assertEqual(instance[0], len(a.rocks) + 1 + k)
        self.assertLess(distance[0], 1.0)
        # Its triangles were moved to where it would be drawn anew.
        points, faces = s.mesh(k)
        anew = (points + s.at[k])[faces]
        moved = a.tris[s.rows[k]]
        for corners, side in ((anew[:, 0], slice(0, 3)), (anew[:, 1] - anew[:, 0], slice(3, 6))):
            np.testing.assert_allclose(
                np.unique(np.round(moved[:, side], 6), axis=0),
                np.unique(np.round(corners, 6), axis=0),
                atol=2e-6,
            )


if __name__ == '__main__':
    unittest.main()
