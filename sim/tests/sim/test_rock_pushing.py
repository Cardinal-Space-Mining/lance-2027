"""Rocks the robot shoves (rocks.contact_model = push).

A rock is a rigid body in a socket in the soil. The robot shoves it when its
belts can pull harder than the rock's ground friction and the soil it plows
resist; the plowed soil is heaped ahead of it. A rock stops at the walls and
the structure and pushes the rocks in its way. csm-dev
docs/plans/LUNASIM_CONTACTS.md, step 3.
"""

import json
import unittest

import numpy as np

from lunasim.parameters import value
from lunasim.sim import contacts
from lunasim.sim.arena import Arena
from lunasim.sim.belts import BELT_HALF_WIDTH, HALF_GAUGE
from lunasim.sim.geology import tree
from lunasim.sim.mechanism import Tools
from tests.robot.test_robot_profiles import LANCE1, run_python
from tests.sim.test_rock_contacts import LANE_Y, START_X, pin

PUSHING = value('rocks', 'contact_model') == 'push'


def rock_arena(*rocks, loose=None, seed=7):
    """An arena with these rounded rocks [x, y, height], and the robot at
    START_X in the lane facing +x."""
    features = [['rock', x, y, 0.32, 0.30, height, 'rounded'] for x, y, height in rocks]
    a = Arena(seed, 0.3, features)
    if loose is not None:
        a.loose.fill(loose)
    a.pose = np.array([START_X, LANE_Y, 0.0])
    a.attitude()
    return a


def footprints_overlap(a):
    """Whether two rocks' footprints share a cell."""
    count = np.zeros(a.z.shape, int)
    for body in a.bodies:
        patch, footprint, _, _ = body.raster
        count[patch] += footprint
    return bool((count > 1).any())


@unittest.skipUnless(PUSHING, 'rocks are fixed')
class RockPushingTest(unittest.TestCase):
    def test_a_light_rock_is_shoved_ahead(self):
        # 25 kg, 22 cm tall, in front of the left belt: too tall to climb.
        a = rock_arena([1.9, LANE_Y + HALF_GAUGE, 0.22])
        body = a.bodies[0]
        start_x, start_mass = body.x, a.mass()
        for _ in range(110):
            a.step(1.0, 1.0)
        self.assertGreater(body.x - start_x, 0.2)
        self.assertLess(a.pose[0], body.x)  # still behind it
        self.assertLess(abs(np.degrees(a.grade[1])), 5)  # didn't climb it
        self.assertLess(abs(a.mass() - start_mass), 1e-6)  # the plowed soil is kept
        # The rock left its socket: soil was heaped ahead of where it went.
        self.assertGreater((a.z - a.initial).max(), 0.01)

    def test_pushed_wedge_keeps_dense_clods(self):
        from lunasim.sim import rocks

        a = rock_arena([1.9, LANE_Y, 0.18])
        a.loose.fill(0)
        body = a.bodies[0]
        direction = np.array([1.0, 0.0])
        mass = a.mass()
        force = rocks.resistance(a, body, direction)
        rocks.apply_push(a, {body.index: (body.x + 0.01, body.y, body.yaw)})
        wedge = a.deposits['rock']
        self.assertGreater(wedge.sum(), 0)
        self.assertEqual(wedge[a.X < body.x].sum(), 0)
        self.assertLess(a.loose.sum(), 0.05 * wedge.sum())
        self.assertGreater(rocks.resistance(a, body, direction), force)
        self.assertAlmostEqual(a.mass(), mass, places=7)

    def test_a_heavy_rock_holds(self):
        a = rock_arena([1.9, LANE_Y + HALF_GAUGE, 0.22])  # it climbs one of 18 cm
        body = a.bodies[0]
        body.mass *= 20
        start = body.x, body.y
        for _ in range(80):
            a.step(1.0, 1.0)
        self.assertEqual((body.x, body.y), start)
        self.assertEqual(a.contact, 'rock')
        self.assertLess(a.pose[0], 1.9 - 0.4)

    def test_a_rock_shoves_the_rock_in_its_way(self):
        # Two touching rocks, light enough for the belts to shove both.
        # On 30 mm of loose soil the first once crept into the second between
        # two cell centres.
        for loose in (None, 0.03):
            with self.subTest(loose=loose):
                a = rock_arena([1.9, LANE_Y, 0.2], [2.35, LANE_Y, 0.2], loose=loose, seed=3)
                first, second = a.bodies[:2]  # the features come before the divider rocks
                first.mass = second.mass = 5.0
                start = second.x
                for _ in range(120):
                    a.step(1.0, 1.0)
                    self.assertFalse(footprints_overlap(a))
                self.assertGreater(second.x - start, 0.05)

    def test_a_rock_stops_at_the_wall(self):
        a = rock_arena([1.9, 0.33, 0.2])
        a.pose = np.array([1.9, 1.3, -np.pi / 2])
        a.attitude()
        body = a.bodies[0]
        for _ in range(160):
            a.step(1.0, 1.0)
        # Shoved against the wall, the rock stays in the bed; the robot stops
        # with its nose over it at the wall.
        hull = np.vstack(body.plan_hulls())
        self.assertLess(body.y, 0.3)
        self.assertGreater(hull[:, 1].min(), 0.0)
        self.assertGreater(a.pose[1], 0.55)
        self.assertIn(a.contact, ('rock', 'wall'))

    def test_the_sensors_see_the_rock_where_it_went(self):
        a = rock_arena([1.9, LANE_Y + HALF_GAUGE, 0.18])
        for _ in range(110):
            a.step(1.0, 1.0)
        # The tree, moved and refitted in place, holds the same triangles as
        # one built from the rock meshes where they are now.
        _, rebuilt = tree(a.rocks)
        rock = a.tris[:, 9] >= 100  # the rest is soil beyond the bed's edge
        moved = np.unique(np.round(a.tris[rock, :10], 6), axis=0)
        fresh = np.unique(np.round(rebuilt[:, :10], 6), axis=0)
        np.testing.assert_allclose(moved, fresh, atol=2e-6)
        corners = np.vstack([a.tris[:, :3], a.tris[:, :3] + a.tris[:, 3:6]])
        root = a.nodes[0]
        self.assertTrue((corners >= root[:3] - 1e-9).all())
        self.assertTrue((corners <= root[3:6] + 1e-9).all())

    def test_a_belt_on_a_rock_does_not_press_the_soil(self):
        # The left belt stops on a low slab; the soil around the slab under
        # that belt carries none of the robot.
        features = [['rock', 1.9, LANE_Y + HALF_GAUGE, 0.40, 0.36, 0.06, 'slab']]
        a = Arena(7, 0.3, features)
        pin(a)
        a.loose.fill(0.02)
        a.pose = np.array([1.2, LANE_Y, 0.0])
        a.attitude()
        while a.pose[0] < 1.9:
            a.step(0.5, 0.5)
        for _ in range(20):
            a.step(0.0, 0.0)
        before = a.z.copy()
        for _ in range(60):
            a.step(0.0, 0.0)
        under = (np.abs(a.Y - LANE_Y - HALF_GAUGE) < BELT_HALF_WIDTH) & (np.abs(a.X - 1.9) < 0.35)
        self.assertGreater(a.chassis.rock_belt[0].sum(), 100)
        self.assertLess(a.chassis.forces[0].sum(), 1)
        self.assertLess(np.abs(a.z - before)[under & ~a.fixed].max(), 1e-4)

    def test_turning_into_a_tall_rock_does_not_ride_up_it(self):
        # A pinned rock 17 cm outside the left belt; the nose swings into it.
        offset = HALF_GAUGE + BELT_HALF_WIDTH + 0.17
        a = Arena(7, 0.3, [['rock', 2.3, LANE_Y + offset, 0.32, 0.30, 0.24, 'rounded']])
        pin(a)
        a.pose = np.array([2.0, LANE_Y, 0.0])
        a.attitude()
        ground = a.base[2]
        rise = 0.0
        for _ in range(80):
            a.step(-1.0, 1.0)
            rise = max(rise, a.base[2] - ground)
        self.assertLess(rise, 0.01)
        self.assertLess(np.degrees(a.pose[2]), 30)  # stopped by the rock
        self.assertEqual(a.contact, 'rock')

    def test_the_robot_backs_off_a_rock_it_settled_onto(self):
        # With a rock too tall to climb, exercise backing out of a small overlap
        # after settling. The precise clearance depends on soil compliance.
        a = Arena(100, 0.3, [['rock', 2.0, LANE_Y, 0.45, 0.42, 0.40, 'block']])
        a.pose = np.array([START_X, LANE_Y, 0.0])
        a.attitude()
        # Force the original above-free-speed impact to reproduce penetration.
        for tick in range(120):
            a.step(1.0, 1.0, motor_feedback=True)
            # Well into the push, at a moment when the two touch.
            if tick > 60 and a.contact == 'rock':
                break
        self.assertEqual(a.contact, 'rock')
        # Impose 2 mm of additional forward settling to cross the face
        # threshold even if the moving wedge stopped us just short of it.
        a.pose[0] += 0.002
        self.assertEqual(contacts.collision(a, a.pose), 'rock')
        stuck_x = a.pose[0]
        for _ in range(20):
            a.step(-1.0, -1.0)
        self.assertLess(a.pose[0], stuck_x - 0.1)

    def test_lance1_pushes_a_rock_with_its_plate(self):
        # LANCE-1 raises its trencher and pushes with the plate between its
        # tracks (csm-sim's frame_push_plate), as it was built to.
        code = f"""
import json
import numpy as np
from lunasim.parameters import value
from lunasim.sim.arena import Arena
offset, scale, _, _ = value('hopper', 'actuator_angle')
raised = (offset - value('hopper', 'raised_angle_rad')) / scale
a = Arena(7, 0.3, [['rock', 1.9, {LANE_Y}, 0.32, 0.30, 0.24, 'rounded']])
a.pose = np.array([{START_X}, {LANE_Y}, 0.0])
a.attitude()
body = a.bodies[0]
start, points = body.x, []
for _ in range(160):
    a.step(0.6, 0.6, actuator=raised)
    points += [effect['point'].tolist() for effect in a.chassis.rock_effects.values()]
print(json.dumps(dict(moved=body.x - start, gap=body.x - a.pose[0], points=points,
                      pitch=float(np.degrees(np.arctan(a.grade[0]))))))
"""
        result = run_python(code, robot=LANCE1)
        self.assertEqual(result.returncode, 0, result.stderr[-2000:])
        out = json.loads(result.stdout)
        self.assertGreater(out['moved'], 0.4)
        self.assertLess(abs(out['pitch']), 4)
        # It touched the rock with the plate, 0.19-0.27 m ahead of the body
        # origin, between the tracks.
        u, v = np.array(out['points']).T
        self.assertTrue(((u > 0.15) & (u < 0.3) & (np.abs(v) < 0.245)).all())


if __name__ == '__main__':
    unittest.main()


@unittest.skipUnless(PUSHING, 'rocks are fixed')
class ScoopsOnRockTest(unittest.TestCase):
    def lower_onto(self, size, rps):
        """The trencher lowered onto a rock for 4 s. Returns the arena, how far
        the rock moved and the most the chain's motor worked on it (A)."""
        a = Arena(7, 0.3, [['rock', 2.0, LANE_Y, *size, 'rounded']])
        a.pose = np.array([2.0 - a.ladder.center_m - 0.1, LANE_Y, 0.0])
        a.attitude()
        start, most = a.bodies[0].x, 0.0
        for tick in range(80):
            a.step(0.0, 0.0, Tools(-1.0 if tick > 5 else 0.0, rps))
            most = max(most, a.ladder.load.stone_a)
        return a, a.bodies[0].x - start, most

    def test_the_running_chain_drags_a_small_rock_forward(self):
        size = (0.22, 0.20, 0.12)
        self.assertLess(abs(self.lower_onto(size, 0.0)[1]), 0.005)
        _, moved, amps = self.lower_onto(size, 55.0)
        self.assertGreater(moved, 0.02)
        self.assertGreater(amps, 2.0)

    def test_a_heavy_rock_loads_the_chain_and_stays(self):
        _, moved, amps = self.lower_onto((0.32, 0.30, 0.18), 55.0)
        self.assertLess(abs(moved), 0.01)
        self.assertGreater(amps, 4.0)

    def test_scoops_grind_against_a_wall(self):
        loads = []
        for rps in (0.0, 55.0):
            a = Arena(7, 0.3, [])
            a.pose = np.array([a.ladder.center_m + 0.45, 2.9, np.pi])
            a.attitude()
            most = 0.0
            for tick in range(80):
                a.step(0.25, 0.25, Tools(-1.0 if tick < 60 else 0.0, rps))
                most = max(most, a.wall_on_scoops)
            loads.append(most)
        self.assertEqual(loads[0], 0.0)
        self.assertGreater(loads[1], 50.0)
