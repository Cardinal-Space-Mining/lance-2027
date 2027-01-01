"""Rocks as rigid ground the robot can climb (rocks.contact_model = climb or push).

A rock under a belt or the hull lifts the chassis; only a face deeper than
rocks.face_depth_m into the robot's lower envelope stops it. Structure (the
walls, the column) always stops it; the KSC divider is ordinary rocks. csm-dev
docs/plans/LUNASIM_CONTACTS.md, steps 1-2, for fixed rocks.
"""

import unittest

import numpy as np

from lunasim.parameters import value
from lunasim.sim.arena import NO_ROCK, Arena
from lunasim.sim.belts import HALF_GAUGE
from lunasim.sim.ground import CELL, local

LANE_Y = 3.8  # clear of the KSC column and divider rocks
START_X, ROCK_X = 0.9, 1.9


def pin(a):
    """Make every rock too heavy to shove, so it stays where it is."""
    for body in a.bodies:
        body.mass = 1e6


def drive_at_rock(height, offset, ticks=110, pinned=True):
    """Drive straight at one rounded rock 0.32 x 0.30 m, height m tall, offset
    m to the left of the robot's centreline. Returns the arena and the largest
    roll (rad) and rock load (N) seen. A pinned rock can't be shoved."""
    a = Arena(7, 0.3, [['rock', ROCK_X, LANE_Y + offset, 0.32, 0.30, height, 'rounded']])
    if pinned:
        pin(a)
    a.loose.fill(0.02)
    a.pose = np.array([START_X, LANE_Y, 0.0])
    a.attitude()
    roll = load = 0.0
    contacts = set()
    for _ in range(ticks):
        a.step(1.0, 1.0)
        roll = max(roll, abs(a.grade[1]))
        load = max(load, a.chassis.rock_load)
        contacts.add(a.contact)
    return a, roll, load, contacts


@unittest.skipUnless(value('rocks', 'contact_model') in ('climb', 'push'), 'rocks are walls')
def heavy_rock_arena(height):
    """One rock of 100 kg in the way, a little over half of its height above
    grade. A seed's divider isn't sure to have one like it. The ground has no
    boot prints: how deep a spinning track digs varies with those under it."""
    rock = ['rock', 2.9, LANE_Y, 0.55, 0.52, height, 'block']
    a = Arena(3, features=[[*rock, dict(yaw=0.4, embed=0.45, radius=0.3)]], trampled=0.0)
    a.bodies[0].mass = max(100.0, a.bodies[0].mass)
    return a


class RockContactTest(unittest.TestCase):
    def test_every_rock_cell_has_a_top(self):
        a = Arena(7)
        rocks = a.fixed & ~a.structure
        self.assertTrue(rocks.any())
        self.assertFalse((rocks & (a.rock_top <= NO_ROCK)).any())
        self.assertFalse(((a.rock_top > NO_ROCK) & ~a.fixed).any())
        # The divider's rocks are rocks like any other; only the column is
        # structure in the bed.
        self.assertFalse(a.structure[0:230, 318:370].any())
        self.assertTrue((a.rock_top[0:230, 318:370] > NO_ROCK).any())
        self.assertFalse((a.structure & (a.rock_top > NO_ROCK)).any())

    def test_a_track_climbs_a_low_rock(self):
        a, roll, load, contacts = drive_at_rock(0.10, HALF_GAUGE)
        self.assertGreater(a.pose[0], ROCK_X + 1.0)  # well past it
        self.assertGreater(np.degrees(roll), 3)  # one track rode up
        self.assertGreater(load, 100)  # the rock carried the robot
        self.assertIn('rock', contacts)

    def test_a_rock_too_steep_to_pull_over_stalls_the_track(self):
        # At full throttle: it makes it over one of 18 cm.
        a, _, _, _ = drive_at_rock(0.195, HALF_GAUGE, ticks=60)
        self.assertLess(a.pose[0], ROCK_X - 0.4)
        self.assertEqual(a.contact, 'rock')
        self.assertEqual(a.chassis.speed, 0.0)

    def test_a_tall_rock_stops_the_track(self):
        a, _, _, contacts = drive_at_rock(0.24, HALF_GAUGE, ticks=60)
        self.assertLess(a.pose[0], ROCK_X - 0.4)
        self.assertEqual(a.contact, 'rock')

    def test_a_rock_between_the_tracks_passes_under(self):
        a, roll, _, _ = drive_at_rock(0.06, 0.0)
        self.assertGreater(a.pose[0], ROCK_X + 1.0)
        self.assertLess(np.degrees(roll), 2)

    def test_riding_a_rock_counts_as_contact_in_the_obstacle_zone(self):
        from lunasim.sim.competition import Match

        for start_x, penalty in ((0.9, 0), (4.0, 50)):  # mine zone, obstacle zone
            rock = ['rock', start_x + 1.0, LANE_Y + HALF_GAUGE, 0.32, 0.30, 0.10, 'rounded']
            a = Arena(7, 0.3, [rock])
            pin(a)
            a.match = Match()
            a.pose = np.array([start_x, LANE_Y, 0.0])
            a.attitude()
            for _ in range(70):
                a.step(1.0, 1.0)
            self.assertGreater(a.pose[0], start_x + 1.5)
            self.assertEqual(a.match.report(a)['obstacle_penalty'], penalty, start_x)

    def test_a_heavy_rock_stops_the_robot(self):
        # About 18 cm above grade and 100 kg, like the largest that csm-sim has
        # in its divider: the cutter rides partway up the flank and the robot
        # stalls against it; the rock doesn't move.
        a = heavy_rock_arena(0.33)
        rock_x = [body.x for body in a.bodies]
        a.pose = np.array([2.06, LANE_Y, 0.0])
        a.attitude()
        # Impose the original collision trajectory above motor free speed. The
        # belts dig in for a few seconds before it stops for good.
        for _ in range(160):
            a.step(1.0, 1.0, motor_feedback=True)
        stalled_x = a.pose[0]
        for _ in range(40):
            a.step(1.0, 1.0, motor_feedback=True)
        self.assertEqual(a.contact, 'rock')
        self.assertAlmostEqual(a.pose[0], stalled_x, places=3)
        self.assertLess(a.pose[0], 2.73)  # partway up; the rock is 2.62 to 3.18
        self.assertEqual([body.x for body in a.bodies], rock_x)

    def test_a_stall_at_a_rock_keeps_spoil_at_the_tracks(self):
        a = heavy_rock_arena(0.6)  # too tall to climb
        a.pose = np.array([2.06, LANE_Y, 0.0])
        a.attitude()
        for _ in range(150):
            if a.step(0.44, 0.44):
                break
        self.assertEqual(a.contact, 'rock')
        start = a.z.copy()
        for _ in range(100):
            a.step(0.44, 0.44)
        x, y, yaw = a.pose
        u, v = local(a.X - x, a.Y - y, yaw)
        near = (abs(abs(v) - HALF_GAUGE) < 0.16) & (abs(u) < 0.52)
        raised_l = (a.z - start).clip(0) * CELL**2 * 1000
        self.assertGreater(raised_l[near].sum(), 0.1)
        self.assertGreater(raised_l[near].sum(), 0.75 * raised_l.sum())
        self.assertLess(raised_l.sum(), 2.5)
        self.assertLess(raised_l[~near].sum(), 0.25)
        self.assertAlmostEqual(a.mass(), a.original_mass, places=7)

    def test_the_column_still_stops_the_robot(self):
        a = Arena(3, features=[])
        a.pose = np.array([2.4, 2.48, 0.0])
        a.attitude()
        for _ in range(40):
            a.step(1.0, 1.0)
        self.assertEqual(a.contact, 'column')
        self.assertLess(a.pose[0] + 0.6, 3.24 + 0.05)


if __name__ == '__main__':
    unittest.main()
