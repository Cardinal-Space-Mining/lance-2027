"""The robot against the venue's walls, by height (contacts.wall_contacts).

The structure around the bed is mapped in 5 cm slabs of height from the venue
meshes, and the robot meets it where its CAD occupies the same slab: parts
above KSC's pipe reach over it to the wall behind. Against a wall the robot
slides along it with friction (walls.sliding_friction) or turns off it,
instead of stopping. A robot without CAD stops at the bed's edges.
"""

import unittest

import numpy as np

from lunasim.parameters import value
from lunasim.robot import envelope
from lunasim.sim import contacts
from lunasim.sim.arena import Arena

BY_HEIGHT = value('rocks', 'contact_model') != 'block' and envelope.available()


def drive(pose, left, right, ticks):
    a = Arena(7, 0.3, [])
    a.pose = np.array(pose, float)
    a.attitude()
    contacts = set()
    for _ in range(ticks):
        a.step(left, right)
        contacts.add(a.contact)
    return a, contacts


@unittest.skipUnless(BY_HEIGHT, 'walls are the bed edges')
class WallTest(unittest.TestCase):
    def test_the_robot_slides_along_a_wall_it_meets_at_an_angle(self):
        a, contacts = drive([3.0, 3.9, np.radians(30)], 1.0, 1.0, 60)
        self.assertIn('wall', contacts)
        self.assertGreater(a.pose[0], 4.0)  # 1.1 m along the north wall
        self.assertAlmostEqual(a.pose[2], np.radians(30), places=2)

    def test_head_on_the_wall_stops_it(self):
        a, contacts = drive([3.0, 3.9, np.pi / 2], 1.0, 1.0, 40)
        self.assertEqual(a.contact, 'wall')
        self.assertAlmostEqual(a.chassis.speed, 0.0)
        self.assertLess(a.pose[1], 4.45)

    def test_it_turns_off_a_wall_it_is_against(self):
        a, _ = drive([3.0, 3.9, np.pi / 2], 1.0, 1.0, 40)
        heading = a.pose[2]
        for _ in range(40):
            a.step(-1.0, 1.0)
        self.assertGreater(a.pose[2] - heading, np.radians(90))

    def test_its_rear_reaches_over_the_pipe(self):
        # Reversing into the west wall, the hopper's rear hangs over the pipe
        # (5-25 cm high) until it meets the wall behind.
        a, _ = drive([1.2, 2.0, 0.0], -1.0, -1.0, 40)
        u, v, _, _ = envelope.cells(round(a.rig.angle / envelope.ANGLE_STEP))
        x = a.pose[0] + np.cos(a.pose[2]) * u - np.sin(a.pose[2]) * v
        self.assertEqual(a.contact, 'wall')
        self.assertLess(x.min(), -0.08)
        self.assertGreater(x.min(), -0.3)

    def test_it_drives_off_a_wall_it_sank_into(self):
        # Spinning belts against a wall dig the robot down until its rear
        # reaches the wall's lower slabs where it stands. It must still be
        # able to drive and turn off it.
        a, _ = drive([1.2, 2.0, 0.0], -1.0, -1.0, 40)
        a.base = a.base - [0.0, 0.0, 0.12]
        self.assertGreater(len(contacts.wall_contacts(a, a.pose)), 0)
        x = a.pose[0]
        a.step(1.0, 1.0)
        a.step(1.0, 1.0)
        self.assertGreater(a.pose[0], x + 0.005)


if __name__ == '__main__':
    unittest.main()
