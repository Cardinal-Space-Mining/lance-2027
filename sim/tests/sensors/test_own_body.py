"""What the LiDAR sees of its own robot, with the ladder up and down."""

import unittest

import numpy as np

from lunasim.robot import robot_cad
from lunasim.sensors.own_body import CLEAR, OFFSET
from lunasim.sensors.scene import KSC_FIRING, KSC_VIEW, Scene, fired, scan
from lunasim.sim.arena import Arena

ANGLES = np.radians([1.0, 10.0, 18.0])  # of the hopper: raised, driving, digging


class OwnBodyTest(unittest.TestCase):
    def setUp(self):
        self.a = Arena.from_plan(7, dict(start=[1.0, 1.0, 0.0], features=[]))
        self.a.attitude()

    def test_as_the_whole_cad(self):
        """The cached body against the CAD as the cameras draw it."""
        for angle in ANGLES:
            self.a.rig.angle = angle
            seen = KSC_VIEW.ranges(self.a)
            self.a.rig.angle = angle + OFFSET
            scene = Scene(self.a, robot=False)
            robot_cad.attach(scene)
            origins, directions = fired(KSC_FIRING, (self.a.R, self.a.base), self.a)
            hits = scene.trace(origins + CLEAR * directions, directions)
            drawn = np.where(hits[3] == 8, hits[0] + CLEAR, np.inf)
            self.assertGreater(np.isfinite(seen).sum(), 1000)
            self.assertLess((np.isfinite(seen) != np.isfinite(drawn)).sum(), 10)
            both = np.isfinite(seen) & np.isfinite(drawn)
            self.assertLess(np.median(abs(seen[both] - drawn[both])), 1e-3)

    def test_a_raised_ladder_hides_more(self):
        hidden = []
        for angle in ANGLES:
            self.a.rig.angle = angle
            sweep = scan(Scene(self.a), (self.a.R, self.a.base), None, clean=True)
            hidden.append((sweep['semantic'] == 8).sum())
        self.assertGreater(hidden[0], hidden[1])
        self.assertGreater(hidden[1], hidden[2])

    def test_goes_with_the_robot(self):
        first = scan(Scene(self.a), (self.a.R, self.a.base), None, clean=True)
        self.a.pose = np.array([3.0, 2.0, 1.0])
        self.a.attitude()
        moved = scan(Scene(self.a), (self.a.R, self.a.base), None, clean=True)
        own = [set(sweep['beam'][sweep['semantic'] == 8]) for sweep in (first, moved)]
        self.assertGreater(len(own[0] & own[1]), 0.95 * len(own[0]))


if __name__ == '__main__':
    unittest.main()
