"""A sweep is fired over 50 ms by two heads that look opposite ways, so it is skewed
while the robot moves."""

import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from lunasim.sensors.scene import KSC, Scene, reported, scan
from lunasim.sim.arena import Arena

SWEEP_S = 0.05
LOWER = KSC[:, 1] < 8  # hardware layers 0-7, the head that looks down


def turned_by(angle):
    return np.angle(np.exp(1j * angle))


class SweepTimingTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.a = Arena.from_plan(7, dict(start=[1.4, 1.5, 0.0], features=[]))
        cls.a.attitude()

    def errors_of(self, yaw_rate=0.0, speed=0.0):
        """For a robot that arrived at its pose turning or driving: where the points that
        didn't hit it are reported and where they are, from the robot's middle, and each one's
        beam."""
        a = self.a
        before = Rotation.from_euler('z', -yaw_rate * SWEEP_S).as_matrix() @ a.R
        sweep = scan(Scene(a), (before, a.base - speed * SWEEP_S * a.R[:, 0]), None, clean=True)
        kept = sweep['semantic'] != 8
        true = sweep['truth_xyz'][kept] - a.base
        return reported(sweep, a)[kept] - a.base, true, sweep['beam'][kept]

    def test_the_heads_look_opposite_ways(self):
        azimuth = np.arctan2(KSC[:, 3], KSC[:, 2])
        # Where each head would look at the start of the sweep, from all its beams.
        start = [
            np.angle(np.exp(1j * (azimuth[head] - 2 * np.pi * KSC[head, 0])).mean())
            for head in (LOWER, ~LOWER)
        ]
        self.assertAlmostEqual(abs(turned_by(start[0] - start[1])), np.pi, delta=0.05)

    def test_a_still_robot_sees_things_where_they_are(self):
        found, true, _ = self.errors_of()
        self.assertLess(abs(found - true).max(), 0.002)

    def test_turning_skews_each_beam_by_the_time_left_when_it_fired(self):
        rate = 1.0
        found, true, beam = self.errors_of(yaw_rate=rate)
        off = turned_by(np.arctan2(*found.T[1::-1]) - np.arctan2(*true.T[1::-1]))
        late = rate * SWEEP_S * (1 - KSC[beam, 0])
        far = np.hypot(*true.T[:2]) > 0.8
        self.assertLess(np.percentile(abs(off - late)[far], 95), 0.003)
        # So in one direction the two heads disagree by half a turn's time.
        ahead = far & (abs(np.arctan2(*true.T[1::-1]) - 1.8) < 0.3)
        apart = np.median(off[ahead & LOWER[beam]]) - np.median(off[ahead & ~LOWER[beam]])
        self.assertAlmostEqual(abs(apart), rate * SWEEP_S / 2, delta=0.004)

    def test_driving_shifts_the_early_beams_ahead(self):
        found, true, beam = self.errors_of(speed=0.5)
        late = 0.5 * SWEEP_S * (1 - KSC[beam, 0])
        np.testing.assert_allclose((found - true) @ self.a.R[:, 0], late, atol=0.002)


if __name__ == '__main__':
    unittest.main()
