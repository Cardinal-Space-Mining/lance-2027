"""Where the robot's moving parts are drawn."""

import unittest

import numpy as np

from lunasim.robot import moving_cad


class DrawnLadderTest(unittest.TestCase):
    def test_scoops_keep_in_step_with_the_chain_that_digs(self):
        length = moving_cad.circuit(moving_cad.LADDER)[5][-1]
        for turns in (0, 1, 7):
            travel = moving_cad.drawn_travel(-turns * length)
            pos, _ = moving_cad.loop(moving_cad.DRAWN_LADDER, travel + 1e-9, 48, 0.0)
            start, _ = moving_cad.loop(moving_cad.DRAWN_LADDER, 1e-9, 48, 0.0)
            np.testing.assert_allclose(pos, start, atol=1e-6)

    def test_cutter_is_drawn_where_it_digs(self):
        tip, drawn = moving_cad.LADDER[-1], moving_cad.DRAWN_LADDER[-1]
        np.testing.assert_allclose(drawn[:2], tip[:2], atol=0.005)


if __name__ == '__main__':
    unittest.main()
