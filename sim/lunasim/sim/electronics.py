"""What the robot's computer, sensors and radio draw from the battery, and when they go out."""

import numpy as np

from ..parameters import value

IDLE_W, BUSY_W = value('power', 'computer_w')
LIDAR_W = value('power', 'lidar_w')
OTHER_W = value('power', 'other_electronics_w')
LEAST_V, HOLDS_S = value('power', 'electronics_least_v')

STREAM = 911  # random stream of the computer's load
WAVES = 5
PERIOD_S = 2.0, 60.0  # of the ups and downs of its load


class Electronics:
    """They take the same power at any voltage. When it stays too low they go out, and the
    robot with them: nobody can start its computer again during a match."""

    def __init__(self, seed=0):
        rng = np.random.default_rng([*np.atleast_1d(seed), STREAM])
        self.pace = 2 * np.pi / np.exp(rng.uniform(*np.log(PERIOD_S), WAVES))
        self.phase = rng.uniform(0, 2 * np.pi, WAVES)
        self.time_s = self.low_s = 0.0
        self.out = False

    @property
    def busy(self):
        """The share of its full load that the computer works at, 0 to 1."""
        waves = np.sin(self.pace * self.time_s + self.phase).sum()
        return float(np.clip(0.5 + 0.3 * waves * np.sqrt(2 / WAVES), 0, 1))

    @property
    def computer_w(self):
        return 0.0 if self.out else IDLE_W + (BUSY_W - IDLE_W) * self.busy

    @property
    def watts(self):
        return 0.0 if self.out else self.computer_w + LIDAR_W + OTHER_W

    def advance(self, voltage, dt):
        self.time_s += dt
        self.low_s = self.low_s + dt if voltage < LEAST_V else 0.0
        self.out |= self.low_s >= HOLDS_S
