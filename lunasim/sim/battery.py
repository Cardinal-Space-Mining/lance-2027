"""The robot's battery: how its voltage falls with the charge drawn from it.

Past its rated charge it isn't dead at once. A lithium polymer cell gives a few percent
more while its voltage collapses and its resistance climbs, so that it can push less and
less current: the motors slow down, then the electronics go out (sim/electronics.py)."""

import numpy as np

from ..parameters import value

BUS = value('power', 'bus_v')
SOURCE = value('power', 'bus_ohm')
CELLS = value('power', 'battery_cells')
CAPACITY_AH = value('power', 'battery_ah')
CHARGE_DRAWN, CELL_V = np.array(value('power', 'cell_curve')).T
OHM_DRAWN, OHM_TIMES = np.array(value('power', 'resistance_rise')).T

STEADY = 'steady'  # never drains
FULL = 1.0


class Battery:
    """charge is what is left of its rated charge, 1 being full and below 0 when more was
    drawn, or STEADY for a supply that holds the voltage of a half-used pack whatever is
    drawn."""

    def __init__(self, charge=STEADY):
        self.drains = charge != STEADY
        self.charge = FULL if charge == STEADY else float(charge)
        if not 0 <= self.charge <= FULL:
            raise ValueError('battery charge must be from 0 to 1')

    @property
    def flat(self):
        """Its rated charge is used up. It should have been changed long before."""
        return self.drains and self.charge <= 0

    @property
    def left(self):
        """Of its rated charge, for the displays."""
        return max(0.0, self.charge)

    @property
    def open_v(self):
        """Its voltage with nothing drawing on it."""
        if not self.drains:
            return BUS
        return float(CELLS * np.interp(1 - self.charge, CHARGE_DRAWN, CELL_V))

    @property
    def ohm(self):
        """Its resistance with the wiring's: the voltage it loses per amp."""
        if not self.drains:
            return SOURCE
        return float(SOURCE * np.interp(1 - self.charge, OHM_DRAWN, OHM_TIMES))

    def draw(self, amps, dt):
        if self.drains:
            self.charge -= amps * dt / 3600 / CAPACITY_AH
