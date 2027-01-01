"""Regolith that packs into a track's running gear and drags on its motor.

At KSC 2026 the tracks at times needed far more current than the soil they
stood on can account for, for half a minute and on one side at a time. How
much a track packs depended on how well it was tightened, which no log holds.
So this is a condition of each track that a run starts with, drawn from the
seed, and not a result of the soil around it (docs/calibration.md, Packed
tracks)."""

import numpy as np

from ..parameters import value

LUMPS_PER_M, LUMP_SHARE, LUMP_SPREAD = value('power', 'track_lumps')
CLEARING_M = value('power', 'track_clearing_m')
BUILDUP_PER_M = value('power', 'track_buildup_per_m')
SLACK, TENSION_SPREAD = value('power', 'track_slack')
MOST = 4.0  # times the usual drag that packed soil adds at the most
STREAM = 907  # random stream of the tracks' condition and what packs into them
CLEAN, KSC, ONE_SLACK = CONDITIONS = ('clean', 'ksc', 'slack')


class Clogging:
    """The drag that packed soil adds to each track (left, right), as a share
    of the drag it has anyway."""

    def __init__(self, seed, condition=CLEAN):
        if condition not in CONDITIONS:
            raise ValueError(f'tracks: {condition!r} is not one of {", ".join(CONDITIONS)}')
        self.rng = np.random.default_rng([*np.atleast_1d(seed), STREAM])
        self.condition = condition
        self.looseness = self.tension()
        self.lumps = np.zeros(2)  # on their way through
        self.buildup = np.zeros(2)  # caked on for the rest of the run

    def tension(self):
        """How readily each track packs: 0 never, 1 like LANCE-2's at KSC."""
        if self.condition == CLEAN:
            return np.zeros(2)
        typical = np.exp(self.rng.normal(0, TENSION_SPREAD, 2))
        side = self.rng.integers(2)
        if self.condition == ONE_SLACK:
            typical[side] = SLACK
        return typical

    @property
    def share(self):
        return np.minimum(self.lumps + self.buildup, MOST)

    def advance(self, travel):
        """Each belt has run on by travel (m, left and right)."""
        if not self.looseness.any():
            return
        travel = np.abs(travel)
        self.lumps *= np.exp(-travel / CLEARING_M)
        caught = self.rng.random(2) < self.looseness * LUMPS_PER_M * travel
        size = LUMP_SHARE * np.exp(self.rng.normal(0, LUMP_SPREAD, 2))
        self.lumps += caught * size
        self.buildup += BUILDUP_PER_M * self.looseness * travel
