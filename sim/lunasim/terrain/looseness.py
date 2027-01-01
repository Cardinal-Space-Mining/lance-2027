"""How loose the bed is before the match, from the driver's ratings of the ground
at KSC 2026: 1 (hard) to 5 (fluff).

A rated bed has a map of them. A generated one draws its own from the seed, with
the averages, the spread and the size of the patches of the two rated beds
(docs/calibration.md, Ground the driver felt): the start is trodden hard, and the
fluff lies where others dug.
"""

import numpy as np
from scipy.ndimage import gaussian_filter, map_coordinates

from ..parameters import value

COVER_BY_RATING = value('soil', 'bed_loose_by_rating_m')
SOFTEST = len(COVER_BY_RATING)
START, EXCAVATION, CONSTRUCTION, ELSEWHERE = value('looseness', 'zone_ratings')
SPREAD = value('looseness', 'spread')
PATCH_M = value('looseness', 'patch_m')
BORDER_M = 0.25  # over which one zone's rating passes into the next's


def cover(rating):
    """Loose cover (m) of ground with this rating."""
    return np.interp(rating, np.arange(1, SOFTEST + 1), COVER_BY_RATING)


def rated(looseness, x, y):
    """The ratings of a map of square cells, smooth between their centres."""
    at = [axis / looseness['cell_m'] - 0.5 for axis in (y, x)]
    return map_coordinates(np.array(looseness['ratings']), at, order=1, mode='nearest')


def drawn(zones, x, y, noise, cell_m):
    """Ratings for a bed nobody rated. noise is smooth, about 1 in size, with
    patches PATCH_M across; zones are the match's (competition.Zones)."""
    mean = np.full(x.shape, float(ELSEWHERE))
    for name, rating in (
        ('construction', CONSTRUCTION),
        ('excavation', EXCAVATION),
        ('start', START),
    ):
        x0, y0, x1, y1 = getattr(zones, name)
        mean[(x >= x0) & (x <= x1) & (y >= y0) & (y <= y1)] = rating
    mean = gaussian_filter(mean, BORDER_M / cell_m, mode='nearest')
    # Few patches much looser than the zone, none harder than hard.
    rating = 1 + (mean - 1) * np.exp(SPREAD * noise - SPREAD**2 / 2)
    return np.minimum(rating, SOFTEST)
