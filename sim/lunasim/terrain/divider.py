"""The row of stones that divides an arena, drawn anew for every seed.

At KSC the crew lays it by hand between the south wall and the column: in the
2026 broadcast it is four or five stones of mixed sizes, never twice in quite
the same place. csm-sim has three, always in one place. The venue file's
barrier_rocks gives the limits.
"""

import numpy as np

STREAM = 703
GAP_M = 0.01  # each stone keeps this far from the middle between two


def stones(barrier, seed):
    """Each stone's place, size and yaw (m, rad), from the first end of the row."""
    rng = np.random.default_rng([*np.atleast_1d(seed), STREAM])
    count = int(rng.integers(barrier['count'][0], barrier['count'][1] + 1))
    middle = rng.uniform(*barrier['x_m'])
    lean = rng.uniform(-1, 1) * barrier['lean_m']
    first, last = (rng.uniform(*end) for end in barrier['ends_y_m'])
    along = np.linspace(0, 1, count)
    places = np.column_stack([middle + (along - 0.5) * lean, first + along * (last - first)])
    places += rng.uniform(-1, 1, places.shape) * barrier['jitter_m']
    apart = np.hypot(*np.diff(places, axis=0).T)
    row = []
    for (x, y), room in zip(places, np.minimum([*apart, 1], [1, *apart]), strict=True):
        radius = min(barrier['reach_m'], room / 2 - GAP_M)
        length = min(rng.uniform(*barrier['length_m']), 2 * radius)
        exposed, buried = rng.uniform(*barrier['exposed_m']), rng.uniform(*barrier['buried_m'])
        row.append(
            dict(
                x=float(x),
                y=float(y),
                length=length,
                width=length * rng.uniform(*barrier['width_fraction']),
                height=exposed + buried,
                embed=buried / (exposed + buried),
                yaw=rng.uniform(-np.pi, np.pi),
                radius=radius,
            )
        )
    return row


def rectangle(barrier, seed):
    """What the row closes off, [x0, y0, x1, y1] m: as wide as its stones reach, and
    from end to end of the layout's own divider, which it stands in for."""
    row = stones(barrier, seed)
    x0 = min(s['x'] - s['radius'] for s in row)
    x1 = max(s['x'] + s['radius'] for s in row)
    _, y0, _, y1 = barrier['layout_obstacle_m']
    return [round(x0, 3), y0, round(x1, 3), y1]
