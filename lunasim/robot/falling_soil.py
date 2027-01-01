"""The visible shape of soil in flight: a closed surface around the grains that
are close together, lumps standing out of it, and a few crumbs for each grain
flying on its own, drawn out as a camera's exposure shows them."""

import numpy as np

from .drawing import fill_cells, shape_clods, surface_nets

LOOSE_SOIL = 14  # material of soil in the hopper or in the air (native/surface.h)
CELL_M = 0.02  # of the grid the surface is drawn on
BURIED = 0.7  # share around a grain that lies too deep to be seen
FILLED = 0.15  # share of a cell that counts as inside: low, as soil opens up when it breaks
LUMP_SHARE = 0.10  # of the grains at the surface that show as lumps
LUMP_VOLUMES = 2.0, 14.0  # of the smallest and largest, in grains
EXPOSURE_S = 1 / 60  # of a camera: a crumb falls a few centimetres meanwhile
CRUMBS = 6  # that a grain flying on its own shows as
CLOUD = 9  # crumbs that show a parcel of a spray
CLOUD_SPREAD_M = 0.018


def triangles(stream):
    """The triangles of the soil in flight: of what holds together, and of the
    crumbs that fly on their own."""
    points = stream.positions
    volume = stream.volume
    speed = stream.grains['velocity'].astype(float)
    low = np.floor(points.min(axis=0) / CELL_M).astype(int) - 2
    local = points / CELL_M - low
    shape = np.ceil(local.max(axis=0)).astype(int) + 3
    filled, around = fill_cells(local, volume / CELL_M**3, shape)
    surface = (surface_nets(filled, FILLED) + low) * CELL_M
    alone = around <= FILLED
    lump = ~alone & (around < BURIED) & (stream.lump < LUMP_SHARE)
    # Many small ones and few large: sizes spread evenly over their logarithm.
    least, most = LUMP_VOLUMES
    size = least * (most / least) ** (stream.lump[lump] / LUMP_SHARE)
    solid = np.concatenate([surface, clods(points[lump], volume[lump] * size)])
    crumbs = streaks(*crumble(*merge(points[alone], volume[alone], speed[alone])))
    return solid, crumbs


def clods(centers, volumes):
    """An irregular octahedron of the given volume at each point. Its shape and
    attitude follow from the volume, so it keeps them while it falls."""
    return shape_clods(centers, volumes)


def streaks(centers, volumes, velocities):
    """A clod at each point, drawn out along the way it moves during a camera's
    exposure and as much thinner."""
    return shape_clods(centers, volumes, velocities, EXPOSURE_S)


def crumble(centers, volumes, velocities):
    """The crumbs, large and small, that share the soil and the way of each grain."""
    k = np.arange(CRUMBS)
    share = np.exp(-0.35 * k)
    share /= share.sum()
    own = 2 * np.pi * (volumes * 1.9e7 % 1)[:, None]
    a, b = 2.4 * k + own, 3.9 * k + 5 * own
    scatter = np.stack([np.cos(a), np.sin(a) * np.cos(b), np.sin(b)], axis=2)
    spread = CELL_M * np.sqrt((k + 0.5) / CRUMBS)[:, None]
    return (
        (centers[:, None] + spread * scatter).reshape(-1, 3),
        (volumes[:, None] * share).ravel(),
        np.repeat(velocities, CRUMBS, axis=0),
    )


def cloud(parcels):
    """Crumbs strewn around each parcel of a spray, their volumes and velocities:
    most are fine, a few large."""
    k = np.arange(CLOUD)
    # A parcel's sideways speed never changes: it tells one from the next.
    own = 1e4 * parcels[:, 4:5] % 7
    a, b = 2.4 * k + own, 3.9 * k + 5 * own
    scatter = np.stack([np.cos(a), np.sin(a) * np.cos(b), np.sin(b)], axis=2)
    reach = CLOUD_SPREAD_M * np.sqrt((k + 0.5) / CLOUD) * (0.5 + own / 7)
    volumes = parcels[:, 7:8] * (np.exp(-0.6 * k) * 0.06 + 0.006) * (0.4 + (3 * own % 1.5))
    # The scoops let them go one after another, not all at once each tick.
    late = 0.05 * own / 7
    centers = parcels[:, :3] - late * parcels[:, 3:6] - [0, 0, 4.9] * late**2
    centers = centers[:, None] + reach[..., None] * scatter
    return centers.reshape(-1, 3), volumes.ravel(), np.repeat(parcels[:, 3:6], CLOUD, axis=0)


def merge(points, volumes, velocities):
    """One clod for the loose grains that share a cell."""
    if not len(points):
        return points, volumes, velocities
    cell = np.floor(points / CELL_M).astype(int)
    _, group = np.unique(cell, axis=0, return_inverse=True)
    group = group.ravel()
    total = np.bincount(group, volumes)
    means = [np.bincount(group, volumes * axis) / total for axis in np.c_[points, velocities].T]
    means = np.stack(means, axis=1)
    return means[:, :3], total, means[:, 3:]
