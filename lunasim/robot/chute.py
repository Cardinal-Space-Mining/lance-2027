"""The clear dust chute around a ladder, for a profile that describes one (its
chute group). Dusty clear sheets are looked through where the surface behind
them is painted (native/surface.h throughSheets); the parts that hold them are
drawn like the rest of the robot. The LiDAR sees through the sheets and none of
it is in its way."""

import numpy as np

from ..parameters import PARAMETERS

GROUP = {name: entry['value'] for name, entry in PARAMETERS.get('chute', {}).items()}
FITTED = bool(GROUP)
COLORS = np.array([*GROUP.get('colors', {}).values()], float).reshape(-1, 3)


def strip(line, inner, outer):
    """Triangles between two distances from the middle along a side view."""
    a, b = np.array(line[:-1], float), np.array(line[1:], float)
    ends = ((a, inner), (b, inner), (b, outer), (a, outer))
    corners = [np.insert(point, 1, y, axis=1) for point, y in ends]
    quads = np.stack(corners, axis=1)
    return np.concatenate([quads[:, [0, 1, 2]], quads[:, [0, 2, 3]]])


def fan(outline):
    """Triangles of a side part's outline around its middle, on the left side."""
    x, z, out = np.array(outline, float).T
    rim = np.stack([x, GROUP['half_width_m'] + out, z], axis=1)
    middle = np.broadcast_to(rim.mean(axis=0), rim.shape)
    return np.stack([middle, rim, np.roll(rim, -1, 0)], axis=1)


def mirrored(triangles):
    return np.concatenate([triangles, triangles[:, ::-1] * [1, -1, 1]])


def shapes(name):
    """The triangles of one named part, in the hinge frame."""
    found = [np.empty((0, 3, 3))]
    if name in GROUP['spans_m']:
        inner, outer = GROUP['bands_m'].get(name, (0.0, GROUP['half_width_m']))
        found.append(mirrored(strip(GROUP['spans_m'][name], inner, outer)))
    if name in GROUP['sides_m']:
        found.append(mirrored(fan(GROUP['sides_m'][name])))
    return np.concatenate(found)


def template(first_material):
    """The opaque parts as moving_cad draws them: corners and material, one
    material per colour from first_material."""
    rows = []
    for k, name in enumerate(GROUP['colors']):
        triangles = shapes(name)
        rows.append(np.c_[triangles.reshape(-1, 9), np.full(len(triangles), first_material + k)])
    return np.concatenate(rows)


def clear_sheets():
    """The clear parts as surface.h Sheet: corner, two sides and haze."""
    rows = [np.empty((0, 4, 3))]
    for name, haze in GROUP.get('haze', {}).items():
        a, b, c = shapes(name).transpose(1, 0, 2)
        rows.append(np.stack([a, b - a, c - a, np.broadcast_to([haze, 0, 0], a.shape)], axis=1))
    return np.ascontiguousarray(np.concatenate(rows))


def reach(sheets):
    """The middle of the clear sheets and how far they reach from it."""
    if not len(sheets):
        return np.zeros(3), 0.0
    a, u, v, _ = sheets.transpose(1, 0, 2)
    corners = np.concatenate([a, a + u, a + v])
    middle = (corners.min(axis=0) + corners.max(axis=0)) / 2
    return middle, np.linalg.norm(corners - middle, axis=1).max()


def solid():
    """What a rock can meet: the clear sheets ahead of the ladder and the lip."""
    if not FITTED:
        return np.empty((0, 9))
    return np.concatenate([shapes(name) for name in ('front', 'cheek', 'lip')]).reshape(-1, 9)


SHEETS = clear_sheets()
