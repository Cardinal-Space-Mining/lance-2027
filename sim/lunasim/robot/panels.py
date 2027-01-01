"""The clear walls of the hopper (cad.clear_walls), which the CAD draws solid.
They are looked through like the sheets of LANCE-1's dust chute
(native/surface.h throughSheets)."""

from functools import lru_cache

import numpy as np

from ..parameters import PARAMETERS
from . import chute

CLEAR_WALLS = PARAMETERS['cad'].get('clear_walls', {}).get('value', [])
COLORS = np.array([wall['edge_real'] for wall in CLEAR_WALLS], float).reshape(-1, 3)
EDGE = 0.006  # m, the share of a clear wall's outline whose cut edge shows


def cad_color(srgb):
    """What the cache holds for a colour of the CAD (robot_cad.py convert)."""
    return 0.025 + 0.76 * (np.array(srgb) / 255) ** 2.2


def both_sides(outline, y):
    """Triangles of a flat panel at y and at -y, around the middle of its
    outline of [x, z]."""
    rim = np.insert(np.array(outline, float), 1, y, axis=1)
    middle = np.broadcast_to(rim.mean(axis=0), rim.shape)
    left = np.stack([middle, rim, np.roll(rim, -1, 0)], axis=1)
    return np.concatenate([left, left * [1, -1, 1]])


def clear_edges(first):
    """The bright cut edges of the clear walls, in the hinge frame."""
    rows = [np.zeros((0, 10))]
    for number, wall in enumerate(CLEAR_WALLS):
        outer = np.array(wall['outline_x_z_m'], float)
        inward = outer.mean(axis=0) - outer
        inner = outer + inward * EDGE / np.linalg.norm(inward, axis=1)[:, None]
        for k in range(len(outer)):
            after = (k + 1) % len(outer)
            strip = both_sides([outer[k], outer[after], inner[after], inner[k]], wall['y_m'])
            material = np.full(len(strip), first + number)
            rows.append(np.c_[strip.reshape(-1, 9), material])
    return np.concatenate(rows)


def without_clear_walls(faces, colors, first):
    """The faces of the hopper less those of its clear walls."""
    original = colors[np.clip(faces[:, 9].astype(int) - first, 0, len(colors) - 1)]
    aside = np.abs(faces[:, [1, 4, 7]]).min(axis=1)
    for wall in CLEAR_WALLS:
        wanted = np.abs(original - cad_color(wall['cad'])).max(axis=1) < 0.006
        kept = ~(wanted & (aside > wall['beyond_y_m']))
        faces, original, aside = faces[kept], original[kept], aside[kept]
    return faces


@lru_cache(maxsize=2)
def clear_sheets(cover):
    """All that is clear, as surface.h Sheet (corner, two sides and haze), the
    middle of it and how far it reaches. cover adds the dust chute."""
    rows = [chute.SHEETS] if cover else [np.empty((0, 4, 3))]
    for wall in CLEAR_WALLS:
        a, b, c = both_sides(wall['outline_x_z_m'], wall['y_m']).transpose(1, 0, 2)
        haze = np.broadcast_to([wall['haze'], 0, 0], a.shape)
        rows.append(np.stack([a, b - a, c - a, haze], axis=1))
    sheets = np.ascontiguousarray(np.concatenate(rows))
    return sheets, *chute.reach(sheets)
