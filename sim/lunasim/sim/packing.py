"""Equivalent loose thickness is an integral of excess pore volume."""

import numpy as np

from ..parameters import value

MIX = value('soil', 'mixing_depth_m')
BREAKUP = value('soil', 'breakup_energy_j_per_m3')
YIELD = value('soil', 'shear_yield_fraction')
# Of soil that has been moved, of loose and of firm soil that hasn't.
COHESIONS = value('soil', 'cohesion_pa')
COHESION = COHESIONS[2]
COMPACT = value('soil', 'compact_density_kg_per_m3')
# Sheared soil ends at one density, looser or denser as it was: the share of the excess
# pores of loose soil that this leaves, how deep a belt's cleats churn, and over what slide (m).
CRITICAL, CHURNED, CHURN_SLIDE = value('soil', 'critical_state')
# The slide (m) over which belts break the bonds of the top, and how deep that goes (compact m).
WORN_SLIDE, WORN = value('soil', 'worn_slide_m'), 2 * MIX
SCOUR_ACROSS, SCOUR_ALONG = value('soil', 'scour_rate')
DRAG_LAYER = value('soil', 'drag_layer_m')
BANK_RISE = value('soil', 'bank_rise_m')
BEARING_TIME = value('soil', 'bearing_time_s')
RATIO = value('soil', 'loose_density_kg_per_m3') / COMPACT
# Loose-equivalent thickness that must close to reach settled density.
SETTLE_SHARE = (1 - COMPACT * RATIO / value('soil', 'settled_density_kg_per_m3')) / (1 - RATIO)
# Cohesion as metres of soil, c / (rho g), for how high a bank stands (geometry.h, bankStands).
HEADS = np.array(COHESIONS) / (COMPACT * 9.81 * np.array([RATIO, RATIO, 1]))
FALL = COMPACT * 9.81 / BREAKUP


def removed(loose, depth, available):
    """Integral of a linear packing transition, mirrored in geometry.h."""
    cap = np.maximum(0.0, loose - MIX)
    span = np.clip(depth - cap, 0, 2 * MIX)
    top = np.minimum(cap, depth) + np.minimum(1.0, loose / MIX) * span * (1 - span / (4 * MIX))
    # A shallow column cannot leave more pore volume than soil at the floor.
    return np.minimum(np.minimum(loose, depth), np.maximum(top, loose - (available - depth)))


def strength(loose, damage):
    """Intact fraction of the surface. Compaction alone cannot heal broken bonds."""
    return np.maximum(0.0, 1 - loose / MIX) * np.maximum(0.0, 1 - damage / (2 * MIX))


def extract(tags, where, mass, remaining):
    """Transfer a passive tracer in compact-equivalent metres.

    Mix in the top 2*MIX of mass, deepening the layer if a pile is thicker.
    The tracer can never exceed the slice or what the column contains.
    """
    old = tags[where]
    moved = old * np.minimum(1.0, mass / np.maximum(old, 2 * MIX))
    # A bed thinner than the mixing layer must give up any tracer that
    # no longer fits in the mass left above the arena floor.
    moved = np.maximum(moved, old - np.maximum(remaining, 0.0))
    tags[where] = old - moved
    return moved


def displace(depth, top, work):
    """Specific plastic work (J/m³) opens pores in previously compact soil."""
    intact = np.exp(-np.maximum(work, 0.0) / BREAKUP)
    compact = depth - top
    mobile = top + compact * ((1 - intact) / RATIO)
    return mobile + intact * compact, mobile


def transfer(damage, returned, where, depth, top, work, remaining):
    mass = depth - (1 - RATIO) * top
    broken = extract(damage, where, mass, remaining)
    recut = extract(returned, where, mass, remaining)
    bulk, mobile = displace(depth, top, work)
    broken += (mass - broken) * (-np.expm1(-np.maximum(work, 0.0) / BREAKUP))
    return bulk, mobile, broken, recut
