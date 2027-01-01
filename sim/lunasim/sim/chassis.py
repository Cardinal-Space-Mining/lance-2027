"""Compliant tracked chassis. All units SI, positive grades raise the nose/left."""

import ctypes as ct
from functools import lru_cache

import numpy as np
from scipy.ndimage import map_coordinates

from .. import native
from ..parameters import value
from ..robot import envelope
from . import fields, packing, rocks
from .belts import (
    AXLES,
    BELT_FRONT_X,
    BELT_HALF_WIDTH,
    BELT_REAR_X,
    CONTACT_HALF_LENGTH,
    HALF_GAUGE,
    ROLLER_RADIUS,
    TRACK_PULL,
    TURN_CENTER_X,
    U,
    V,
)
from .ground import COMPACT_DENSITY
from .mechanism import LIFT_RATE, TIP_HEIGHT, TIP_X, TIP_Z
from .plough import bank_push, side_moment
from .shear import LENGTH as SHEAR_LENGTH

# The robot's dimensions are in its profile (lunasim/robots/<name>.json).
ARMS = np.stack([np.ones(U.size), U.ravel(), V.ravel()])
PROFILE_HALF_LENGTH = value('tracks', 'contact_profile_half_length_m')
if PROFILE_HALF_LENGTH > ROLLER_RADIUS:
    raise ValueError(
        'robot profile: tracks.contact_profile_half_length_m '
        f'({PROFILE_HALF_LENGTH}) must not exceed support_roller_radius_m ({ROLLER_RADIUS})'
    )
OFFSET = np.linspace(-PROFILE_HALF_LENGTH, PROFILE_HALF_LENGTH, 13)
ARC = ROLLER_RADIUS - np.sqrt(ROLLER_RADIUS**2 - OFFSET**2)
STRIPS = np.array(value('tracks', 'contact_strip_offsets_m'))
TRAVEL = value('tracks', 'suspension_travel_m')
G = 9.81
LOOSE_SPRING, COMPACT_SPRING = value('soil', 'column_stiffness_n_per_m')
SUPPORT_SHARE = value('excavation', 'kickback_support_fraction')
TRACK_GAUGE = 2 * HALF_GAUGE
UNDERSIDE_PLATES = value('footprint', 'underside_plates')
HOPPER_FLOOR = value('footprint', 'hopper_underside')
HOPPER_FLOOR_HEIGHT = value('footprint', 'hopper_underside_height_m')
HOPPER_FLOOR_REACH = value('footprint', 'hopper_underside_reach_m')
HOPPER_FLOOR_MAX_LIFT = value('footprint', 'hopper_underside_max_lift_rad')
GUARD = value('footprint', 'cutter_guard')
GUARD_HEIGHT = value('footprint', 'cutter_guard_height_m')
GUARD_SLOPE = value('footprint', 'cutter_guard_slope')
TIP_RADIUS = value('excavation', 'impact_radius_m')
TIP_WIDTH = value('cutter', 'drum_half_width_m')
TEETH_EXTENT = value('footprint', 'teeth_extent_m')
TEETH_CENTER_X = value('cutter', 'teeth_center_x_m')
TEETH_HALF_WIDTH = value('cutter', 'teeth_half_width_m')
TEETH_CURVATURE = value('cutter', 'teeth_curvature_per_m')
TEETH_CLEARANCE = value('cutter', 'teeth_clearance_m')
PIVOT_X = value('hopper', 'pivot_xyz_m')[0]
GYRATION = value('body', 'radii_of_gyration_m')
PAYLOAD_LEVER = value('body', 'payload_lever_m')
TRANSFER_HEIGHT = value('body', 'load_transfer_height_m')
BUMP_STOP_GAP = value('body', 'bump_stop_gap_m')
BUMP_STOP_STIFFNESS = value('body', 'bump_stop_stiffness_n_per_m')
REBOUND_LIMIT = value('body', 'rebound_limit_m')
CARRY_ANGLE = value('hopper', 'carry_angle_rad')
# Physical constants, with units and sources, are in parameters.json.
EMPTY_MASS_KG = value('vehicle', 'empty_mass_kg')
# Effective drive sprocket, distinct from the support rollers' ROLLER_RADIUS.
DRIVE_RADIUS_M = value('vehicle', 'drive_radius_m')
MOTOR_REVS_PER_DRIVE_REV = value('vehicle', 'motor_revs_per_drive_rev')
METRES_PER_MOTOR_REV = 2 * np.pi * DRIVE_RADIUS_M / MOTOR_REVS_PER_DRIVE_REV
STRAIGHT_EFFICIENCY = value('vehicle', 'straight_efficiency')
STRAIGHT_SURFACE_LOOSE_LOSS = value('vehicle', 'straight_surface_loose_loss')
STRAIGHT_DEEP_LOOSE_LOSS = value('vehicle', 'straight_deep_loose_loss')
BANK_ONSET, BANK_LOSS, CLIMB_ONSET, CLIMB_LOSS = value('vehicle', 'climbing_loss')
FULL_TRACTION_LOAD_FRACTION = value('vehicle', 'full_traction_load_fraction')
TURN_GRIP = value('vehicle', 'turn_grip')
TURN_SURFACE_LOOSE_LOSS = value('vehicle', 'turn_surface_loose_loss')
TURN_WORN_LOSS = value('vehicle', 'turn_worn_loss')
ARC_RELIEF = value('vehicle', 'arc_relief')
SIDE_SLOPE_TURN = value('vehicle', 'side_slope_turn')
WORN_RESISTANCE = value('vehicle', 'worn_resistance')
TURN_TILT_LOSS = value('vehicle', 'turn_tilt_loss')
TRACK_MOBILITY = value('vehicle', 'track_mobility')
TRACK_MOBILITY_SOFT_SOIL_LOSS = value('vehicle', 'track_mobility_soft_soil_loss')
SUPPORT_COMPACT_STIFFNESS = value('contact', 'support_compact_stiffness_n_per_m')
SUPPORT_LOOSE_STIFFNESS = value('contact', 'support_loose_stiffness_n_per_m')
SUPPORT_DAMPING_RATIO = value('contact', 'support_damping_ratio')
CONTACT_MODEL = value('rocks', 'contact_model')
if CONTACT_MODEL not in ('push', 'climb', 'block'):
    raise ValueError(f'rocks.contact_model must be push, climb or block, not {CONTACT_MODEL}')
CLIMB_ROCKS = CONTACT_MODEL in ('climb', 'push')
PUSH_ROCKS = CONTACT_MODEL == 'push'
ROCK_STIFFNESS = value('rocks', 'contact_stiffness_n_per_m')
ROCK_DAMPING_S = value('rocks', 'contact_damping_s')
SLIDING_FRICTION = value('rocks', 'sliding_friction')
SCOOP_GRIP = value('rocks', 'scoop_grip')
# Half the baseline of the slope a rock contact meets along the body's axes.
SLOPE_STEP_M = 0.01
# Half-width in cells of the patch searched for rock contacts: the CAD
# envelope reaches 1.4 m ahead of the body origin.
ROCK_REACH_CELLS = 142
# Mean distance of a belt's shoes from the point it turns about. Belts that slide keep a little
# grip in every direction, on soil that is never even: at most these shares go sideways and ahead.
SCRAPE_LEVER = CONTACT_HALF_LENGTH / 2
FULL_SLIDE, FULL_SLIP = 0.9, 0.97
BELLY_DRAG = value('soil', 'belly_drag')
BELLY_SLOWDOWN = value('soil', 'belly_slowdown')
ROLLING_TRIM_DEG, ROLLING_TRIM_LENGTH = value('soil', 'rolling_trim')
# Rankine's passive pressure of compact soil, and the speed (m/s) by which a
# part dragged through it shears it instead of pressing on it.
PASSIVE = np.tan(np.pi / 4 + np.radians(value('rocks', 'soil_friction_angle_deg')) / 2) ** 2
SHEARING_SPEED = 0.03
# The belt wraps an end roller at each end: its lower edge rises along the
# roller to the axle height at the tip.
FRONT_ROLLER_X = BELT_FRONT_X - ROLLER_RADIUS
REAR_ROLLER_X = BELT_REAR_X + ROLLER_RADIUS
# Rock top heights below this mean no rock (Arena.rock_top).
NO_ROCK = -1.0


def standing_height(a, coords):
    """The surface the belts stand on at grid coordinates (rows, cols): the
    soil, or a rock's top where it is higher."""
    soil = map_coordinates(a.z, coords, order=1, mode='nearest')
    if not CLIMB_ROCKS:
        return soil
    return np.maximum(soil, map_coordinates(a.rock_top, coords, order=1, mode='nearest'))


def on_rock(a, coords):
    """Where a rock's top is above the soil at grid coordinates (rows, cols)."""
    if not CLIMB_ROCKS:
        return np.zeros(np.shape(coords[0]), bool)
    soil = map_coordinates(a.z, coords, order=1, mode='nearest')
    return map_coordinates(a.rock_top, coords, order=1, mode='nearest') > soil


def support(a):
    """Roll a circular contact profile over three strips across each belt."""
    x, y, yaw = a.pose
    c, s = np.cos(yaw), np.sin(yaw)
    u = U[..., None, None] + OFFSET
    v = V[..., None, None] + STRIPS[:, None]
    coords = [(y + s * u + c * v) * 100, (x + c * u - s * v) * 100]
    # The stations stand on the soil. Rock under a belt is met by
    # rock_contacts, so its load never presses the soil (Arena's track press).
    height = map_coordinates(a.z, coords, order=1, mode='nearest')
    # A high edge carries some of the shoe even when the other edge is free.
    strips = (height - ARC).max(axis=-1)
    z = 0.65 * strips.mean(axis=-1) + 0.35 * strips.max(axis=-1)
    stations = [(y + s * U + c * V) * 100, (x + c * U - s * V) * 100]
    loose = map_coordinates(a.loose, stations, order=1, mode='nearest')
    # Rock is firm: no loose layer where a belt stands on one.
    loose = np.where(on_rock(a, stations), 0.0, loose)
    return z, np.clip(loose / 0.15, 0, 1)


def tip_shift(angle):
    """Travel of the lower pulley from the calibrated carry pose."""
    dc = np.cos(angle) - np.cos(CARRY_ANGLE)
    ds = np.sin(angle) - np.sin(CARRY_ANGLE)
    return TIP_X * dc + TIP_Z * ds, TIP_Z * dc - TIP_X * ds


LIBRARY = native.load()
LIBRARY.lowerEnvelope.argtypes = [
    ct.c_size_t,
    *([ct.c_void_p] * 3),
    ct.c_size_t,
    *([ct.c_void_p] * 5),
    ct.c_bool,
]
LIBRARY.lowerEnvelope.restype = None
FIXED_PLATES = np.asarray(UNDERSIDE_PLATES, dtype=np.float64).reshape(-1, 5)


@lru_cache(maxsize=16)
def moving_plates(angle, cutting):
    """The parts of the underside that move with the ladder, as
    native/chassis.cpp takes them."""
    shift, rise = tip_shift(angle)
    # Each row starts with longitudinal and lateral bounds. Keep both
    # longitudinal offsets separate to preserve rounding at the guard.
    lo, hi, inner, outer = HOPPER_FLOOR
    hopper = (ct.c_double * 7)(lo, hi, inner, outer, HOPPER_FLOOR_HEIGHT, PIVOT_X, np.tan(angle))
    lo, hi, inner, outer = GUARD
    guard = (ct.c_double * 9)(
        lo + shift, hi + shift, inner, outer, GUARD_HEIGHT, GUARD_SLOPE, shift, lo, rise
    )
    teeth = None
    circular = angle > CARRY_ANGLE
    if not cutting:
        # A parked cutter displaces soil. Moving scoops own the cut.
        if circular:
            center = PIVOT_X + TIP_X * np.cos(angle) + TIP_Z * np.sin(angle)
            height = TIP_HEIGHT + TIP_Z * np.cos(angle) - TIP_X * np.sin(angle)
            teeth = (ct.c_double * 8)(
                center - TIP_RADIUS,
                center + TIP_RADIUS,
                0,
                TIP_WIDTH,
                height + TIP_RADIUS,
                center,
                0,
                TIP_RADIUS**2,
            )
        else:
            teeth = (ct.c_double * 8)(
                TEETH_EXTENT[0] + shift,
                TEETH_EXTENT[1] + shift,
                0,
                TEETH_HALF_WIDTH,
                TEETH_CLEARANCE + rise,
                shift,
                TEETH_CENTER_X,
                TEETH_CURVATURE,
            )
    faces = [*FIXED_PLATES, hopper, guard]
    if teeth is not None:
        faces.append(teeth)
    bounds = (ct.c_double * 4)(
        min(f[0] for f in faces), max(f[1] for f in faces), 0.0, max(f[3] for f in faces)
    )
    return bounds, hopper, guard, teeth, bool(circular)


def underside(u, v, cut, angle=None):
    """Lower envelope in metres, approximated from LANCE link clearances."""
    if angle is None:
        lift = np.clip((cut + TEETH_CLEARANCE) / HOPPER_FLOOR_REACH, 0.0, HOPPER_FLOOR_MAX_LIFT)
        angle = CARRY_ANGLE + (lift if cut else 0.0)
    if u.shape != v.shape:
        u, v = np.broadcast_arrays(u, v)
    along = np.ascontiguousarray(u, dtype=float)
    across = np.ascontiguousarray(v, dtype=float)
    result = np.empty(u.shape, dtype=float)
    LIBRARY.lowerEnvelope(
        result.size,
        along.ctypes.data,
        across.ctypes.data,
        result.ctypes.data,
        len(FIXED_PLATES),
        FIXED_PLATES.ctypes.data,
        *moving_plates(angle, bool(cut)),
    )
    return result


def belts_reach(u, v):
    on_belt = (np.abs(np.abs(v) - HALF_GAUGE) < BELT_HALF_WIDTH) & (u >= BELT_REAR_X)
    return on_belt & (u <= BELT_FRONT_X)


def belt_envelope(u, v):
    """Height of the belts' lower edge above the ground plane (inf off the
    belts): flat between the end rollers, then rising along each roller to
    its axle at the belt's tip."""
    on_belt = belts_reach(u, v)
    beyond = np.maximum(u - FRONT_ROLLER_X, 0) + np.maximum(REAR_ROLLER_X - u, 0)
    arc = ROLLER_RADIUS - np.sqrt(np.maximum(0.0, ROLLER_RADIUS**2 - beyond**2))
    return np.where(on_belt, arc, np.inf)


def lower_envelope(u, v, cut, angle=None):
    """The robot's lowest point above the ground plane at body coordinates
    (u, v): the belts and the underside, including the lowered cutter."""
    return np.minimum(underside(u, v, cut, angle), belt_envelope(u, v))


def robot_envelope(a, u, v):
    """The lower envelope rocks meet at body coordinates (u, v): the robot's
    CAD (robot/envelope.py) at the hinged body's angle, with the belts' lower
    edge, or the procedural one (lower_envelope) for a robot without CAD."""
    if not envelope.available():
        return lower_envelope(u, v, a.cut_depth, a.rig.angle)
    return np.minimum(belt_envelope(u, v), envelope.envelope(u, v, a.rig.angle))


def rock_contacts(a, q):
    """Rock cells under the robot's lower envelope: the belts, the underside,
    the cutter and anything else the envelope has. Returns the cells, their
    lever arms [1, u, v], the rock top above the envelope, the support station
    each belt cell loads (-1 off the belts) and the slope of the rock against
    the envelope along the body's x and y axes (2 x n): a contact's normal
    leans back by it, so it pushes the robot by -force * slope."""
    x, y, yaw = a.pose
    c, s = np.cos(yaw), np.sin(yaw)
    i, j = round(100 * x), round(100 * y)
    rows = slice(max(0, j - ROCK_REACH_CELLS), j + ROCK_REACH_CELLS + 1)
    cols = slice(max(0, i - ROCK_REACH_CELLS), i + ROCK_REACH_CELLS + 1)
    top = a.rock_top[rows, cols]
    r, k = fields.true_cells(top > NO_ROCK)
    dx = (k + cols.start) * 0.01 - x
    dy = (r + rows.start) * 0.01 - y
    u, v = c * dx + s * dy, c * dy - s * dx
    if envelope.available():
        height = top[r, k] - (q[0] + q[1] * u + q[2] * v - 0.025)
        near = (height > 0) & belts_reach(u, v)
        near |= envelope.may_reach(u, v, height + 1e-9, a.rig.angle)
        r, k, u, v = r[near], k[near], u[near], v[near]
    floor = top[r, k] - robot_envelope(a, u, v)
    keep = floor > q[0] + q[1] * u + q[2] * v - 0.025
    cells = (r[keep] + rows.start, k[keep] + cols.start)
    arms = np.array([np.ones(keep.sum()), u[keep], v[keep]])
    on_belt = np.isfinite(belt_envelope(arms[1], arms[2]))
    # Station index on U's (side, station) grid: side 0 is the left belt.
    side = (arms[2] < 0).astype(int)
    nearest = np.abs(arms[1][:, None] - AXLES).argmin(axis=1)
    station = np.where(on_belt, side * len(AXLES) + nearest, -1)
    return cells, arms, floor[keep], station, contact_slope(a, cells, arms)


def contact_slope(a, cells, arms):
    """Rise per metre along the body's x and y axes of the ground (soil or
    rock) relative to the robot's lower envelope, at each contact cell."""
    if not len(cells[0]):
        return np.zeros((2, 0))
    c, s = np.cos(a.pose[2]), np.sin(a.pose[2])
    rows, cols = cells
    step = SLOPE_STEP_M * 100  # in cells
    u, v = arms[1], arms[2]
    here = robot_envelope(a, u, v)
    slopes = []
    for du, dv in ((1, 0), (0, 1)):
        # Body axis (du, dv) in grid (row, col) offsets.
        drow, dcol = s * du + c * dv, c * du - s * dv
        ahead = standing_height(a, [rows + drow * step, cols + dcol * step])
        behind = standing_height(a, [rows - drow * step, cols - dcol * step])
        front = robot_envelope(a, u + du * SLOPE_STEP_M, v + dv * SLOPE_STEP_M)
        back = robot_envelope(a, u - du * SLOPE_STEP_M, v - dv * SLOPE_STEP_M)
        # Off the edge of a part the envelope is open: take it as level there.
        front = np.where(np.isfinite(front), front, here)
        back = np.where(np.isfinite(back), back, here)
        slopes.append((ahead - behind - (front - back)) / (2 * SLOPE_STEP_M))
    return np.array(slopes)


def rock_forces(a, cells, arms, normal, slope, on_belt, speed):
    """What each rock's contacts do, from the normal force (N) on each cell:
    per rock index, its load, the push-back against driving forward and in
    reverse and against turning left and right (N, and N m for turns), the
    horizontal force on the rock in the world frame and the load-weighted
    contact point in body coordinates. Parts sliding on the rock drag it the
    way the robot moves (speed, m/s, along the body's x axis). Scoops that run
    over it drag it their way instead, forward unless the chain is reversed,
    with the force `scoops`, and push the robot back as hard."""
    out = {}
    if not len(normal) or not normal.any():
        return out
    ids = a.rock_id[cells]
    c, s = np.cos(a.pose[2]), np.sin(a.pose[2])
    for k in np.unique(ids[normal > 0]):
        m = (ids == k) & (normal > 0)
        force, (g_u, g_v), u, v = normal[m], slope[:, m], arms[1, m], arms[2, m]
        load = float(force.sum())
        lean = float(force @ g_u)
        twist = float(force @ (u * g_v - v * g_u))
        running = a.ladder.at_nose(u, v) & bool(a.rig.chain_speed)
        scoops = SCOOP_GRIP * float(force @ (running & ~on_belt[m]))
        haul = np.sign(a.rig.chain_speed) * scoops
        sliding = force * ~(on_belt[m] | running)
        drag = SLIDING_FRICTION * float(sliding.sum())
        spin = SLIDING_FRICTION * float(sliding @ np.hypot(u, v))
        push_u, push_v = lean + drag * np.sign(speed) + haul, float(force @ g_v)
        out[int(k)] = dict(
            load=load,
            forward=max(0.0, lean + drag + haul),
            reverse=max(0.0, drag - lean - haul),
            left=max(0.0, twist + spin),
            right=max(0.0, spin - twist),
            push=np.array([c * push_u - s * push_v, s * push_u + c * push_v]),
            point=np.array([force @ u, force @ v]) / load,
            scoops=scoops,
        )
    return out


def body_contacts(a, q):
    """Candidate columns under the rotated assembly, including off-axis ridges."""
    i, j = round(100 * a.pose[0]), round(100 * a.pose[1])
    rows = slice(max(0, j - 73), j + 74)
    cols = slice(max(0, i - 73), i + 74)
    patch = rows, cols
    u, v = a.nearby.coordinates(a, patch)
    floor = a.z[patch] - a.nearby.underside(a, patch)
    r, k = fields.true_cells((floor > q[0] + q[1] * u + q[2] * v - 0.025) & ~a.fixed[patch])
    cells = (r + rows.start, k + cols.start)
    arms = np.array([np.ones(len(r)), u[r, k], v[r, k]])
    return cells, arms, floor[r, k]


def dragged_support(a, speed, turn):
    """Largest force (N) the soil can push up on the stopped cutter. Pressed
    straight down it carries the robot; dragged, it shears the soil it pushes,
    which pushes back no harder than its passive pressure."""
    moving = min(1.0, (abs(speed) + abs(turn * a.ladder.center_m)) / SHEARING_SPEED)
    if not a.cut_depth or a.active_cut or not moving:
        return np.inf
    depth = a.cut_depth
    pressure = 0.5 * COMPACT_DENSITY * G * depth**2 * PASSIVE
    pressure += 2 * packing.COHESION * np.sqrt(PASSIVE) * depth
    return pressure * 2 * TIP_WIDTH / moving


def displace(a, cells, arms, depth, speed, turn, dt):
    """Push a wedge of soil along each contact's sliding velocity."""
    active = depth > 0
    if not active.any():
        return
    j, i = (index[active] for index in cells)
    depth = depth[active]
    u, v = arms[1:, active]
    loose = a.loose[j, i]
    pressure = depth * 5e5
    a.peak[j, i] = np.maximum(pressure, a.peak[j, i])
    forward, lateral = speed - turn * v, turn * u
    slip = np.hypot(forward, lateral)
    if not slip.any():
        return
    c, s = np.cos(a.pose[2]), np.sin(a.pose[2])
    scale = (0.025 + np.minimum(0.045, depth)) / np.maximum(slip, 1e-9)
    xx = i + np.rint(100 * scale * (c * forward - s * lateral)).astype(int)
    yy = j + np.rint(100 * scale * (s * forward + c * lateral)).astype(int)
    ok = (xx >= 0) & (xx < a.z.shape[1]) & (yy >= 0) & (yy < a.z.shape[0])
    ok[ok] &= ~a.fixed[yy[ok], xx[ok]]
    # Leave material in place if it cannot escape against a rigid obstacle.
    loose = a.loose[j, i]
    travel = slip * dt
    swept = np.minimum(depth, travel * (0.35 + 0.65 * np.minimum(1, loose / 0.025)))
    swept = np.minimum(swept, np.maximum(0, a.z[j, i] + 0.45)) * ok
    top = packing.removed(loose, swept, a.z[j, i] + 0.45)
    a.z[j, i] -= swept
    a.loose[j, i] -= top
    a.peak[j[swept > 0.001], i[swept > 0.001]] = 0
    dest = yy[ok], xx[ok]
    work = pressure[ok] * travel[ok] / (2 * packing.MIX)
    fill, mobile, broken, recut = packing.transfer(
        a.damage,
        a.returned,
        (j[ok], i[ok]),
        swept[ok],
        top[ok],
        work,
        a.z[j[ok], i[ok]] + 0.45 - (1 - packing.RATIO) * a.loose[j[ok], i[ok]],
    )
    fields.add_at(
        [a.damage, a.returned, a.deposits['hull'], a.z, a.loose],
        *dest,
        [broken, recut, fill, fill, mobile],
    )
    a.peak[yy[ok][fill > 0.0005], xx[ok][fill > 0.0005]] = 0


def worn(a, forces):
    """Share of the bonds in the top of the soil that are broken, load-weighted over each belt."""
    x, y, yaw = a.pose
    c, s = np.cos(yaw), np.sin(yaw)
    stations = [(y + s * U + c * V) * 100, (x + c * U - s * V) * 100]
    broken = map_coordinates(a.damage, stations, order=1, mode='nearest') / packing.WORN
    broken = np.where(on_rock(a, stations), 0.0, np.clip(broken, 0, 1))
    return np.average(broken, axis=1, weights=forces + 1e-6)


def slide_in_turn(yaw, turning, extra_n, carried):
    """Yaw rate (rad/s) and forward speed lost (m/s) of a robot whose belts scrape sideways.

    yaw is what is left on level ground of the turn that the belts make, turning (rad/s); extra_n
    is the force ahead that the belts need on top of it, uphill for one; carried is the load of the
    left and the right belt (N). A belt that slides rubs against the way it slides, so scraping
    sideways leaves little grip for pushing ahead: s / sqrt(1 + s^2) of it, where s is its slip
    over its sideways speed. The belt that drives the turn has the least to spare and slips first.
    That costs way and turn at once.
    """
    kept = yaw / turning
    if not 0 < kept < 1 or carried.min() <= 0:
        return yaw, 0.0
    slip = (1 - kept) * HALF_GAUGE / (kept * SCRAPE_LEVER)
    force = min(slip / np.hypot(1, slip), FULL_SLIDE)
    slip = force / np.sqrt(1 - force**2)
    # Share of its grip that each belt needs, ahead +, and its slip.
    share = np.array([-1, 1]) * np.sign(turning) * force * carried.mean()
    share = np.clip((share + extra_n / 2 / TRACK_PULL) / carried, -FULL_SLIP, FULL_SLIP)
    slips = share / np.sqrt(1 - share**2)
    apart = np.sign(turning) * (slips[1] - slips[0])
    yaw *= (HALF_GAUGE + SCRAPE_LEVER * slip) / (HALF_GAUGE + SCRAPE_LEVER * apart / 2)
    return yaw, abs(yaw) * SCRAPE_LEVER * slips.mean()


def shear_state(loose, forces):
    """Load-weight shallow and deep loose cover separately on each belt.

    loose is normalized by 15 cm. Belts that pack it down stand on firmer ground.
    """
    weights = forces + 1e-6
    weak = np.clip((0.15 * loose - 0.045) / 0.033, 0.0, 1.0)
    deep = np.average(weak * weak * (3 - 2 * weak), axis=1, weights=weights)
    # The cleats bite firm ground only through thin cover.
    cover = np.clip(0.15 * loose / 0.035, 0.0, 1.0)
    surface = np.average(cover, axis=1, weights=weights)
    return surface, deep


class Chassis:
    def __init__(self, a):
        self.speed = self.turn = self.accel = self.vertical_accel = 0.0
        self.ground, self.loose = support(a)
        self.q = np.linalg.lstsq(ARMS.T, self.ground.ravel(), rcond=None)[0]
        self.rate = np.zeros(3)
        # Slope of the robot from its rollers' own ruts, nose up positive.
        self.trim = 0.0
        self.body_load = self.contact_u = self.cutter_load = 0.0
        # Belly load times its distance from the turning centre (N m).
        self.body_arm = self.turn_resistance = 0.0
        self.weakness = 0.0
        self.forces = np.zeros_like(U)
        # Load the belts put on rock, by support station: kept out of forces,
        # which the soil carries.
        self.rock_belt = np.zeros_like(U)
        self.rock_resistance = (0.0, 0.0)
        self.rock_turn_resistance = (0.0, 0.0)
        self.rock_effects = {}
        # Force (N) the last tick took to shove rocks out of the robot's way.
        self.face_resistance = 0.0
        self.advance(a, 0.4, settle=True)
        self.rate[:] = 0
        self.vertical_accel = 0.0

    def drive(self, a, left, right, dt):
        """Reduce progress when climbing a bank or when a belt loses support."""
        command = (left + right) * 0.5
        direction = 1 if command >= 0 else -1
        leading = self.ground[:, ::direction]
        # Detect a bank while only the leading portion of the belt is climbing.
        rise = np.maximum(0.0, (leading[:, -1] - leading[:, -3]) / 0.2)
        grade = max(0.0, direction * self.q[1])
        carried = self.forces + self.rock_belt
        contact = (carried > 3).mean(axis=1)
        # Ordinary pitching during a pass caused very little longitudinal
        # slip at KSC. Keep the penalty for an actual steep leading edge.
        bank = BANK_LOSS * np.maximum(0.0, rise - BANK_ONSET)
        climb = CLIMB_LOSS * max(0.0, grade - CLIMB_ONSET)
        traction = 1 / (1 + bank + climb + 0.8 * np.maximum(0.0, 0.55 - contact))
        surface, deep = shear_state(self.loose, carried)
        self.weakness = float(np.average(deep, weights=carried.sum(axis=1) + 1e-6))
        # A packed lane supports more drawbar pull. Shallow loose material
        # mostly changes steering, with little straight slip even during mining.
        progress = (
            command
            * (
                STRAIGHT_EFFICIENCY
                - STRAIGHT_SURFACE_LOOSE_LOSS * surface
                - STRAIGHT_DEEP_LOOSE_LOSS * deep
            )
            * traction
        )
        # A hanging track cannot propel the chassis. Full traction recovers
        # at a quarter of the normal static weight on each belt.
        support_fraction = np.clip(
            carried.sum(axis=1) / (FULL_TRACTION_LOAD_FRACTION * (EMPTY_MASS_KG + a.hopper) * G),
            0,
            1,
        )
        progress *= support_fraction
        desired = progress.mean()
        pull = TRACK_PULL * float(carried.sum())
        # A bank against the hull and the cutter hold the robot back.
        digging = desired > 0 and a.cut_depth
        drag = bank_push(a, direction) if desired else 0.0
        if digging:
            drag += a.ladder.load.forward_n
        if drag:
            # Invert the shear law at the mean shoe travel to estimate the
            # additional slip needed to carry it: little, up to a stall.
            capacity = (
                pull
                if a.shear.capacity is None
                else (a.shear.capacity + TRACK_PULL * self.rock_belt.sum())
            )
            demand = drag / max(capacity, 1e-9)
            if demand >= 1:
                desired = 0.0
            else:
                desired *= max(0.0, 1.0 + SHEAR_LENGTH / CONTACT_HALF_LENGTH * np.log1p(-demand))
        if digging and a.ladder.load.stalled:
            desired = 0.0
        if CLIMB_ROCKS:
            # Rock pushing back stalls the robot once the belts can't out-pull it.
            resistance = self.rock_resistance[0 if direction > 0 else 1]
            resistance += self.face_resistance
            if resistance:
                desired *= max(0.0, 1.0 - resistance / max(pull, 1e-9))
        broken = worn(a, carried)
        grip = TURN_GRIP - TURN_SURFACE_LOOSE_LOSS * surface - TURN_WORN_LOSS * broken
        grip = np.maximum(0, grip * (1 - TURN_TILT_LOSS * float(np.hypot(self.q[1], self.q[2]))))
        # The wider the arc, the less the belts scrape sideways for each metre they roll.
        radius = abs(command) / max(abs(right - left), 1e-9)  # in gauges
        grip = 1 - (1 - grip) / (1 + ARC_RELIEF * radius)
        yaw = (right - left) * (grip * support_fraction).mean() / TRACK_GAUGE
        yaw *= self.turn_margin(a, right - left, pull)
        if yaw:
            # Up a slope and through worked soil the belts have to push as well as turn.
            rolling = WORN_RESISTANCE * broken.mean() * np.tanh(command / 0.03)
            extra = (EMPTY_MASS_KG + a.hopper) * G * (float(self.q[1]) + rolling) + direction * drag
            turning = (right - left) / TRACK_GAUGE
            yaw, lost = slide_in_turn(yaw, turning, extra, carried.sum(axis=1))
            desired -= lost
        # In free spin the same loosened grains recirculate. Only part of
        # the belt travel entrains new material at the edge of the rut.
        a.track_mobility = TRACK_MOBILITY * (1 - TRACK_MOBILITY_SOFT_SOIL_LOSS * self.weakness)
        yaw += (progress[1] - progress[0]) * 0.4 / TRACK_GAUGE
        yaw += self.side_slope_turn(a.hopper)
        if CLIMB_ROCKS and yaw:
            # Rock against the side of a belt or the hull resists the skid
            # turn, as it resists driving: the belts' pull acts at half gauge.
            resistance = self.rock_turn_resistance[0 if yaw > 0 else 1]
            if resistance:
                yaw *= max(0.0, 1.0 - resistance / max(pull * HALF_GAUGE, 1e-9))
        # Weight carried by the hull unloads the driven belts. Retreat has
        # less resistance than pushing the leading lip farther into a bank.
        fraction = np.clip(self.body_load / ((EMPTY_MASS_KG + a.hopper) * G), 0.0, 1.0)
        desired *= 1 - fraction * BELLY_SLOWDOWN[0 if direction * self.contact_u >= 0 else 1]
        # The robot follows its belts as hard as they grip: at KSC within a centimetre, while
        # they sped up at 3 to 4 m/s2.
        old = self.speed
        limit = TRACK_PULL * G * min(1.0, float(carried.sum()) / ((EMPTY_MASS_KG + a.hopper) * G))
        self.speed += np.clip(desired - old, -limit * dt, limit * dt)
        self.turn += np.clip(yaw - self.turn, -3.8 * dt, 3.8 * dt)
        self.accel = (self.speed - old) / dt
        return self.speed, self.turn

    def turn_center(self):
        """Where the robot turns about, ahead of its middle (m): where as much of the load on the
        belts stands ahead as behind. On a slope that moves half as far again as the weight."""
        moved = -1.5 * TRANSFER_HEIGHT * float(self.q[1])
        return TURN_CENTER_X + float(np.clip(moved, -SCRAPE_LEVER, SCRAPE_LEVER))

    def side_slope_turn(self, load_kg):
        """Yaw rate (rad/s) from driving along a side slope. The slope pulls at the weight. Belts
        hold sideways the better the longer a shoe has been down, so towards the end that trails, by
        a sixth of their length. The robot turns by the lever between the two: hardly when a loaded
        one drives ahead, and with its rear downhill when it backs up."""
        weight = -PAYLOAD_LEVER * load_kg / (EMPTY_MASS_KG + load_kg)
        weight -= TRANSFER_HEIGHT * float(self.q[1])
        grip = -np.sign(self.speed) * CONTACT_HALF_LENGTH / 3
        return SIDE_SLOPE_TURN * abs(self.speed) * float(self.q[2]) * (grip - weight)

    def turn_margin(self, a, turning, pull):
        """Share of a free turn left by the soil against the belts' sides and by
        the belly dragging. Both work against what the belts can pull beyond
        scrubbing their own footprints around."""
        if not turning:
            return 1.0
        spare = pull * max(HALF_GAUGE - CONTACT_HALF_LENGTH / 2, 0.2 * HALF_GAUGE)
        self.turn_resistance = side_moment(a, turning) + BELLY_DRAG * self.body_arm
        return max(0.0, 1.0 - self.turn_resistance / max(spare, 1e-9))

    def rock_resistance_sum(self, a, keys):
        """The rocks' push-back in two opposite directions, each at most what
        it takes to shove that rock (rocks.contact_model = push)."""
        totals = [0.0, 0.0]
        for index, effect in self.rock_effects.items():
            give = (
                rocks.push_resistance(a, index, effect)
                if PUSH_ROCKS and keys[0] == 'forward'
                else None
            )
            for slot, key in enumerate(keys):
                totals[slot] += effect[key] if give is None else min(effect[key], give)
        return tuple(totals)

    def roll(self, dt):
        """Each roller presses the ground a little deeper, so the end of the
        belts that leads stands higher than the end that follows, whichever way
        the robot goes. It keeps that pitch when it stops and turns it flat in
        a pivot. The contacts settle without it: only the attitude has it."""
        travel = (abs(self.speed) + abs(self.turn) * HALF_GAUGE) * dt
        if travel:
            straight = self.speed * dt / travel
            target = straight * np.tan(np.radians(ROLLING_TRIM_DEG))
            self.trim += (target - self.trim) * -np.expm1(-travel / ROLLING_TRIM_LENGTH)

    def lead(self):
        """The trim as height, pitch and roll slope: the end that follows stands
        on the ground and the other above it."""
        return np.array([abs(self.trim) * AXLES[-1], self.trim, 0.0])

    def advance(self, a, dt, settle=False):
        """Integrate heave, pitch and roll with unilateral, damped ground reactions."""
        ground, loose = support(a)
        mass = EMPTY_MASS_KG + a.hopper + a.ladder.buckets.sum()
        # Effective vertical stiffness includes the compliance of the soil.
        stiffness = (
            SUPPORT_COMPACT_STIFFNESS * (1 - loose) + SUPPORT_LOOSE_STIFFNESS * loose
        ).ravel()
        damping = SUPPORT_DAMPING_RATIO * np.sqrt(stiffness * mass / U.size)
        inertia = mass * np.array([1.0, GYRATION[0] ** 2, GYRATION[1] ** 2])
        n = max(1, int(np.ceil(dt / 0.005)))
        step = dt / n
        start = self.ground.ravel()
        delta = ground.ravel() - start
        # A short longitudinal lever for the hopper and load transfer from acceleration.
        external = np.array(
            [
                -mass * G,
                PAYLOAD_LEVER * a.hopper * G - TRANSFER_HEIGHT * mass * self.accel,
                TRANSFER_HEIGHT * mass * self.speed * self.turn,
            ]
        )
        # Only the reaction supported by the front of the machine can
        # lift it. A stalled motor's *demand* is not an applied force.
        # Release immediately on separation instead of storing an impulse.
        tip_speed = self.rate[0] + a.ladder.center_m * self.rate[1]
        track_support = min(mass * G, self.forces.sum())
        available = (
            SUPPORT_SHARE
            * track_support
            * max(0.0, 1.0 - max(0.0, tip_speed) / (LIFT_RATE * max(a.ladder.center_m, 0.01)))
        )
        reaction_target = min(a.ladder.load.upward_n, available) if a.active_cut else 0.0
        self.cutter_load = min(
            reaction_target,
            self.cutter_load + (reaction_target - self.cutter_load) * (1 - np.exp(-dt / 0.28)),
        )
        external[:2] += self.cutter_load * np.array([1.0, a.ladder.center_m])
        # Balance the static payload and its rearward moment. Otherwise the
        # same suspension deflection is plowed away again on every idle tick.
        preload = mass * G / U.size - PAYLOAD_LEVER * a.hopper * G * ARMS[1] / np.sum(U**2)
        previous_rate = self.rate[0]
        loads = np.zeros(U.size)
        # The hull meets the soil at the attitude the soil is cleared for.
        cells, arms, floor = body_contacts(a, self.q + self.lead())
        floor = floor - self.lead() @ arms
        # Column stiffness in N/m per square centimetre. Loose fill yields first.
        spring = COMPACT_SPRING - (COMPACT_SPRING - LOOSE_SPRING) * np.clip(
            a.loose[cells] / 0.06, 0.0, 1.0
        )
        nose = (abs(arms[1] - a.ladder.center_m) < TIP_RADIUS) & (abs(arms[2]) < TIP_WIDTH)
        carried_by_nose = dragged_support(a, self.speed, self.turn)
        reaction = np.zeros(3)
        body_arm, reach = 0.0, np.hypot(arms[1], arms[2])
        rock_cells, rock_arms, rock_floor, rock_station, rock_slope = (
            rock_contacts(a, self.q)
            if CLIMB_ROCKS
            else ((), np.zeros((3, 0)), np.zeros(0), np.zeros(0, int), np.zeros(0))
        )
        rock_reaction = np.zeros(3)
        on_belt = rock_station >= 0
        rock_normal = np.zeros(len(rock_floor))
        rock_belt = np.zeros(U.size)
        # A contact pushes along the rock's normal. Its vertical part, which
        # lifts the robot, falls as 1 / (1 + slope^2) for the same vertical
        # overlap: a steep flank barely lifts and mostly pushes back, so the
        # robot can't ski up the side of a tall rock.
        rock_lift = 1.0 / (1.0 + (rock_slope**2).sum(axis=0))
        for j in range(n):
            gap = start + delta * ((j + 1) / n) - self.q @ ARMS
            compression = preload / stiffness + gap
            normal = stiffness * compression + damping * (delta / dt - self.rate @ ARMS)
            # Progressive bump stops, with no tensile reaction across an open gap.
            # As a span runs out of droop, belt tension transfers load
            # to the rollers still bearing on firm ground on that side.
            droop = -gap.reshape(U.shape).min(axis=1, keepdims=True)
            taut = np.clip((droop - TRAVEL) / TRAVEL, 0, 1)
            stop = BUMP_STOP_GAP * (1 - taut * (1 - loose))
            normal += BUMP_STOP_STIFFNESS * np.maximum(0.0, gap - stop.ravel())
            normal = np.where((gap > -TRAVEL) & (compression > 0), np.maximum(normal, 0.0), 0.0)
            body = np.zeros(3)
            if floor.size:
                penetration = floor - self.q @ arms
                force = spring * (penetration - 0.032 * (self.rate @ arms))
                force = np.where(penetration > 0, np.clip(force, 0.0, 5.0), 0.0)
                on_nose = force[nose].sum()
                if on_nose > carried_by_nose:
                    force[nose] *= carried_by_nose / on_nose
                body = arms @ force
                body *= min(1.0, 1.8 * mass * G / max(body[0], 1.0))
                reaction += body
                body_arm += body[0] * (force @ reach) / max(force.sum(), 1e-9)
            if rock_floor.size:
                # Rigid rock under the belt ends, hull or cutter.
                penetration = rock_floor - self.q @ rock_arms
                force = (
                    ROCK_STIFFNESS
                    * rock_lift
                    * (penetration - ROCK_DAMPING_S * (self.rate @ rock_arms))
                )
                force = np.where(penetration > 0, np.maximum(force, 0.0), 0.0)
                rock = rock_arms @ force
                scale = min(1.0, 3.0 * mass * G / max(rock[0], 1.0))
                rock *= scale
                rock_reaction += rock
                rock_normal += force * scale
                # A belt riding on rock is supported there: it can drive.
                np.add.at(rock_belt, rock_station[on_belt], force[on_belt] * scale)
                body = body + rock
            self.rate += (ARMS @ normal + body + external) * (step / inertia)
            self.q += self.rate * step
            loads += normal
        self.body_load = reaction[0] / n
        self.body_arm = body_arm / n
        self.contact_u = reaction[1] / max(reaction[0], 1e-9)
        # Rock carrying the robot.
        self.rock_load = rock_reaction[0] / n
        self.rock_cells = rock_cells
        self.rock_belt = rock_belt.reshape(U.shape) / n
        # Horizontal push of the rock contacts against driving and turning:
        # the leaning normals, and friction where a part slides. A rock that
        # gives way first resists only as hard as it takes to shove it.
        rock_normal /= n
        self.rock_effects = rock_forces(
            a, rock_cells, rock_arms, rock_normal, rock_slope, on_belt, self.speed
        )
        self.rock_resistance = self.rock_resistance_sum(a, ('forward', 'reverse'))
        self.rock_turn_resistance = self.rock_resistance_sum(a, ('left', 'right'))
        if not settle and floor.size:
            displace(a, cells, arms, floor - self.q @ arms, self.speed, self.turn, dt)
        if not settle:
            # Bound the upward impulse of the discrete bump stops. Reaching
            # the end of suspension travel removes any residual upward kick.
            self.rate[0] = min(self.rate[0], 0.38)
            gaps = self.q @ ARMS - ground.ravel()
            if gaps.min() > TRAVEL and not self.body_load:
                self.rate[0] = min(0.0, self.rate[0])
        self.ground, self.loose = ground, loose
        self.forces = loads.reshape(U.shape) / n
        self.vertical_accel = (self.rate[0] - previous_rate) / dt
        self.offset = np.clip(ground - (self.q @ ARMS).reshape(U.shape), -TRAVEL, REBOUND_LIMIT)
        a.soft = float(np.average(loose, weights=self.forces + self.rock_belt + 1e-6))
        if not settle:
            self.roll(dt)
        height, *slope = self.q + self.lead()
        a.grade = tuple(slope)
        a.base = np.array([*a.pose[:2], height])
