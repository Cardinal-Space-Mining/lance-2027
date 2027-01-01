"""World-space moving parts of the robot's observer mesh.

The track shoes, digging scoops, lift cylinders, conveyor slats and payload are
drawn here every frame. The CAD's own examples are used where the profile names
them (cad.moving_parts); otherwise boxes stand in.
"""

from functools import lru_cache

import numpy as np
from scipy.spatial.transform import Rotation

from ..parameters import PARAMETERS, value
from ..sim import heap
from ..sim.geology import triangle_tree
from ..sim.mechanism import PIVOT
from . import falling_soil
from .drawing import TriangleList
from .falling_soil import LOOSE_SOIL


@lru_cache(None)
def circuit(wheels):
    """Clockwise external tangents and wrap arcs in the link XZ plane."""
    x, z, r = np.asarray(wheels).T
    dx, dz = np.roll(x, -1) - x, np.roll(z, -1) - z
    dr = np.roll(r, -1) - r
    # Outward normal of each straight span.
    angle = np.arctan2(dz, dx) + np.arccos(-dr / np.hypot(dx, dz))
    start = np.roll(angle, 1)
    arc = (start - angle) % (2 * np.pi) * r
    length = np.c_[arc, np.sqrt(dx**2 + dz**2 - dr**2)].ravel()
    return x, z, r, start, angle, np.r_[0, np.cumsum(length)]


def loop(wheels, travel, count, y):
    x, z, r, start, angle, edges = circuit(wheels)
    d = (np.arange(count) * edges[-1] / count + travel) % edges[-1]
    segment = np.searchsorted(edges, d, 'right') - 1
    j = segment // 2
    offset = d - edges[segment]
    line = segment % 2
    theta = np.where(line, angle[j], start[j] - offset / r[j])
    co, si = np.cos(theta), np.sin(theta)
    return np.c_[
        x[j] + r[j] * co + line * offset * si,
        np.broadcast_to(y, d.shape),
        z[j] + r[j] * si - line * offset * co,
    ], theta


TORN_TILT = np.radians([25.0, 0.0, 30.0])  # of a scoop that hangs by one rivet
CROOKED = np.radians(5.0)  # how a belt lies that slid off the cage that drives it
CRUMB_SHARE = 0.1  # of a parcel's volume drawn while it leaves the cutter
FLUNG = 'fling' in PARAMETERS['excavation']

# The robot's moving parts, from its profile.
TRACK = tuple(map(tuple, value('motion', 'track_pulleys')))
LADDER = tuple(map(tuple, value('motion', 'ladder_pulleys')))
# Where the scoops are drawn, if not on the loop that digging is calibrated with.
DRAWN_LADDER = PARAMETERS['motion'].get('drawn_ladder_pulleys', {}).get('value')
DRAWN_LADDER = tuple(map(tuple, DRAWN_LADDER)) if DRAWN_LADDER else LADDER
TRACK_Y = value('motion', 'track_y_m')
NUM_SHOES = value('motion', 'num_track_shoes')
TRACK_PARTS = value('motion', 'track_parts')
SHOE_LIFT = value('motion', 'shoe_lift_m')
NUM_SCOOPS = value('motion', 'num_scoops')
NUM_MISSING = PARAMETERS['motion'].get('missing_scoops', {}).get('value', 0)
SCOOP_Y = value('motion', 'scoop_y_m')
SCOOP_PITCH = value('motion', 'scoop_pitch_rad')
STAND_IN_PARTS = value('motion', 'stand_in_parts')
ACTUATOR_FOOT = value('motion', 'actuator_foot_m')
ACTUATOR_PIN = value('motion', 'actuator_pin_m')
BARREL_MAX, BARREL_SHARE = value('motion', 'actuator_barrel')
BARREL_RADIUS, ROD_RADIUS, COLLAR_RADIUS = value('motion', 'actuator_radii_m')
GATE_HINGE = np.array(value('motion', 'gate_hinge_m'))
# Of a plain sheet, for a robot whose CAD lacks its door.
GATE_SIZE = PARAMETERS['motion'].get('gate_size_m', {}).get('value')
NUM_SLATS, SLAT_SPACING, CONVEYOR_LENGTH, SLAT_HEIGHT = value('motion', 'conveyor_slats')
SLAT_SIZE = value('motion', 'slat_size_m')
PAYLOAD_LENGTH, PAYLOAD_WIDTH, PAYLOAD_START, PAYLOAD_BASE = value('motion', 'payload')
BARE_M = 0.0001  # a load thinner than this leaves the belt bare
CUBE = np.array([[x, y, z] for x in [-0.5, 0.5] for y in [-0.5, 0.5] for z in [-0.5, 0.5]])
FACES = np.array(
    [
        [0, 1, 3],
        [0, 3, 2],
        [4, 6, 7],
        [4, 7, 5],
        [0, 4, 5],
        [0, 5, 1],
        [2, 3, 7],
        [2, 7, 6],
        [0, 2, 6],
        [0, 6, 4],
        [1, 5, 7],
        [1, 7, 3],
    ]
)


def drawn_length():
    """Of the loop the scoops are drawn along."""
    return circuit(DRAWN_LADDER)[5][-1]


def drawn_travel(chain):
    """How far to draw the scoops along their loop once the chain has moved this
    far: as great a share of the drawn loop as of the one that digs."""
    return chain * drawn_length() / circuit(LADDER)[5][-1]


def scoops(travel):
    """Where each scoop is on the drawn loop, in the hinge's frame, and the loop's angle
    there. The left and right ones are staggered."""
    return loop(DRAWN_LADDER, travel, NUM_SCOOPS, np.tile(SCOOP_Y, NUM_SCOOPS // 2))


def bald():
    """Which places on the chain have no scoop: the foremost ones as the robot starts, where
    a scoop would stick out of the size it may have."""
    foremost = np.argsort(-scoops(0.0)[0][:, 0], kind='stable')[:NUM_MISSING]
    return np.isin(np.arange(NUM_SCOOPS), foremost)


def placed(part, pos, pitch):
    """Copies of a part (corners and material) at positions, pitched: as part."""
    matrices = Rotation.from_euler('y', np.reshape(pitch, (-1, 1))).as_matrix()
    corners = part[:, :9].reshape(-1, 3) @ matrices.transpose(0, 2, 1) + pos[:, None, :]
    return np.c_[corners.reshape(-1, 9), np.tile(part[:, 9], len(pos))]


def door_panel(material):
    """A sheet of GATE_SIZE that hangs from GATE_HINGE."""
    corners = (CUBE - [0, 0, 0.5]) * GATE_SIZE + GATE_HINGE
    return np.c_[corners[FACES].reshape(-1, 9), np.full(12, material)]


def payload(bin):
    """Triangles around the hopper's load and the normals at their corners."""
    # Sampled at the centres and edges of the sections, and at the centres of
    # the cells across and the walls: straight lines between those give the
    # load's volume exactly while the belt stands at a section's edge.
    along = np.linspace(0, PAYLOAD_LENGTH, 2 * len(bin.volume) + 1)
    h = np.pad(bin.profile(along), ((0, 0), (1, 1)), mode='edge')
    y = np.r_[-PAYLOAD_WIDTH / 2, heap.Y, PAYLOAD_WIDTH / 2]
    x = PAYLOAD_START + PAYLOAD_LENGTH - along
    points = np.dstack([*np.meshgrid(x, y, indexing='ij'), PAYLOAD_BASE + h])
    slope_x, slope_y = np.gradient(h, x, y)
    normals = np.dstack([-slope_x, -slope_y, np.ones_like(h)])
    normals /= np.linalg.norm(normals, axis=2, keepdims=True)
    index = np.arange(h.size).reshape(h.shape)
    a, b, c, d = index[:-1, :-1], index[:-1, 1:], index[1:, 1:], index[1:, :-1]
    faces = np.stack([np.stack([a, b, c], -1), np.stack([a, c, d], -1)]).reshape(-1, 3)
    faces = faces[h.ravel()[faces].max(axis=1) > BARE_M]
    rim = np.r_[index[:-1, 0], index[-1, :-1], index[:0:-1, -1], index[0, :0:-1]]
    upper = points.reshape(-1, 3)[rim]
    lower = upper * [1, 1, 0] + [0, 0, PAYLOAD_BASE]
    sides = np.stack([upper, lower, np.roll(lower, -1, 0), np.roll(upper, -1, 0)], axis=1)
    sides = np.vstack([sides[:, [0, 1, 2]], sides[:, [0, 2, 3]]])
    top = points.reshape(-1, 3)[faces], normals.reshape(-1, 3)[faces]
    p, q, r = sides.transpose(1, 0, 2)
    level = np.repeat(flat(q - p, r - p)[:, None], 3, axis=1)
    return np.vstack([top[0], sides]), np.vstack([top[1], level])


def flat(u, v):
    """The normals of triangles with sides u and v."""
    n = np.cross(u, v)
    return n / np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-15)


def crooked(hinge, axes):
    """The frame of a belt that slid sideways off its upper pulley, turned about
    the lower one, for the frame it runs in."""
    (top_x, top_z, _), (x, z, _) = DRAWN_LADDER[0], DRAWN_LADDER[-1]
    outward = np.array([z - top_z, 0, top_x - x]) / np.hypot(top_x - x, top_z - z)
    lean = Rotation.from_rotvec(CROOKED * outward).as_matrix()
    foot = np.array([x, 0, z])
    return hinge + axes @ (foot - lean @ foot), axes @ lean


def build(a, templates, origin, R, preview):
    templates = templates or {}  # None without the CAD: boxes stand in
    drawn = TriangleList()
    append = drawn.append
    hinge = origin + a.R @ PIVOT

    def instances(name, pos, pitch, base, axes):
        if name in templates:
            part = templates[name]
        else:
            size = STAND_IN_PARTS[name]
            part = np.c_[(CUBE[FACES] * size).reshape(-1, 9), np.full(12, 9)]
        copies = placed(part, pos, pitch)
        append(copies[:, :9].reshape(-1, 3, 3) @ axes.T + base, copies[:, 9])

    # A lid is cut away in the observer by default, a clear chute is not
    # (mechanism.py). The rear hatch
    # rotates about its top crossbar while the actuators lift the front.
    for name in ('lid', 'chute'):
        if name in templates and a.rig.cover:
            cover = templates[name]
            append(cover[:, :9].reshape(-1, 3, 3) @ R.T + hinge, cover[:, 9])
    pivot = GATE_HINGE
    gate_rotation = Rotation.from_euler('y', a.rig.door.angle).as_matrix()
    for name in ('gate', 'braces'):
        if name not in templates:
            continue
        gate = templates[name]
        vertices = gate[:, :9].reshape(-1, 3, 3)
        append(((vertices - pivot) @ gate_rotation.T + pivot) @ R.T + hinge, gate[:, 9])

    for side, travel in zip((1, -1), a.travel):
        pos, theta = loop(TRACK, travel, NUM_SHOES, side * TRACK_Y)
        # The selected CAD examples lie on the lower straight run. Parts
        # after the first (LANCE-2's flats) sit inside the shoes.
        step = len(TRACK_PARTS)
        for i, name in enumerate(TRACK_PARTS):
            at = slice(i, None, step)
            if i:
                pos[at, 0] -= SHOE_LIFT * np.cos(theta[at])
                pos[at, 2] -= SHOE_LIFT * np.sin(theta[at])
            instances(name, pos[at], -np.pi / 2 - theta[at], origin, a.R)
        # Telescoping cylinder from the frame pin to the moving clevis, for a
        # robot whose profile places one.
        if not ACTUATOR_FOOT:
            continue
        foot = origin + a.R @ [ACTUATOR_FOOT[0], side * ACTUATOR_FOOT[1], ACTUATOR_FOOT[2]]
        pin = hinge + R @ [ACTUATOR_PIN[0], side * ACTUATOR_PIN[1], ACTUATOR_PIN[2]]
        axis = pin - foot
        span = np.linalg.norm(axis)
        axis /= span
        basis = np.stack([np.cross(a.R[:, 1], axis), a.R[:, 1], axis])
        barrel = min(BARREL_MAX, span * BARREL_SHARE)
        for lo, hi, r, paint in [
            (0, barrel, BARREL_RADIUS, 9),
            (barrel - 0.01, span, ROD_RADIUS, 9),
            (barrel - 0.016, barrel, COLLAR_RADIUS, 13),
        ]:
            ring = np.arange(14) * 2 * np.pi / 14
            radial = np.c_[r * np.cos(ring), r * np.sin(ring), np.zeros(14)] @ basis
            b, c = foot + axis * lo + radial, foot + axis * hi + radial
            quad = np.stack([b, c, np.roll(c, -1, 0), np.roll(b, -1, 0)], axis=1)
            append(quad[:, [0, 1, 2]], paint)
            append(quad[:, [0, 2, 3]], paint)

    # Outer run moves toward the hopper.
    pos, theta = scoops(drawn_travel(-a.rig.chain))
    pitch = np.pi / 2 - theta + SCOOP_PITCH
    whole = ~(a.ladder.torn | a.ladder.missing)
    base, axes = crooked(hinge, R) if a.ladder.off_drive else (hinge, R)
    instances('scoop', pos[whole], pitch[whole], base, axes)
    for i in np.flatnonzero(a.ladder.hanging):
        askew = axes @ Rotation.from_euler('xyz', TORN_TILT * np.sign(pos[i, 1])).as_matrix()
        instances('scoop', np.zeros((1, 3)), pitch[i : i + 1], base + axes @ pos[i], askew)
    if a.stones:
        for faces, material in a.stones.on_board(a, hinge, R, pos):
            append(faces, material)
    # Crossbars on the top of the discharge conveyor move toward the rear.
    x = (np.arange(NUM_SLATS) * SLAT_SPACING - a.rig.belt) % CONVEYOR_LENGTH
    slats = (
        CUBE[FACES] * SLAT_SIZE
        + np.c_[x, np.zeros(NUM_SLATS), np.full(NUM_SLATS, SLAT_HEIGHT)][:, None, None, :]
    )
    append(slats.reshape(-1, 3, 3) @ R.T + hinge, 13)
    # Loose soil comes last: it casts no shadow (cuda_backend.py raster).
    if a.rig.bin.liters > 0:
        faces, smooth = payload(a.rig.bin)
        append(faces @ R.T + hinge, LOOSE_SOIL, normals=smooth @ R.T)
    falling = a.rig.bin.falling
    if len(falling.volume):
        append(falling_soil.clods(falling.points @ R.T + hinge, falling.volume), LOOSE_SOIL)
    if len(a.rig.parcels):
        p = a.rig.parcels
        # What leaves the cutter runs down its cover as a film of fine soil. The
        # broadcast shows no lumps there, so only a crumb marks each parcel. A
        # spray under a chute is a dark cloud: several crumbs mark each.
        cloud = FLUNG & (p[:, 8] == 0)
        if cloud.any():
            spray = falling_soil.streaks(*falling_soil.cloud(p[cloud]))
            append(spray, LOOSE_SOIL, hazy=True)
            p = p[~cloud]
        shown = np.where(p[:, 8] > 0, 1.0, CRUMB_SHARE)
        crumbs = falling_soil.streaks(p[:, :3], p[:, 7] * shown, p[:, 3:6])
        append(crumbs, LOOSE_SOIL, hazy=True)
    if len(a.rig.stream):
        solid, crumbs = falling_soil.triangles(a.rig.stream)
        append(solid, LOOSE_SOIL)
        append(crumbs, LOOSE_SOIL, hazy=True)
    tris = drawn.packed()
    if preview:
        return np.empty((0, 8)), tris
    return triangle_tree(tris)
