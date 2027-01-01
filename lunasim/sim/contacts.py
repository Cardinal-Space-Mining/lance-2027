"""Where the robot meets walls, structure and rocks, what a move against them
becomes, and the rocks it shoves on the way."""

import numpy as np

from ..parameters import value
from ..robot import envelope
from . import rocks
from .belts import TRACK_PULL
from .chassis import CLIMB_ROCKS, NO_ROCK, PUSH_ROCKS, SCOOP_GRIP, robot_envelope
from .ground import CELL, local, rotation
from .surroundings import WALL_BAND_M, WALL_REACH_M, in_region, slab_span

# Three plan-view sections (x from, x to, half width, m) from the LANCE CAD, with
# a small clearance. The narrower rear overhang and cutter leave room to turn
# around rock edges.
COLLISION_SECTIONS = tuple(map(tuple, value('footprint', 'collision_sections')))
ROCK_FACE_DEPTH = value('rocks', 'face_depth_m')
WALL_FRICTION = value('walls', 'sliding_friction')


# --- The robot's outline ---


def outline(pose):
    """The corners of the collision sections of the robot at pose (world, m)."""
    x, y, yaw = pose
    corners = np.array(
        [(u, v) for lo, hi, b in COLLISION_SECTIONS for u in (lo, hi) for v in (-b, b)]
    )
    return corners @ rotation(yaw)[:2, :2].T + [x, y]


def cells_around(corners):
    """The part of the bed that holds these points."""
    j, i = np.round(corners[:, ::-1] / CELL).astype(int).T
    return np.s_[max(0, j.min()) : j.max() + 1, max(0, i.min()) : i.max() + 1]


def in_sections(u, v):
    """Which body coordinates lie in one of the collision sections."""
    return np.any(
        [(u >= lo) & (u <= hi) & (abs(v) <= b) for lo, hi, b in COLLISION_SECTIONS], axis=0
    )


# --- What stops it ---


def collision(arena, pose, record=False):
    """What stops the robot at pose: 'wall', 'rock', 'structure' or one of the
    venue's named regions, or '' if nothing does."""
    x, y, yaw = pose
    corners = outline(pose)
    if meets_wall(arena, pose, corners):
        return 'wall'
    s = cells_around(corners)
    mask = arena.fixed[s]
    if walls_by_height():
        mask = mask & ~arena.wall_band[s]
    if not mask.any():
        return ''
    xx, yy = arena.X[s][mask], arena.Y[s][mask]
    u, v = local(xx - x, yy - y, yaw)
    solid = np.ones(len(u), bool)
    if CLIMB_ROCKS:
        # A rock stops the robot only where it would cut into the robot's
        # lower envelope: a face, not ground the belts or hull ride onto.
        # Structure, and rigid cells with no rock top, always stop it.
        top = arena.rock_top[s][mask]
        climbable = ~arena.structure[s][mask] & (top > NO_ROCK)
        solid[climbable] = is_rock_face(arena, u[climbable], v[climbable], top[climbable])
    for lo, hi, b in COLLISION_SECTIONS:
        inside = (u >= lo) & (u <= hi) & (abs(v) <= b) & solid
        if inside.any():
            for name, rect in arena.regions.items():
                if (inside & in_region(xx, yy, rect)).any():
                    return name
            if not (inside & ~arena.structure[s][mask]).any():
                return 'structure'
            if CLIMB_ROCKS and eases_off_rock(arena, pose):
                return ''
            if record:
                met = inside & ~arena.structure[s][mask]
                ids = arena.rock_id[s][mask][met].tolist()
                arena.contact_rocks.update(zip(ids, zip(xx[met], yy[met])))
            return 'rock'
    return ''


def meets_wall(arena, pose, corners):
    """Whether a wall stops the robot at pose, with its outline's corners there."""
    by_height = walls_by_height()
    if not by_height and (
        np.any(corners < 0.01) or np.any(corners > [arena.width_m - 0.01, arena.height_m - 0.01])
    ):
        return True
    near = WALL_BAND_M if by_height else 0.0
    if np.any(corners < near) or np.any(corners > [arena.width_m - near, arena.height_m - near]):
        return len(wall_contacts(arena, pose)) > 0 and not eases_off_wall(arena, pose)
    return False


# --- Moving ---


def move(arena, v, omega, dt):
    """Move the robot for a tick at v (m/s) while it turns at omega (rad/s), as far as
    walls and rocks let it. Returns the speeds it moved at and whether something
    stopped it; arena.contact names what it touches."""
    yaw, previous = arena.pose[2], arena.pose.copy()
    new = arena.pose + dt * np.array(
        [v * np.cos(yaw + omega * dt / 2), v * np.sin(yaw + omega * dt / 2), omega]
    )
    # It turns about a point behind its middle, which therefore circles it.
    ahead = np.array([[np.cos(q), np.sin(q)] for q in (yaw, new[2])])
    new[:2] -= arena.chassis.turn_center() * (ahead[1] - ahead[0])
    arena.contact_rocks = {}
    arena.contact = collision(arena, new, record=True)
    arena.wall_on_scoops = 0.0
    if arena.contact == 'wall' and v > 0:
        arena.wall_on_scoops = scoops_on_wall(arena, new)
    if PUSH_ROCKS:
        arena.chassis.face_resistance = 0.0
    if arena.contact == 'rock' and PUSH_ROCKS and shove_faces(arena, new):
        # A rock face was in the way and the belts shoved it.
        arena.contact = collision(arena, new, record=True)
    if arena.contact == 'rock' and CLIMB_ROCKS:
        new, v, omega = creep_up_rock(arena, new, v, omega)
    slid = None
    if arena.contact == 'wall' and walls_by_height():
        # Against a wall the robot slides along it or turns off it.
        slid = slide_along_wall(arena, new)
        if slid is not None:
            v = float((slid[:2] - arena.pose[:2]) @ np.array([np.cos(yaw), np.sin(yaw)])) / dt
            omega = (slid[2] - arena.pose[2]) / dt
            arena.chassis.speed, arena.chassis.turn = v, omega
            new = slid
    blocked = bool(arena.contact) and slid is None
    if blocked:
        v, omega = turn_or_retreat(arena, v, omega, dt)
    else:
        arena.pose = new
    if PUSH_ROCKS and arena.chassis.rock_effects:
        shove_slopes(arena, previous, dt)
    return v, omega, blocked


def creep_up_rock(arena, new, v, omega):
    """A rock face: creep up it with a shorter move while the contacts lift the
    robot, before stopping against it. Returns the pose to move to and the speeds."""
    for fraction in (0.5, 0.25):
        shorter = arena.pose + fraction * (new - arena.pose)
        if not arena.blocked(shorter):
            v, omega = v * fraction, omega * fraction
            arena.chassis.speed, arena.chassis.turn = v, omega
            arena.contact = ''
            return shorter, v, omega
    return new, v, omega


def turn_or_retreat(arena, v, omega, dt):
    """A corner catching during a combined turn must not freeze a safe pivot or a
    safe retreat. Never accept an overlapping pose. Returns the speeds left."""
    yaw, chassis = arena.pose[2], arena.chassis
    pivot = arena.pose + np.array([0.0, 0.0, omega * dt])
    straight = arena.pose + np.array([v * dt * np.cos(yaw), v * dt * np.sin(yaw), 0.0])
    if omega and not arena.blocked(pivot):
        arena.pose = pivot
        chassis.accel -= v / dt
        chassis.speed = v = 0.0
    elif v and not arena.blocked(straight):
        arena.pose = straight
        chassis.turn = omega = 0.0
    else:
        chassis.accel -= v / dt
        chassis.speed = chassis.turn = v = omega = 0.0
    return v, omega


def ride_on_rock(arena):
    """Riding on a rock is touching it (GB27 §17.1.8)."""
    arena.contact = 'rock'


# --- Walls ---


def walls_by_height():
    """Whether the robot meets the walls by height (wall_contacts): with its CAD,
    outside the legacy block model. Otherwise its plan outline stops at the
    bed's edges."""
    return CLIMB_ROCKS and envelope.available()


def wall_contacts(arena, pose):
    """Where the robot at pose meets the venue's walls (world x, y, m): its plan
    cells near or past the bed's edges that are beyond the mapped band around it
    or share a slab of height with the structure there. Parts above a wall's pipe
    or ledge may reach over it, and parts below a board leaning over the bed pass
    under it."""
    u, v, low, high = envelope.cells(round(arena.rig.angle / envelope.ANGLE_STEP))
    x, y, yaw = pose
    c, s = np.cos(yaw), np.sin(yaw)
    wx, wy = x + c * u - s * v, y + s * u + c * v
    edge = WALL_BAND_M
    out = (wx < edge) | (wy < edge) | (wx > arena.width_m - edge) | (wy > arena.height_m - edge)
    if not out.any():
        return np.empty((0, 2))
    u, v, low, high, wx, wy = u[out], v[out], low[out], high[out], wx[out], wy[out]
    plane = arena.base[2] + arena.grade[0] * u + arena.grade[1] * v
    robot = slab_span(plane + low, plane + high)
    slabs = arena.env['wall_slabs']
    col = np.floor((wx + WALL_REACH_M) / CELL + 0.5).astype(int)
    row = np.floor((wy + WALL_REACH_M) / CELL + 0.5).astype(int)
    mapped = (row >= 0) & (row < slabs.shape[0]) & (col >= 0) & (col < slabs.shape[1])
    hit = ~mapped
    hit[mapped] = (slabs[row[mapped], col[mapped]] & robot[mapped]) != 0
    return np.column_stack((wx[hit], wy[hit]))


def eases_off_wall(arena, pose):
    """Whether a move to pose, which meets a wall, meets it in no more cells than
    the robot already does. The robot can sink into the wall where it stands
    (spinning belts dig it down), and must still be able to drive or turn off it."""
    if np.array_equal(pose, arena.pose):
        return False
    now = len(wall_contacts(arena, arena.pose))
    return now > 0 and len(wall_contacts(arena, pose)) <= now


def slide_along_wall(arena, new):
    """A move to pose new that meets a wall, made as the wall allows: its motion
    into the wall taken out, sliding along it with friction
    (walls.sliding_friction), or pushed off it while turning. Returns the pose,
    or None if the robot can't move."""
    points = wall_contacts(arena, new)
    if not len(points):
        return None
    # The walls' normals into the bed, averaged over where they're met.
    edge = WALL_BAND_M
    normal = np.zeros(2)
    normal[0] = np.sum(points[:, 0] < edge) - np.sum(points[:, 0] > arena.width_m - edge)
    normal[1] = np.sum(points[:, 1] < edge) - np.sum(points[:, 1] > arena.height_m - edge)
    if not normal.any():
        return None
    normal /= np.hypot(*normal)
    step = new[:2] - arena.pose[:2]
    into = min(0.0, float(step @ normal))
    along = step - into * normal
    size = np.hypot(*along)
    if size > 1e-9:
        along *= max(0.0, 1.0 - WALL_FRICTION * abs(into) / size)
    turn = new[2] - arena.pose[2]
    # Turning swings the ends into the wall: it pushes them back, up to
    # about what a full-speed turn swings the rear in a tick.
    candidates = [along + k * 0.008 * normal for k in range(6 if abs(turn) > 1e-6 else 1)]
    for offset, spin in [(offset, turn) for offset in candidates] + [(along, 0.0)]:
        if np.hypot(*offset) < 1e-6 and abs(spin) < 1e-6:
            continue  # not a move: the wall stops it
        pose = np.array([*(arena.pose[:2] + offset), arena.pose[2] + spin])
        if not collision(arena, pose):
            return pose
    return None


def scoops_on_wall(arena, pose):
    """The pull (N) of a wall on the running chain while the belts press the
    scoops against it, on the way to pose."""
    points = wall_contacts(arena, pose) if walls_by_height() else np.empty((0, 2))
    if not len(points) or not arena.rig.chain_speed:
        return 0.0
    u, v = local(points[:, 0] - pose[0], points[:, 1] - pose[1], pose[2])
    return SCOOP_GRIP * belt_pull(arena) * float(arena.ladder.at_nose(u, v).mean())


# --- Rocks ---


def rock_face_depth(arena, u, v, top):
    """How far rock tops, at body coordinates (u, v), reach into the robot's
    lower envelope at its current height and attitude (m)."""
    height, along, across = arena.chassis.q  # as rock_contacts
    plane = height + along * u + across * v
    return top - plane - robot_envelope(arena, u, v)


def is_rock_face(arena, u, v, top):
    """Which rock tops, at body coordinates (u, v), reach more than
    ROCK_FACE_DEPTH into the robot's lower envelope."""
    return rock_face_depth(arena, u, v, top) > ROCK_FACE_DEPTH


def eases_off_rock(arena, pose):
    """Whether a move to pose, which meets a rock face, cuts no deeper into rock
    than the robot already is and meets no structure. The robot can settle onto a
    face after a move (its height and attitude change), and must still be able to
    back away or turn off it."""
    if np.array_equal(pose, arena.pose):
        return False
    new, structure = face_overlap(arena, pose)
    if structure:
        return False
    return new <= face_overlap(arena, arena.pose)[0] + 1e-9


def face_overlap(arena, pose):
    """How far rock faces reach into the robot at pose beyond rocks.face_depth_m,
    summed over cells (m), and whether the plan outline meets structure."""
    x, y, yaw = pose
    s = cells_around(outline(pose))
    mask = arena.fixed[s]
    u, v = local(arena.X[s][mask] - x, arena.Y[s][mask] - y, yaw)
    inside = in_sections(u, v)
    top = arena.rock_top[s][mask]
    structure = arena.structure[s][mask] | (top <= NO_ROCK)
    if (inside & structure).any():
        return 0.0, True
    rock = inside & ~structure
    depth = rock_face_depth(arena, u[rock], v[rock], top[rock]) - ROCK_FACE_DEPTH
    return float(np.maximum(depth, 0.0).sum()), False


def rock_faces(arena, pose):
    """The rocks whose faces the robot at pose would cut into: their indices, with
    the centre of the cells it overlaps (world, m)."""
    x, y, yaw = pose
    s = cells_around(outline(pose))
    mask = (arena.rock_id[s] >= 0) & ~arena.structure[s]
    if not mask.any():
        return {}
    xx, yy = arena.X[s][mask], arena.Y[s][mask]
    u, v = local(xx - x, yy - y, yaw)
    inside = is_rock_face(arena, u, v, arena.rock_top[s][mask])
    inside &= in_sections(u, v)
    ids = arena.rock_id[s][mask]
    return {
        int(k): np.array([xx[inside & (ids == k)].mean(), yy[inside & (ids == k)].mean()])
        for k in np.unique(ids[inside])
    }


def scoops_on_rock(arena):
    """The pull (N) on the running chain of rocks and walls."""
    rocks_n = sum(effect['scoops'] for effect in arena.chassis.rock_effects.values())
    return rocks_n + arena.wall_on_scoops


def belt_pull(arena):
    """The most the belts can pull (N): rocks.track_pull_coefficient of the load
    they carry."""
    return TRACK_PULL * float((arena.chassis.forces + arena.chassis.rock_belt).sum())


def shove_faces(arena, new):
    """Shove the rocks the move to pose new would cut into, by how far the robot's
    part against each moves. The force it takes slows the robot from the next tick
    (Chassis.drive). Returns whether they moved."""
    loads = {k: effect['load'] for k, effect in arena.chassis.rock_effects.items()}
    moves = {}
    for k, point in rock_faces(arena, new).items():
        # The same body point at the old pose and at the new one.
        u, v = local(point[0] - new[0], point[1] - new[1], new[2])
        before = arena.pose[:2] + rotation(arena.pose[2])[:2, :2] @ [u, v]
        step = point - before
        size = np.hypot(*step)
        if size < 1e-6:
            continue
        step += 0.002 * step / size  # clear the face
        body = arena.bodies[k]
        arm = point - [body.x, body.y]
        spin = (arm[0] * step[1] - arm[1] * step[0]) / (body.gyration2 + arm @ arm)
        moves[k] = (step[0], step[1], spin)
    plan = rocks.plan_push(arena, moves, loads) if moves else None
    if plan is None or plan[1] >= belt_pull(arena):
        return False
    rocks.apply_push(arena, plan[0])
    arena.chassis.face_resistance = plan[1]
    return True


def shove_slopes(arena, previous, dt):
    """Shove the rocks the robot leans on harder than they hold (a belt end, the
    push plate or the cutter riding against one), by how far its contact moved into
    them since the previous pose, or as fast as the running scoops drag them."""
    moves, loads = {}, {}
    for k, effect in arena.chassis.rock_effects.items():
        push = effect['push']
        size = np.hypot(*push)
        give = rocks.push_resistance(arena, k, effect)
        if give is None or size <= give:
            continue
        hauled = 0.0
        if effect['scoops']:
            # Each scoop starts the rock moving again from rest.
            pace = min(abs(arena.rig.chain_speed), (size - give) / arena.bodies[k].mass * dt / 2)
            hauled = pace * dt
        u, v = effect['point']
        before = previous[:2] + rotation(previous[2])[:2, :2] @ [u, v]
        after = arena.pose[:2] + rotation(arena.pose[2])[:2, :2] @ [u, v]
        along = max(hauled, float((after - before) @ push) / size)
        if along <= 0:
            continue
        step = along * push / size
        moves[k] = (step[0], step[1], 0.0)
        loads[k] = effect['load']
    if moves:
        plan = rocks.plan_push(arena, moves, loads)
        if plan is not None:
            rocks.apply_push(arena, plan[0])
