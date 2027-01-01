"""Rocks as rigid bodies that the robot can climb and shove
(rocks.contact_model = push; csm-dev docs/plans/LUNASIM_CONTACTS.md, step 3).

Each rock keeps its mesh in its own frame and a plan pose (x, y, yaw) plus a
vertical offset. It sits in a socket carved into the soil, so moving it away
exposes the depression. A rock moves only horizontally: pushed by the robot,
it slides at its depth, plows the soil its buried part meets into a heap ahead
and drops onto lower ground. It is stopped by the walls and the venue's
structure and pushes any rock in its way. Ground friction on its weight (and
on whatever the robot puts on it) and the passive earth pressure on its buried
face resist the push; the robot moves it only if its belts can pull that hard.

Not modelled yet: tipping and rolling, rocks resting on rocks, and rocks
moving by themselves (sliding down a slope).
"""

from itertools import combinations

import numpy as np
from scipy.ndimage import binary_dilation, binary_erosion, distance_transform_edt
from scipy.spatial import ConvexHull

from ..parameters import value
from . import packing
from .ground import CELL, COMPACT_DENSITY, LOOSE_DENSITY, RATIO

NO_ROCK = -1.0
G = 9.81
DENSITY = value('rocks', 'density_kg_per_m3')
GROUND_FRICTION = value('rocks', 'ground_friction')
FRICTION_ANGLE = np.radians(value('rocks', 'soil_friction_angle_deg'))
# Rankine passive earth pressure coefficient.
PASSIVE = np.tan(np.pi / 4 + FRICTION_ANGLE / 2) ** 2
# How far around a moved rock the grids are repainted and spoil can land.
PAD_CELLS = 8
# A push that reaches more rocks than this is treated as jammed.
MAX_CHAIN = 4


def mesh_volume(parts):
    """Volume (m^3) and centroid of closed triangle meshes [(vertices, faces)]."""
    volume, moment = 0.0, np.zeros(3)
    for vertices, faces in parts:
        a, b, c = vertices[faces].transpose(1, 0, 2)
        signed = np.einsum('ij,ij->i', a, np.cross(b, c)) / 6
        volume += signed.sum()
        moment += (signed[:, None] * (a + b + c) / 4).sum(0)
    return abs(volume), moment / volume


def plan_rotation(yaw):
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([[c, -s], [s, c]])


def inside(poly, x, y):
    mask = np.ones_like(x, bool)
    for p, q in zip(poly, np.roll(poly, -1, axis=0)):
        mask &= (q[0] - p[0]) * (y - p[1]) >= (q[1] - p[1]) * (x - p[0])
    return mask


def outlines_meet(poly, other):
    """Whether two convex plan outlines overlap: no edge of either separates
    them. Finer than the cells, which miss an overlap between cell centres."""
    for outline in (poly, other):
        edges = np.roll(outline, -1, axis=0) - outline
        normals = np.column_stack([edges[:, 1], -edges[:, 0]])
        p, q = poly @ normals.T, other @ normals.T
        if ((p.max(0) <= q.min(0)) | (q.max(0) <= p.min(0))).any():
            return False
    return True


def vertex_surface(vertices, x, y, footprint, highest):
    """The highest (or lowest) vertex over each footprint cell of the patch
    whose cell centres are x, y; cells no vertex falls in take the nearest
    such cell's. The weathered meshes have several vertices per 1 cm cell."""
    fill = -np.inf if highest else np.inf
    surface = np.full(x.shape, fill)
    col = np.rint((vertices[:, 0] - x[0, 0]) / CELL).astype(int)
    row = np.rint((vertices[:, 1] - y[0, 0]) / CELL).astype(int)
    keep = (row >= 0) & (row < x.shape[0]) & (col >= 0) & (col < x.shape[1])
    (np.maximum if highest else np.minimum).at(surface, (row[keep], col[keep]), vertices[keep, 2])
    covered = np.isfinite(surface)
    if covered.any() and (footprint & ~covered).any():
        nearest = distance_transform_edt(~covered, return_distances=False, return_indices=True)
        surface = surface[tuple(nearest)]
    return np.where(footprint, surface, NO_ROCK if highest else np.inf)


class Body:
    """One rock: its parts (the arrays in Arena.rocks, moved in place), mass
    and pose."""

    def __init__(self, index, parts):
        self.index = index
        self.parts = parts
        volume, centre = mesh_volume(parts)
        self.mass = DENSITY * volume
        self.x, self.y = centre[:2]
        self.yaw = self.dz = 0.0
        self.local = [vertices - [self.x, self.y, 0.0] for vertices, _ in parts]
        plan = np.vstack(self.local)[:, :2]
        self.hulls = [v[ConvexHull(v[:, :2]).vertices, :2] for v in self.local]
        # Plan radius of gyration squared, for the turn a push off its centre gives.
        self.gyration2 = float(np.mean(np.sum(plan**2, axis=1)))
        self.raster = None

    def plan_hulls(self, x=None, y=None, yaw=None):
        x, y, yaw = (self.x, self.y, self.yaw) if x is None else (x, y, yaw)
        R = plan_rotation(yaw)
        return [hull @ R.T + [x, y] for hull in self.hulls]

    def place(self, x, y, yaw, dz):
        R = plan_rotation(yaw)
        for (vertices, _), local in zip(self.parts, self.local):
            vertices[:, :2] = local[:, :2] @ R.T + [x, y]
            vertices[:, 2] = local[:, 2] + dz
        self.x, self.y, self.yaw, self.dz = x, y, yaw, dz

    def width_across(self, direction):
        """Extent of the plan across a unit direction (m)."""
        across = np.array([-direction[1], direction[0]])
        points = np.vstack(self.plan_hulls()) @ across
        return float(points.max() - points.min())


def patch_of(a, hulls, pad=PAD_CELLS):
    points = np.vstack(hulls)
    x0, y0 = np.floor(points.min(0) / CELL).astype(int) - pad
    x1, y1 = np.ceil(points.max(0) / CELL).astype(int) + pad
    rows, cols = a.z.shape
    return np.s_[max(0, y0) : min(rows, y1 + 1), max(0, x0) : min(cols, x1 + 1)]


def footprint_in(a, hulls, patch):
    x, y = a.X[patch], a.Y[patch]
    mask = np.zeros(x.shape, bool)
    for hull in hulls:
        mask |= inside(hull, x, y)
    return mask


def make_movable(a):
    """Make the rocks bodies the robot can shove (rocks.contact_model =
    push): each sits in a socket carved into the soil to its underside."""
    a.bodies = [Body(k, parts) for k, (_, parts) in enumerate(a.rocks)]
    if a.ray_geometry:
        ids = a.tris[:, 9]
        a.tri_rows = [np.flatnonzero(ids == 100 + k) for k in range(len(a.rocks))]
    for body in a.bodies:
        rasterize(a, body)
        carve(a, body)
    rows, cols = a.z.shape
    paint(a, np.s_[0:rows, 0:cols])


def rasterize(a, body):
    """The rock's footprint, top and bottom over a patch around it."""
    hulls = body.plan_hulls()
    patch = patch_of(a, hulls)
    x, y = a.X[patch], a.Y[patch]
    footprint = np.zeros(x.shape, bool)
    top = np.full(x.shape, NO_ROCK)
    bottom = np.full(x.shape, np.inf)
    for (vertices, _), hull in zip(body.parts, hulls):
        part = inside(hull, x, y)
        footprint |= part
        top = np.maximum(top, vertex_surface(vertices, x, y, part, highest=True))
        bottom = np.minimum(bottom, vertex_surface(vertices, x, y, part, highest=False))
    body.raster = patch, footprint, top, bottom
    return body.raster


def overlaps(p, q):
    return all(p[k].start < q[k].stop and q[k].start < p[k].stop for k in (0, 1))


def paint(a, patch):
    """Rebuild the rock grids (rock_top, rock_id) and the soil lock (fixed)
    over a patch from the rocks' current rasters."""
    a.rock_top[patch] = NO_ROCK
    a.rock_id[patch] = -1
    a.fixed[patch] = a.structure[patch]
    for body in a.bodies:
        s, footprint, top, _ = body.raster
        if not overlaps(s, patch):
            continue
        rows = slice(max(s[0].start, patch[0].start), min(s[0].stop, patch[0].stop))
        cols = slice(max(s[1].start, patch[1].start), min(s[1].stop, patch[1].stop))
        inner = np.s_[rows.start - s[0].start : rows.stop - s[0].start,
                      cols.start - s[1].start : cols.stop - s[1].start]  # fmt: skip
        mine = footprint[inner]
        higher = mine & (top[inner] > a.rock_top[rows, cols])
        a.rock_top[rows, cols] = np.where(higher, top[inner], a.rock_top[rows, cols])
        a.rock_id[rows, cols] = np.where(higher, body.index, a.rock_id[rows, cols])
        a.fixed[rows, cols] |= mine


def bearing(a, body):
    """The cells of the footprint that the rock fills at the ground's level.
    On its rim it covers part of a cell only, where its base reaches out under
    the soil the soil lies on it, and where it overhangs it hangs clear:
    cutting any of those opens a gap beside it."""
    patch, footprint, top, bottom = body.raster
    standing = footprint & (top > a.z[patch]) & (bottom < a.z[patch])
    return binary_erosion(standing, np.ones((3, 3)))


def carve(a, body, direction=None, travel=0.0):
    """Cut the initial socket or move a wedge ahead of a sliding rock."""
    patch, footprint, _, bottom = body.raster
    z, loose = a.z[patch], a.loose[patch]
    excess = np.where(bearing(a, body), np.maximum(0.0, z - np.maximum(bottom, -0.45)), 0.0)
    if not excess.any():
        return True
    top = packing.removed(loose, excess, z + 0.45)
    if direction is None:
        z -= excess
        loose -= top
        return True
    # A passive wedge projects from the buried face along the push.
    # Truncate at the edge of the raster, including at a wall.
    distance = distance_transform_edt(~footprint) * CELL
    height = float(excess.max())
    reach = np.clip(height * np.sqrt(PASSIVE), 2 * CELL, PAD_CELLS * CELL)
    around = (distance <= reach) & ~footprint & ~a.fixed[patch]
    if not around.any():
        return False
    x, y = a.X[patch] - body.x, a.Y[patch] - body.y
    ahead = (x * direction[0] + y * direction[1]) / np.maximum(np.hypot(x, y), CELL)
    weight = around * np.maximum(0.0, ahead) * (reach + CELL - distance)
    if not weight.any():
        weight = around.astype(float)
    weight /= weight.sum()
    # Local passive stress acting over the increment of shear strain.
    pressure = PASSIVE * COMPACT_DENSITY * G * excess
    work = pressure * travel / reach
    fill, mobile, broken, recut = packing.transfer(
        a.damage,
        a.returned,
        patch,
        excess,
        top,
        work,
        z - excess + 0.45 - (1 - RATIO) * (loose - top),
    )
    # Compress pores ahead only on a new pressure peak.
    stress = np.maximum(0.0, ahead) * around * (reach + CELL - distance) / reach * pressure.max()
    fresh = np.maximum(0.0, stress - a.peak[patch]) / max(pressure.max(), 1.0)
    compact = np.minimum(loose, fresh * travel)
    np.maximum(a.peak[patch], stress, out=a.peak[patch])
    # Clods stay against the face. Fines reach the outer wedge. Advect
    # tracers with the mass of each part, independent of its pore volume.
    core = weight * (reach + CELL - distance)
    core /= core.sum()
    fines = weight * mobile.sum()
    dense = core * (fill - mobile).sum()
    spoil = dense + fines
    mass = dense + RATIO * fines
    if mass.sum() > 0:
        share = mass / mass.sum()
        a.damage[patch] += share * broken.sum()
        a.returned[patch] += share * recut.sum()
    z += spoil - excess - compact * (1 - RATIO)
    loose += fines - top - compact
    a.deposits['rock'][patch] += spoil
    a.peak[patch][excess > 0] = 0.0
    return True


def settle(a, body):
    """Drop the rock onto the ground under it when it hangs above it."""
    patch, footprint, _, bottom = body.raster
    gap = np.min(np.where(footprint, bottom - a.z[patch], np.inf))
    if np.isfinite(gap) and gap > 0.002:
        body.place(body.x, body.y, body.yaw, body.dz - gap)
        rasterize(a, body)


def resistance(a, body, direction, load=0.0):
    """Force (N) to slide the rock along a unit plan direction: ground
    friction on its weight and load (N, what the robot puts on it), and the
    passive earth pressure on its buried face."""
    patch, footprint, _, bottom = body.raster
    friction = GROUND_FRICTION * (body.mass * G + max(0.0, load))
    rim = binary_dilation(footprint, iterations=2) & ~footprint
    ahead = (a.X[patch] - body.x) * direction[0] + (a.Y[patch] - body.y) * direction[1]
    face = rim & (ahead > 0) & ~a.fixed[patch]
    if not face.any() or not footprint.any():
        return friction
    # Integrate across the actual submerged section. A rounded rock's
    # deepest point only plows a narrow strip at that depth.
    transverse = (a.Y[patch] - body.y) * direction[0] - (a.X[patch] - body.x) * direction[1]
    strip = np.rint(transverse / CELL).astype(int)
    strip -= strip.min()
    bed = np.full(strip.max() + 1, np.inf)
    np.minimum.at(bed, strip[footprint], bottom[footprint])
    # Match the front rim in each strip. Ignore neighboring rocks and
    # side samples outside the projected face.
    front = strip[face]
    counts = np.bincount(front, minlength=bed.size)
    valid = np.isfinite(bed) & (counts > 0)
    if not valid.any():
        return friction

    def profile(samples):
        return np.bincount(front, weights=samples, minlength=bed.size)[valid] / counts[valid]

    depth = np.maximum(0.0, profile(a.z[patch][face]) - bed[valid])
    intact = profile(packing.strength(a.loose[patch][face], a.damage[patch][face]))
    density = LOOSE_DENSITY + (COMPACT_DENSITY - LOOSE_DENSITY) * intact
    passive = 0.5 * density * G * depth**2 * PASSIVE
    cohesive = 2 * packing.COHESION * intact * np.sqrt(PASSIVE) * depth
    plow = (passive + cohesive).mean() * body.width_across(direction)
    return friction + plow


def push_resistance(a, index, effect):
    """Force (N) it takes to shove rock index the way its contacts push
    it, or None when it can't move that way (a wall, the structure)."""
    body = a.bodies[index]
    push = effect['push']
    size = np.hypot(*push)
    if size < 1e-9:
        return None
    direction = push / size
    hulls = body.plan_hulls(*(np.array([body.x, body.y]) + 0.01 * direction), body.yaw)
    stopped, _ = blocked_at(a, body, hulls)
    if stopped:
        return None
    return resistance(a, body, direction, effect['load'])


def blocked_at(a, body, hulls):
    """Whether the rock would leave the bed or meet structure at a pose with
    these plan hulls; also the other rocks it would push."""
    points = np.vstack(hulls)
    if (points < 0.005).any() or (points > [a.width_m - 0.005, a.height_m - 0.005]).any():
        return True, set()
    patch = patch_of(a, hulls, pad=0)
    footprint = footprint_in(a, hulls, patch)
    if (footprint & a.structure[patch]).any():
        return True, set()
    others = {
        other.index
        for other in a.bodies
        if other is not body
        and overlaps(other.raster[0], patch)
        and any(outlines_meet(p, q) for p in hulls for q in other.plan_hulls())
    }
    return False, others


def plan_push(a, moves, loads):
    """Rocks to move for a push: moves {index: (dx, dy, dyaw)}; chained rocks
    move with the rock that meets them. Returns ({index: pose}, force N), or
    None if a rock would meet a wall or structure or the chain is too long."""
    plan = plan_chain(a, moves, loads)
    if plan and turned_together(a, plan[0]):
        # A rock pushed along doesn't turn, so a turning one swings into it.
        plan = plan_chain(a, {i: (dx, dy, 0.0) for i, (dx, dy, _) in moves.items()}, loads)
    return plan


def turned_together(a, planned):
    """Whether two of the rocks to be moved would overlap where they end up."""
    hulls = [a.bodies[index].plan_hulls(*pose) for index, pose in planned.items()]
    return any(
        outlines_meet(p, q)
        for first, second in combinations(hulls, 2)
        for p in first
        for q in second
    )


def plan_chain(a, moves, loads):
    """plan_push without a look at how the moved rocks end up."""
    pending = list(moves.items())
    planned, force = {}, 0.0
    while pending:
        index, (dx, dy, dyaw) = pending.pop()
        if index in planned:
            continue
        body = a.bodies[index]
        pose = body.x + dx, body.y + dy, body.yaw + dyaw
        stopped, others = blocked_at(a, body, body.plan_hulls(*pose))
        if stopped or len(planned) >= MAX_CHAIN:
            return None
        planned[index] = pose
        step = np.hypot(dx, dy)
        direction = np.array([dx, dy]) / step if step > 1e-9 else np.array([1.0, 0.0])
        force += resistance(a, body, direction, loads.get(index, 0.0))
        pending += [(other, (dx, dy, 0.0)) for other in others if other not in planned]
    return planned, force


def apply_push(a, planned):
    """Move the planned rocks, plow and settle them, and update the grids and
    the ray-tracing geometry."""
    for index, (x, y, yaw) in planned.items():
        body = a.bodies[index]
        old_patch = body.raster[0]
        direction = np.array([x - body.x, y - body.y])
        travel = np.linalg.norm(direction)
        direction /= max(travel, 1e-9)
        old = body.x, body.y, body.yaw, body.dz
        body.place(x, y, yaw, body.dz)
        rasterize(a, body)
        settle(a, body)
        if not carve(a, body, direction, travel):
            body.place(*old)
            rasterize(a, body)
            continue
        new_patch = body.raster[0]
        union = np.s_[
            min(old_patch[0].start, new_patch[0].start) : max(old_patch[0].stop, new_patch[0].stop),
            min(old_patch[1].start, new_patch[1].start) : max(old_patch[1].stop, new_patch[1].stop),
        ]
        paint(a, union)
        if a.ray_geometry:
            refit_rock(a, body, old)
        update_outlines(a, body)


def refit_rock(a, body, old):
    """Move the rock's triangles in the ray-tracing arrays to its new pose and
    refit the tree's bounds."""
    rows = a.tri_rows[body.index]
    x0, y0, yaw0, dz0 = old
    R = plan_rotation(body.yaw - yaw0)
    block = a.tris[rows]
    block[:, :2] = (block[:, :2] - [x0, y0]) @ R.T + [body.x, body.y]
    block[:, 2] += body.dz - dz0
    # The two edges and the three vertex normals: their x and y turn.
    for start in (3, 6, 10, 13, 16):
        block[:, start : start + 2] = block[:, start : start + 2] @ R.T
    a.tris[rows] = block
    a.geometry_moved(rows)


def update_outlines(a, body):
    """The plan outlines the live window draws (Arena.barriers)."""
    for slot, hull in zip(a.barrier_slots[body.index], body.plan_hulls()):
        a.barriers[slot] = hull
