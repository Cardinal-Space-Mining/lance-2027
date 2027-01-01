"""What stands around the bed: the venue's walls, column and divider, as trees for
the sensors and as what the robot meets."""

from functools import lru_cache

import numpy as np

from ..robot import envelope
from . import arena_cad
from .geology import triangle_tree
from .ground import CELL, FLOOR, H, W

# How far outside the bed the venue's walls are mapped, how high (m): above
# the robot, and in slabs how thick.
WALL_REACH_M, WALL_CEILING_M, WALL_SLAB_M = 0.3, 1.5, 0.05
NUM_SLABS = round((WALL_CEILING_M - FLOOR) / WALL_SLAB_M)
# The venue whose meshes make the walls, column and divider when no layout is
# chosen: the hand-placed KSC scene.
VENUE = 'ksc'
STRUCTURE_ID = 7  # material and class of the arena's walls and fixtures
IDENTITY_FRAME = (0.0, 0.0, 0.0)
# Structure within this distance (m) of the bed's edges is part of the walls
# (KSC's pipe lip, the base of the truss post in the north wall): the robot
# meets it by height (contacts.wall_contacts).
WALL_BAND_M = 0.05


def to_arena(points, frame):
    """Venue (Gazebo world) points [..., 3] in the arena frame, which sits at
    frame = (x, y, yaw) in the world, as a layout's `frame` gives it."""
    if frame == IDENTITY_FRAME:
        return points
    x, y, yaw = frame
    c, s = np.cos(yaw), np.sin(yaw)
    shifted = points - [x, y, 0.0]
    return np.stack(
        [c * shifted[..., 0] + s * shifted[..., 1], c * shifted[..., 1] - s * shifted[..., 0],
         shifted[..., 2]], -1,
    )  # fmt: skip


def faces_to_arena(faces, frame):
    if frame == IDENTITY_FRAME:
        return faces
    corners = to_arena(faces[:, :9].astype(float).reshape(-1, 3, 3), frame)
    return np.c_[corners.reshape(-1, 9), faces[:, 9:]]


@lru_cache(maxsize=4)
def environment(venue_name=VENUE, frame=IDENTITY_FRAME, size=(W, H), *, ray_geometry=True):
    """The venue's structure as ray-tracing trees (all of it, without the
    building shell for views from outside, and cut at the terrain for the live
    window), its rigid-obstacle cells on a bed of size (width, height) m,
    named regions and lights: in the arena frame at frame (x, y, yaw) in the
    venue's world. Read once per process from its mesh cache (arena_cad)."""
    venue = arena_cad.read_venue(venue_name)
    meshes = arena_cad.model(venue_name)
    if meshes is None:
        raise SystemExit(f'No {venue_name} arena meshes: run `lunasim fetch-arena --download`')
    width, height = size
    Y, X = np.mgrid[: round(height / CELL) + 1, : round(width / CELL) + 1] * CELL

    def kept(faces):
        # Parts of the world LunaSIM replaces (drop_m: UCF's flag poles).
        return faces[~arena_cad.within(faces, venue.get('drop_m', []))]

    def visuals(names):
        return kept(np.vstack([meshes[f'visual:{name}'] for name in names]))

    def tree(faces):
        faces = faces_to_arena(arena_cad.split(faces, venue['split_m']), frame)
        return triangle_tree(arena_cad.with_normals(faces, STRUCTURE_ID))

    def structure(names, ceiling_m=np.inf):
        faces = visuals(names)
        return tree(faces[faces[:, 2:9:3].min(1) < ceiling_m])

    def live():
        # The live window shows the walls only up to the ledge above the
        # pipe, and nothing outside them: they hide the robot, and only the
        # sensors need them. The column stays whole.
        whole = venue['live_whole_visuals']
        cut = visuals([name for name in shown if name not in whole])
        kept = arena_cad.within(cut, venue['live_whole_m'])
        parts = [cut[kept], arena_cad.crop(cut[~kept], venue['live_top_m'], venue['live_plan_m'])]
        return tree(np.vstack(parts + ([visuals(whole)] if whole else [])))

    shown = [name for name in venue['visuals'] if name not in venue['cutaway_visuals']]
    collisions = kept(np.vstack([meshes[f'collision:{name}'] for name in venue['collisions']]))
    heights = venue['obstacle_min_z_m'], venue['obstacle_max_z_m']
    fixed = arena_cad.footprint(faces_to_arena(collisions, frame), X, Y, *heights)
    # The walls are the grid's edges (contacts.collision); the meshes' wall lip
    # reaches up to 2.5 cm into the guidebook's 6.88 x 5 m.
    margin = venue['wall_margin_m']
    fixed &= (X > margin) & (X < width - margin) & (Y > margin) & (Y < height - margin)
    fixed.flags.writeable = False
    # The collision meshes are simplified (UCF's have the boards along its
    # walls but not the walls behind them): the visual meshes add the rest.
    walls = np.vstack([collisions[:, :9], visuals(venue['visuals'])[:, :9]])
    wall_slabs = structure_slabs(faces_to_arena(walls, frame), width, height)
    regions = {name: tuple(rect) for name, rect in venue.get('regions', {}).items()}
    corners = to_arena(np.array([*zip(venue['soil_m'][::2], venue['soil_m'][1::2], (0, 0))]), frame)
    # Only sensors and cameras need the trees.
    trees = {}
    if ray_geometry:
        trees = dict(
            inside=structure(venue['visuals']),
            outside=structure(shown, venue['cutaway_above_m']),
            live=live(),
        )
    return {
        **trees,
        'fixed': fixed,
        'wall_slabs': wall_slabs,
        'regions': regions,
        'soil': (*corners.min(0)[:2], *corners.max(0)[:2]),
        'lights': to_arena(np.array(venue['lights_m'], float), frame).tolist(),
        'light': (venue['light']['lamp'], venue['light']['sky']),
    }


def structure_slabs(faces, width, height):
    """Which WALL_SLAB_M slabs of height, from FLOOR up to WALL_CEILING_M, the
    venue's structure occupies over each 1 cm cell of the bed and a
    WALL_REACH_M band around it, as bits (bit k: the slab from FLOOR + k *
    WALL_SLAB_M): what the robot meets there (contacts.wall_contacts). Grid
    cell (i, j) is at (i * CELL - WALL_REACH_M, j * CELL - WALL_REACH_M)."""
    margin = round(WALL_REACH_M / CELL)
    shape = (round(height / CELL) + 1 + 2 * margin, round(width / CELL) + 1 + 2 * margin)
    slabs = np.zeros(shape, np.int64)
    faces = band_pieces(faces[:, :9].astype(float), width, height)
    envelope.mark_slabs(
        *(faces, slabs, WALL_REACH_M, CELL),
        *(FLOOR, WALL_CEILING_M, WALL_SLAB_M, NUM_SLABS),
    )
    slabs.flags.writeable = False
    return slabs


def slab_of(z):
    slab = np.floor((np.asarray(z) - FLOOR) / WALL_SLAB_M)
    return np.clip(slab, 0, NUM_SLABS - 1).astype(np.int64)


def slab_span(bottom, top):
    """Bits of the slabs from height bottom to top (m)."""
    low, high = slab_of(bottom), slab_of(top)
    return np.left_shift(1, high + 1) - np.left_shift(1, low)


def band_pieces(faces, width, height, longest_m=0.1):
    """The parts of faces (n x 9) in the band around the bed's edges, halved
    across their longest edge until no edge is longer than longest_m. Pieces
    outside the band are dropped at each split, so the building's large
    faces and the pipes' long slivers stay cheap."""
    done = []
    faces = faces[ring(faces, width, height)]
    while len(faces):
        corners = faces.reshape(-1, 3, 3)
        edges = np.linalg.norm(corners - np.roll(corners, -1, axis=1), axis=2)
        longest = edges.argmax(1)
        small = edges.max(1) <= longest_m
        done.append(faces[small])
        corners, longest = corners[~small], longest[~small]
        # The longest edge runs from corner k to corner k + 1; the third
        # corner and that edge's midpoint split the triangle in two.
        k = np.arange(len(corners))
        a = corners[k, longest]
        b = corners[k, (longest + 1) % 3]
        c = corners[k, (longest + 2) % 3]
        middle = (a + b) / 2
        faces = np.concatenate(
            [np.stack([a, middle, c], 1).reshape(-1, 9), np.stack([middle, b, c], 1).reshape(-1, 9)]
        )
        faces = faces[ring(faces, width, height)]
    return np.concatenate(done) if done else np.empty((0, 9))


def ring(faces, width, height):
    """Faces that reach into the band around the bed's edges (WALL_REACH_M
    out, WALL_BAND_M in), between the bed's floor and WALL_CEILING_M."""
    corners = faces[:, :9].astype(float).reshape(-1, 3, 3)
    lo, hi = corners.min(1), corners.max(1)
    inner = (lo[:, :2] > WALL_BAND_M).all(1)
    inner &= (hi[:, :2] < [width - WALL_BAND_M, height - WALL_BAND_M]).all(1)
    reach = (lo[:, :2] < [width + WALL_REACH_M, height + WALL_REACH_M]).all(1)
    reach &= (hi[:, :2] > -WALL_REACH_M).all(1)
    return reach & ~inner & (lo[:, 2] < WALL_CEILING_M) & (hi[:, 2] > FLOOR)


def in_region(x, y, rect):
    x0, y0, x1, y1 = rect
    return (x >= x0) & (x <= x1) & (y >= y0) & (y <= y1)
