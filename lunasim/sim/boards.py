"""The two reflective boards in the start corner, as people place them.

lance finds the arena by them: perception takes the planes of the boards for the arena's
walls and their edge for up. People put them there by hand before every match, so they
lean, stand turned and leave a gap to the wall, and perception's map with them. Both KSC
2026 runs had that (docs/calibration.md, The reflective boards).

The boards are joined by a seam along their edges in the corner and fold about it like a book,
but don't twist against each other. So there is one thing to place, the seam: where it
stands and leans, how the pair is turned about it and how far it is open. When the seam leans
towards one wall, the board there leans back and the other is rolled in its own plane.

Only what the sensors see moves. The arena's zones, scoring and labels stay where they are.
"""

from dataclasses import dataclass, replace

import numpy as np

EXACT, KSC, CARELESS = CONDITIONS = ('exact', 'ksc', 'careless')
STREAM = 744  # random stream of how the crew placed them
TIMES = {KSC: 1.0, CARELESS: 2.0}  # the spreads measured at KSC

# Along the wall away from the corner, out of the wall into the arena, and up, as columns. The
# west board's far end is north, the south one's east.
WALLS = {
    'west': np.array([[0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]]),
    'south': np.eye(3),
}


def turn(angle):
    """The rotation by an angle (rad) about the vertical, from x to y."""
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


@dataclass(frozen=True)
class Seam:
    """The boards' common edge, at their backs, and how they hang on it."""

    foot: tuple = (0.0, 0.0, 0.0)  # its lower end in the arena (m)
    lean: tuple = (0.0, 0.0)  # rad, its top towards x and y: away from the west and south walls
    heading: float = 0.0  # rad, the pair about the vertical, from x to y
    opening: float = np.pi / 2  # rad between the two boards

    @property
    def rotation(self):
        """The pair's own axes in the arena: x and y halfway between the boards, less and more
        45 degrees, and z up along the seam. The shortest way from upright, after the heading."""
        x, y = np.tan(self.lean)
        up = np.array([x, y, 1.0]) / np.sqrt(1 + x * x + y * y)
        cross = np.array([[0.0, 0.0, up[0]], [0.0, 0.0, up[1]], [-up[0], -up[1], 0.0]])
        leaning = np.eye(3) + cross + cross @ cross / (1 + up[2])
        return leaning @ turn(self.heading)

    def record(self):
        return dict(
            foot_m=[float(v) for v in self.foot],
            lean_deg=np.degrees(self.lean).tolist(),
            heading_deg=float(np.degrees(self.heading)),
            opening_deg=float(np.degrees(self.opening)),
        )


@dataclass(frozen=True)
class Board:
    """One of the two. Its own axes: along it away from the seam, out of its face, and up."""

    name: str
    size: np.ndarray  # along those axes (m)
    seam: Seam = Seam()

    @property
    def rotation(self):
        """From its own axes into the arena."""
        fold = (self.seam.opening - np.pi / 2) / 2
        side = turn(fold if self.name == 'west' else -fold) @ WALLS[self.name]
        return self.seam.rotation @ side

    @property
    def foot(self):
        """The middle of its lower back edge in the arena."""
        return self.seam.foot + self.rotation[:, 0] * self.size[0] / 2

    @property
    def corners(self):
        unit = np.indices((2, 2, 2)).reshape(3, -1).T
        return self.seam.foot + (unit * self.size) @ self.rotation.T

    @property
    def face(self):
        """The plane that the LiDAR sees: its normal, and how far it is from the origin."""
        normal = self.rotation[:, 1]
        return normal, normal @ self.foot + self.size[1]

    @property
    def pose(self):
        """Its foot, with x out of its face, y to the left of that and z up along the board."""
        _, out, up = self.rotation.T
        T = np.eye(4)
        T[:3, :3], T[:3, 3] = np.stack([out, np.cross(up, out), up], axis=1), self.foot
        return T

    def record(self):
        """As somebody measures it who stands before its wall."""
        along, out, _ = (WALLS[self.name].T @ self.rotation).T
        from_corner, off, _ = WALLS[self.name].T @ self.seam.foot
        return dict(
            name=self.name,
            lean_deg=float(np.degrees(np.arcsin(out[2]))),  # back against the wall
            turn_deg=float(np.degrees(np.arctan2(along[1], along[0]))),  # far end off the wall
            roll_deg=float(np.degrees(np.arcsin(along[2]))),  # far end up
            off_wall_m=float(off),
            along_wall_m=float(from_corner),
            size_m=self.size.tolist(),
            T_world_board=self.pose.tolist(),
        )


def place(venue, rng, condition=EXACT):
    """Both boards of a venue. rng: how the crew places them this time."""
    if condition not in CONDITIONS:
        raise ValueError(f'boards: {condition!r} is not one of {", ".join(CONDITIONS)}')
    side, thickness = venue['fiducial_side_m'], venue['fiducial_thickness_m']
    size = np.array([side, thickness, side])
    if condition == EXACT:
        return hang(size, Seam())
    lean_deg, heading_deg, opening_deg, off_m = venue['fiducial_placing']
    spreads = np.multiply([lean_deg, lean_deg, heading_deg, opening_deg], TIMES[condition])
    *lean, heading, wider = np.radians(rng.normal(0, spreads))
    seam = Seam(lean=tuple(lean), heading=heading, opening=np.pi / 2 + wider)
    off = abs(rng.normal(0, off_m * TIMES[condition], 2))
    return hang(size, clear(size, seam, off))


def hang(size, seam):
    return [Board(name, size, seam) for name in WALLS]


def clear(size, seam, off):
    """The seam so far off the two walls, or as far as the boards need, and on the floor with
    their lowest corner."""
    reach = -np.min([board.corners.min(axis=0) for board in hang(size, seam)], axis=0)
    x, y = np.maximum(off, reach[:2])
    return replace(seam, foot=(float(x), float(y), float(reach[2])))


def seen_map(boards):
    """The frame that somebody finds who takes the boards for the arena's walls and measures
    them perfectly: its rotation and origin in the arena."""
    west, south = (board.face for board in boards)
    return frame_of(west, south)


def frame_of(west, south):
    """The map from two planes (normal, distance from the origin), as perception makes it: up
    is along both. What their corner lacks of 90 degrees is shared between them."""
    (facing_east, at_west), (facing_north, at_south) = west, south
    up = np.cross(facing_east, facing_north)
    up /= np.linalg.norm(up)
    between = facing_east + facing_north
    between -= (between @ up) * up
    between /= np.linalg.norm(between)
    left = np.cross(up, between)
    x, y = (between - left) / np.sqrt(2), (between + left) / np.sqrt(2)
    floor = [0, 0, 1]
    origin = np.linalg.solve([facing_east, facing_north, floor], [at_west, at_south, 0])
    return np.stack([x, y, up], axis=1), origin


def map_errors(rotation, origin):
    """How far a map is off the arena: its tilt and heading (degrees) and corner (m)."""
    tilt = np.degrees(np.arccos(np.clip(rotation[2, 2], -1, 1)))
    heading = np.degrees(np.arctan2(rotation[1, 0], rotation[0, 0]))
    return float(tilt), float(heading), float(np.hypot(*origin[:2]))


def record(boards, condition):
    """What terrain.json says of them. seen_map: a point in it, turned and moved by this, is
    where it is in the arena."""
    rotation, origin = seen_map(boards)
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = rotation, origin
    tilt, heading, off = map_errors(rotation, origin)
    return dict(
        placed=condition,
        seam=boards[0].seam.record(),
        boards=[board.record() for board in boards],
        seen_map=dict(T_world_map=T.tolist(), tilt_deg=tilt, heading_deg=heading, off_m=off),
    )
