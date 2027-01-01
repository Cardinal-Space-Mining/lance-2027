"""The interactive inspection camera is independent of the robot sensors.

CAD-style pivot camera, matching the Rocklabel labeler:

  left drag            orbit around the pivot (grab-the-scene direction)
  right / middle drag  pan (the ground follows the cursor)
  Ctrl or Shift + left pan
  wheel                zoom toward the point under the cursor
  double-click         move the pivot onto the clicked point; the view stays put

The camera keeps its own eye position, look direction and pivot. While it
follows LANCE those are stored relative to the robot, so the whole rig rides
along with it (and turns with it in nose-up mode).
"""

import numpy as np

LOWEST, HIGHEST = 0.035, np.pi / 2  # camera tilt below the horizon
CLOSEST = 0.12  # nearest the eye may zoom to a point
DRAG = 0.007  # radians of orbit per pixel


def size(a):
    """The arena's soil bed, width and depth in metres."""
    return np.array([a.width_m, a.height_m])


def pick(frame, x, y, width, height):
    """Unproject a canvas coordinate using the depth and pose of the displayed frame."""
    depth = frame['depth']
    u = int(np.clip((x + 0.5) * depth.shape[1] / width, 0, depth.shape[1] - 1))
    v = int(np.clip((y + 0.5) * depth.shape[0] / height, 0, depth.shape[0] - 1))
    if not depth[v, u]:
        return None
    local = np.linalg.solve(frame['K'], [u, v, 1]) * depth[v, u]
    pose = frame['T_world_camera']
    return pose[:3, :3] @ local + pose[:3, 3]


def project(frame, point, width, height):
    """Canvas pixel of a world point in the displayed frame, or None if behind the eye."""
    pose = frame['T_world_camera']
    local = pose[:3, :3].T @ (np.asarray(point, float) - pose[:3, 3])
    if local[2] <= 1e-6:
        return None
    u, v, _ = frame['K'] @ (local / local[2])
    rows, cols = frame['depth'].shape
    return (u + 0.5) * width / cols - 0.5, (v + 0.5) * height / rows - 0.5


def project_all(frame, points, width, height):
    """Pixels (u, v) of world points in the displayed frame, how far each is along the
    camera's axis, and how far the picture shows something there (inf for nothing).
    NaN for a point behind the eye or beside the picture."""
    pose, lens, (rows, cols) = frame['T_world_camera'], frame.get('lens'), frame['depth'].shape
    x, y, ahead = ((points - pose[:3, 3]) @ pose[:3, :3]).T
    with np.errstate(divide='ignore', invalid='ignore'):
        if lens:
            across = np.hypot(x, y)
            stretch = lens.radius(np.arctan2(across, ahead)) * cols / np.maximum(across, 1e-9)
            u, v = x * stretch + (cols - 1) / 2, y * stretch + (rows - 1) / 2
        else:
            u, v, _ = frame['K'] @ np.vstack([x / ahead, y / ahead, np.ones(len(x))])
        beside = (ahead < 1e-6) | (u < 0) | (v < 0) | (u > cols - 1) | (v > rows - 1)
    u, v = np.where(beside, np.nan, u), np.where(beside, np.nan, v)
    seen = np.full(len(x), np.nan)
    seen[~beside] = frame['depth'][v[~beside].round().astype(int), u[~beside].round().astype(int)]
    seen[seen == 0] = np.inf
    return (u + 0.5) * width / cols - 0.5, (v + 0.5) * height / rows - 0.5, ahead, seen


def spin(axis, angle):
    """Rotation matrix about a unit axis (Rodrigues)."""
    x, y, z = axis
    K = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + np.sin(angle) * K + (1 - np.cos(angle)) * K @ K


def turn(yaw):
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def basis(yaw, elevation):
    """Columns: screen right, screen down, look direction."""
    c, s = np.cos(yaw), np.sin(yaw)
    right = np.array([c, s, 0.0])
    forward = np.array([-s * np.cos(elevation), c * np.cos(elevation), -np.sin(elevation)])
    return np.column_stack([right, np.cross(forward, right), forward])


class Orbit:
    def __init__(self):
        # Eye and pivot live in the camera's anchor frame: the robot body
        # (following) or the world (free).
        self.eye = np.array([0.0, 0.0, 2.2])
        self.pivot = np.zeros(3)
        self.yaw = 0.0
        self.elevation = HIGHEST
        self.fov = 68.0
        self.following = True
        self.heading_lock = False
        self.zoom_goal = None
        self.zoom_anchor = None
        self.saved = None  # the view T toggles back to

    # -- frames --------------------------------------------------------------

    def frame(self, a):
        """Origin and turn of the anchor frame."""
        if not self.following:
            return np.zeros(3), np.eye(3), 0.0
        heading = a.pose[2] if self.heading_lock else 0.0
        return np.array(a.base, float), turn(heading), heading

    def world(self, a, p):
        origin, rot, _ = self.frame(a)
        return origin + rot @ p

    def local(self, a, p):
        origin, rot, _ = self.frame(a)
        return rot.T @ (np.asarray(p, float) - origin)

    def release(self, a):
        """Stop following LANCE without moving the view."""
        if not self.following:
            return
        _, _, heading = self.frame(a)
        self.eye, self.pivot = self.world(a, self.eye), self.world(a, self.pivot)
        self.yaw += heading
        self.following = self.heading_lock = False

    # -- the view ------------------------------------------------------------

    def basis(self, a):
        return basis(self.yaw + self.frame(a)[2], self.elevation)

    @property
    def distance(self):
        """Depth of the pivot along the look direction."""
        forward = basis(self.yaw, self.elevation)[:, 2]
        return max(0.05, float(forward @ (self.pivot - self.eye)))

    @distance.setter
    def distance(self, d):
        forward = basis(self.yaw, self.elevation)[:, 2]
        self.eye = self.eye + forward * (self.distance - d)

    @property
    def target(self):
        """The pivot in anchor coordinates (world coordinates when free)."""
        return self.pivot

    def center(self, a):
        """Point on the view axis at the pivot's depth."""
        R = self.basis(a)
        return self.world(a, self.eye) + R[:, 2] * self.distance

    def pivot_world(self, a):
        return self.world(a, self.pivot)

    def view(self, a):
        R = self.basis(a)
        eye = self.world(a, self.eye)
        # Never render from under the soil.
        rows, cols = a.z.shape
        i, j = np.clip(np.rint(eye[:2] * 100).astype(int), [0, 0], [cols - 1, rows - 1])
        eye[2] = max(eye[2], a.z[j, i] + 0.055)
        return R, eye, self.fov

    # -- placing the camera --------------------------------------------------

    def adopt(self, a, view, heading_lock=False):
        """Start a drag at the exact preset pose, without a jump in magnification."""
        R, eye, self.fov = view
        self.following, self.heading_lock = True, heading_lock
        self.zoom_goal = None
        _, _, heading = self.frame(a)
        self.yaw = np.arctan2(R[1, 0], R[0, 0]) - heading
        self.elevation = float(np.arcsin(np.clip(-R[2, 2], -1, 1)))
        self.eye = self.local(a, eye)
        # Orbit around the middle of LANCE, at the depth it sits in the view.
        middle = np.asarray(a.base, float) + [0.0, 0.0, 0.22]
        depth = max(0.3, float(R[:, 2] @ (middle - eye)))
        self.pivot = self.local(a, eye + R[:, 2] * depth)

    def arena(self, width, height, arena_size=(6.88, 5.0)):
        """Look straight down on the whole arena (arena_size, in metres)."""
        self.following = self.heading_lock = False
        self.zoom_goal = self.saved = None
        across, along = arena_size
        self.pivot = np.array([across / 2, along / 2, 0.0])
        self.yaw, self.elevation, self.fov = 0.0, HIGHEST, 65.0
        d = 0.55 * max(across, along * width / height) / np.tan(np.radians(self.fov / 2))
        self.eye = self.pivot - basis(self.yaw, self.elevation)[:, 2] * d

    def follow(self, a):
        """Ride along with LANCE again, looking at it from the current direction."""
        self.release(a)
        self.following, self.heading_lock = True, False
        self.zoom_goal = self.saved = None
        self.elevation = max(0.15, self.elevation)
        d = float(np.clip(self.distance, 1.25, 4.0))
        self.pivot = np.array([0.0, 0.0, 0.22])
        self.eye = self.pivot - basis(self.yaw, self.elevation)[:, 2] * d

    def behind(self, a, side=0.45, elevation=0.62, distance=3.6):
        """Ride along with LANCE from a raised rear three-quarter angle.

        `side` swings the camera off the robot's tail (radians), `elevation`
        is the tilt below the horizon. The camera follows but does not turn
        with the robot, so steering does not swing the whole picture.
        """
        self.following, self.heading_lock = True, False
        self.zoom_goal = self.saved = None
        self.fov = 60.0
        self.pivot = np.array([0.0, 0.0, 0.22])
        # Prefer straight-ish behind, but swing to the side or rise rather
        # than start outside the arena wall looking through it.
        options = [
            (sw, e)
            for sw in (side, -side, 0.9, -0.9, 1.3, -1.3, 1.7, -1.7)
            for e in (elevation, 0.8)
        ]
        for sw, e in options + [(side, 1.2)]:
            # Looking along the robot's heading means yaw = heading - 90 degrees.
            yaw = a.pose[2] - np.pi / 2 + sw
            eye = self.pivot - basis(yaw, e)[:, 2] * distance
            spot = np.asarray(a.base[:2]) + eye[:2]
            if ((spot > 0.15) & (spot < size(a) - 0.15)).all():
                break
        self.yaw, self.elevation, self.eye = yaw, e, eye

    def focus(self, a, point):
        """Move the pivot onto a world point. The eye and look direction stay put."""
        self.release(a)
        self.zoom_goal = None
        self.pivot = np.array(point, float)

    def top_down(self, a):
        """Look straight down at the pivot; call again to go back."""
        if self.saved is not None:
            self.eye, self.pivot, self.yaw, self.elevation, self.following, self.heading_lock = (
                self.saved
            )
            self.saved = None
            return False
        self.zoom_goal = None
        self.saved = (
            self.eye.copy(),
            self.pivot.copy(),
            self.yaw,
            self.elevation,
            self.following,
            self.heading_lock,
        )
        d = float(np.linalg.norm(self.pivot - self.eye))
        self.elevation = HIGHEST
        self.eye = self.pivot + [0.0, 0.0, d]
        return True

    # -- mouse and keys ------------------------------------------------------

    def rotate(self, a, dx, dy):
        """Orbit the eye around the pivot. Dragging moves the scene with the cursor."""
        self.saved = None
        dyaw = -dx * DRAG
        rise = float(np.clip(self.elevation + dy * DRAG, LOWEST, HIGHEST)) - self.elevation
        offset = turn(dyaw) @ (self.eye - self.pivot)
        self.yaw += dyaw
        # Tilting up by `rise` is a turn of -rise about the screen-right axis.
        offset = spin(basis(self.yaw, self.elevation)[:, 0], -rise) @ offset
        self.elevation += rise
        self.eye = self.pivot + offset

    def shift(self, a, delta):
        """Translate eye and pivot together, keeping the pivot over the arena."""
        self.release(a)
        self.saved = None
        delta = np.asarray(delta, float).copy()
        goal = self.pivot + delta
        goal[:2] = np.clip(goal[:2], [0, 0], size(a))
        goal[2] = np.clip(goal[2], -0.35, 2.5)
        delta = goal - self.pivot
        self.pivot = goal
        self.eye = self.eye + delta

    def pan(self, a, dx, dy, width):
        """Grab the ground at the pivot's depth and drag it with the cursor."""
        R = self.basis(a)
        scale = 2 * self.distance * np.tan(np.radians(self.fov / 2)) / width
        right = R[:, 0]
        ahead = np.array([-right[1], right[0], 0.0])
        # Looking at a slant, a pixel of vertical motion covers more ground.
        stretch = 1 / max(0.3, np.sin(self.elevation))
        self.shift(a, scale * (dy * stretch * ahead - dx * right))

    def move(self, a, keys, dt):
        speed = (3.0 if 'shift_l' in keys or 'shift_r' in keys else 1.0) * dt
        right = self.basis(a)[:, 0]
        ahead = np.array([-right[1], right[0], 0.0])
        direction = (('l' in keys) - ('j' in keys)) * right + (
            ('i' in keys) - ('k' in keys)
        ) * ahead
        direction[2] = ('u' in keys) - ('o' in keys)
        self.shift(a, direction * speed)

    def zoom(self, a, factor, anchor=None):
        """Scale the eye's offset from a world point (the pivot when none is given)."""
        self.saved = None
        point = self.pivot if anchor is None else self.local(a, anchor)
        offset = self.eye - point
        length = float(np.linalg.norm(offset))
        if length < 1e-9:
            return
        factor = float(np.clip(factor, CLOSEST / length, 12.0 / length))
        self.eye = point + offset * factor

    def request_zoom(self, factor, anchor=None):
        """Queue a zoom that eases in over a few frames."""
        start = 1.0 if self.zoom_goal is None else self.zoom_goal
        self.zoom_goal = start * factor
        self.zoom_anchor = anchor

    def advance_zoom(self, a, dt):
        if self.zoom_goal is None:
            return False
        remaining = np.log(self.zoom_goal)
        step = remaining if abs(remaining) < 0.002 else remaining * (1 - np.exp(-18 * dt))
        self.zoom(a, np.exp(step), self.zoom_anchor)
        self.zoom_goal = np.exp(remaining - step)
        if abs(remaining - step) < 1e-9:
            self.zoom_goal = None
        return True
