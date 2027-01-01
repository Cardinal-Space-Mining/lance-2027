"""The cameras mounted in a venue's arena, which the driver sees the match by.

A venue file (lunasim/arenas/) lists them under `cameras`: where each hangs,
where it looks and its lens. KSC's were fitted to the 2026 broadcast
(docs/driving.md, "The arena's cameras"). The corner cameras are fixed and
strongly wide-angle; the overhead one pans, tilts and zooms after the robot.
"""

import numpy as np

from ..sim import arena_cad
from .observer import observe
from .scene import Lens

# How the overhead camera's operator frames the robot.
PTZ_DEAD_ZONE_M = 0.45  # it may wander this far from the middle first
PTZ_LAG_S = 0.8  # then the camera catches up over about this long
PTZ_ZOOM_DEG = (12.0, 75.0)  # narrowest and widest view across
STEEPEST = np.radians(89.0)


def look(yaw, pitch, roll=0.0):
    """Camera axes (columns: image right, image down, forward) from a yaw
    about z, a pitch below the horizon and a roll about the view axis."""
    cy, sy, cp, sp = np.cos(yaw), np.sin(yaw), np.cos(pitch), np.sin(pitch)
    forward = np.array([cy * cp, sy * cp, -sp])
    right = np.array([sy, -cy, 0.0])
    down = np.cross(forward, right)
    c, s = np.cos(roll), np.sin(roll)
    return np.column_stack([c * right + s * down, c * down - s * right, forward])


class ArenaCamera:
    """One camera of the venue file, fixed or following the robot (ptz)."""

    def __init__(self, spec):
        self.name, self.label = spec['name'], spec['label']
        self.eye = np.array(spec['eye_m'], float)
        self.lens = Lens(spec['focal'], spec['distortion'])
        self.yaw, self.pitch, self.roll = np.radians(spec['yaw_pitch_roll_deg'])
        self.follows = spec.get('follows_robot', False)
        self.fov = spec.get('fov_deg')
        self.target = None  # the point on the ground a following camera aims at
        self.steered = False  # aimed by hand until follow() is called

    def follow(self):
        self.steered, self.target = False, None

    def track(self, a, dt):
        """Pan and tilt after the robot as an operator would: only once it is
        out of the middle of the picture, and without snapping."""
        if not self.follows or self.steered:
            return False
        robot = np.append(a.pose[:2], 0.15)
        if self.target is None:
            self.target = robot
        offset = robot - self.target
        distance = float(np.linalg.norm(offset))
        excess = max(0.0, distance - PTZ_DEAD_ZONE_M)
        if excess:
            self.target = self.target + offset / distance * excess * -np.expm1(-dt / PTZ_LAG_S)
        x, y, z = self.target - self.eye
        aim = np.arctan2(y, x), min(STEEPEST, np.arctan2(-z, np.hypot(x, y)))
        moved = abs(aim[0] - self.yaw) + abs(aim[1] - self.pitch) > 1e-4
        self.yaw, self.pitch = aim
        return moved

    def steer(self, right, down):
        """Pan and tilt by hand (radians); no use on a fixed camera."""
        if self.follows:
            self.steered = True
            self.yaw -= right
            self.pitch = float(np.clip(self.pitch + down, 0.0, STEEPEST))

    def zoom(self, factor):
        if self.follows:
            self.fov = float(np.clip(self.fov * factor, *PTZ_ZOOM_DEG))

    def capture(self, a, width, height, **options):
        """The camera's picture of arena a (observer.observe's options)."""
        optics = self.fov if self.follows else self.lens
        view = look(self.yaw, self.pitch, self.roll), self.eye, optics
        return observe(a, width, height, view=view, **options)


def read(venue):
    return arena_cad.read_venue(venue).get('cameras', [])


def cameras(a):
    """The cameras of arena a's venue, in the order the views cycle through;
    none where nobody has measured them (UCF)."""
    return [ArenaCamera(spec) for spec in read(a.venue)]


def known():
    """Every venue's cameras, for a menu shown before there is an arena."""
    specs = [spec for name in arena_cad.names() for spec in read(name)]
    return [ArenaCamera(spec) for spec in specs]
