"""Shared ray geometry and sensor responses. Optical coordinates right, down, forward."""

import copy
from dataclasses import dataclass
from functools import cached_property
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from ..gpu import cuda_backend
from ..native import THREADS
from ..parameters import value
from ..sim.arena import REFLECTOR_ID
from ..sim.competition import POLE_ID
from ..sim.ground import CELL, rotation
from . import own_body, shaking, surface
from .lidar_errors import ERROR_CLASS, Sweep
from .tracing import LIB

# Sensor mounts in base_link, from the robot profile. Roll, pitch and yaw
# are the URDF convention, the same rotation as rotation(yaw, pitch, roll).
LIDAR = np.array(value('sensors', 'lidar_xyz_m'))
CAM = np.array(value('sensors', 'camera_xyz_m'))
LIDAR_ROLL, LIDAR_PITCH, LIDAR_YAW = value('sensors', 'lidar_rpy_rad')
LR = rotation(LIDAR_YAW, LIDAR_PITCH, LIDAR_ROLL)
CAMERA_ROLL, CAMERA_PITCH, CAMERA_YAW = value('sensors', 'camera_rpy_rad')
# The optical frame: x right, y down, z forward.
OPTICAL = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]])
CR = rotation(CAMERA_YAW, CAMERA_PITCH, CAMERA_ROLL) @ OPTICAL
SELF_OCCLUSION_BOXES = np.array(value('sensors', 'self_occlusion_boxes'), float)
# Return strength as a share of full scale, and what the readings scatter by.
INTENSITY, INTENSITY_NEAR, INTENSITY_FADE = value('sensors', 'lidar_intensity')
INTENSITY_SPREAD, INTENSITY_SPREAD_PER_M = value('sensors', 'lidar_intensity_spread')
RANGE_NOISE, RANGE_NOISE_PER_M = value('sensors', 'lidar_range_noise')
LIDAR_TABLE = Path(__file__).parent / 'data' / value('sensors', 'lidar_table')
TURN_S = 0.05
# The driver of May 2026, from which the table's times are, began a turn a third of it before
# column 0 (120 columns, less the 0.05 by which the layers' first beams scatter). Ours begins
# with column 0 (src/lidar/sick/turns).
BEFORE_COLUMN_0 = 119.95 / 360  # of a turn


def transform(R, t):
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, t
    return T


def rays136():
    angles = [
        -22.2,
        -17.2,
        -12.3,
        -7.3,
        -2.5,
        0,
        2.2,
        7,
        12.9,
        17.2,
        21.8,
        26.6,
        31.5,
        34.2,
        36.7,
        42.2,
    ]
    starts = [
        0,
        10.75,
        13.625,
        344.625,
        13.25,
        347.125,
        10,
        359.125,
        180,
        190.625,
        193.5,
        164.625,
        193.25,
        167.125,
        190,
        179.125,
    ]
    rows = []
    for i, (a, e) in enumerate(zip(starts, angles)):
        fast = i % 8 == 5
        k = np.arange(2880 if fast else 360)
        tick = k if fast else k * 8 + i % 8
        az = np.deg2rad(a - k * (0.125 if fast else 1))
        el = np.deg2rad(e)
        rows.append(
            np.c_[
                tick,
                k * 0 + i,
                np.cos(az) * np.cos(el),
                np.sin(az) * np.cos(el),
                k * 0 + np.sin(el),
            ]
        )
    beam = np.vstack(rows)
    return beam[np.argsort(beam[:, 0], kind='stable')]


def measured():
    with np.load(LIDAR_TABLE) as data:
        az, el = data['angles'].T
        b = np.c_[
            (data['time'] / TURN_S - BEFORE_COLUMN_0) % 1,
            data['layer'],
            np.cos(az) * np.cos(el),
            np.sin(az) * np.cos(el),
            np.sin(el),
        ]
        drop = data['dropout'][np.unique(data['layer'], return_inverse=True)[1]]
        return b, np.where(data['housing'] > 0, data['housing'], np.inf), drop


KSC, HOUSING, DROP = measured()
NOMINAL = rays136()
NOMINAL[:, 0] /= 2880


class Scene:
    def __init__(self, a, robot=True, outside=False, live=False):
        """Ray geometry of arena a. robot adds the sensors' simplified body;
        outside leaves out the building shell, for views from outside it;
        live cuts the walls at the terrain, for the live window, which
        needs the picture and its depth but no labels."""
        if not a.ray_geometry:
            raise ValueError('scene sensors require ray_geometry=True')
        self.a = a
        self.live = live
        self.background = (0, 0, 0)
        self.structure_key = 'live' if live else 'outside' if outside else 'inside'
        self.structure = a.env[self.structure_key]
        self.cad = None
        self.moving = None
        self.height = np.array(a.z, np.float32)
        # Rows of lo, hi, first plane, end plane, id and of normal, offset;
        # shaped even when empty, so the box stand-in can stack onto them.
        self.objects = np.array(a.geom.solids, float).reshape(-1, 9)
        self.planes = np.array(a.geom.planes, float).reshape(-1, 4)
        self.solids = len(self.objects), len(self.planes)  # the robot's boxes come after
        if robot:
            objects, planes = robot_boxes(a, len(self.planes))
            self.objects = np.vstack([self.objects, objects])
            self.planes = np.vstack([self.planes, planes])

    def without_robot(self):
        """The same scene without the robot's boxes."""
        bare = copy.copy(self)
        objects, planes = self.solids
        bare.objects, bare.planes = self.objects[:objects], self.planes[:planes]
        return bare

    @cached_property
    def labels(self):
        return self.a.labels() if not self.live else np.zeros(self.height.shape, np.uint8)

    def trace(self, origin, d, lights=None):
        d = np.ascontiguousarray(d, float)
        if d.ndim != 2 or d.shape[1] != 3 or not np.isfinite(d).all():
            raise ValueError('expected an N by 3 array of finite directions')
        if lights is not None and np.shape(lights) != (3, 3):
            raise ValueError('expected three light positions')
        o = np.ascontiguousarray(np.broadcast_to(origin, d.shape), float)
        if not np.isfinite(o).all():
            raise ValueError('expected finite ray origins')
        n = len(d)
        out = np.empty((n, 5))
        lit = np.zeros((n, 3), np.float32)  # which lamps reach each hit
        h, w = self.height.shape
        if lights is not None:
            lights = np.ascontiguousarray(lights, float)
        if cuda_backend.current():
            cuda_backend.current().trace(self, o, d, out, lights, lit)
        else:
            LIB.trace(
                w,
                h,
                len(self.objects),
                CELL,
                float(self.height.max()) + 0.001,
                self.height.ctypes.data,
                self.objects.ctypes.data,
                self.planes.ctypes.data,
                n,
                o.ctypes.data,
                d.ctypes.data,
                out.ctypes.data,
                lights.ctypes.data if lights is not None else None,
                lit.ctypes.data,
                THREADS,
                self.a.nodes.ctypes.data if len(self.a.tris) else None,
                self.a.tris.ctypes.data,
                *([x.ctypes.data for x in self.cad] if self.cad else [None] * 3),
                *([x.ctypes.data for x in self.moving] if self.moving else [None] * 2),
                *(
                    (x.ctypes.data for x in self.structure)
                    if len(self.structure[1])
                    else [None] * 2
                ),
                # Lights whose shadows are traced; the live view's Fidelity
                # drops them when frames run slow (observe's shadows).
                getattr(self, 'shadows', 3),
            )
        r = out[:, 0]
        xyz = o + d * r[:, None]
        ix = np.clip(np.rint(xyz[:, 0] / CELL).astype(int), 0, w - 1)
        iy = np.clip(np.rint(xyz[:, 1] / CELL).astype(int), 0, h - 1)
        ids = out[:, 4].astype(np.uint16)
        cls = np.where(ids >= 100, 2, ids).astype(np.uint8)
        self.materials = ids
        cls[(ids >= 8) & (ids < 100)] = 8
        cls[(ids == REFLECTOR_ID) | (ids == POLE_ID)] = 7  # structure
        ground = ids == 1
        if self.live:
            cls[ground] = 1  # plain soil: 0 is a ray that hit nothing
        else:
            cls[ground] = self.a.labels((iy[ground], ix[ground]))
        return r, xyz, out[:, 1:4], cls, np.where(ids >= 100, ids - 99, 0), lit, (iy, ix)


def robot_boxes(a, first_plane):
    """The sensors' simplified body where the robot stands: a row for each box
    and for each of its faces, as Scene.objects and planes."""
    middle = SELF_OCCLUSION_BOXES[:, :3] @ a.R.T + a.base
    half = SELF_OCCLUSION_BOXES[:, 3:] / 2
    reach = half @ abs(a.R).T
    first = first_plane + 6 * np.arange(len(half))
    objects = np.column_stack([middle - reach, middle + reach, first, first + 6, 0 * first + 8])
    normals = np.vstack([a.R.T, -a.R.T])  # of every box: the robot's axes, both ways
    offsets = -(middle @ normals.T + np.hstack([half, half]))
    planes = np.empty((len(half), 6, 4))
    planes[..., :3], planes[..., 3] = normals, offsets
    return objects, planes.reshape(-1, 4)


def firing(beams):
    """The distinct times in a sweep's table of beams, which of them each beam is
    fired at, and its direction in the robot's frame."""
    times, moment = np.unique(beams[:, 0], return_inverse=True)
    return times, moment, beams[:, 2:] @ LR.T


KSC_FIRING, NOMINAL_FIRING = firing(KSC), firing(NOMINAL)
KSC_VIEW, NOMINAL_VIEW = (own_body.View(LIDAR, table[2]) for table in (KSC_FIRING, NOMINAL_FIRING))


def fired(beams, previous, a):
    """Where each beam of a sweep (firing) starts and points, from a mount that
    moves with the robot from its previous pose to the present one, when the
    camera's picture is taken. Beams fired together share a pose."""
    R0, t0 = previous
    times, moment, directions = beams
    turned = Rotation.from_matrix(a.R @ R0.T).as_rotvec()
    R = Rotation.from_rotvec(times[:, None] * turned).as_matrix() @ R0
    origins = t0 + times[:, None] * (a.base - t0) + R @ LIDAR
    return origins[moment], np.einsum('nij,nj->ni', R[moment], directions)


def scan(scene, previous, rng, clean=False, nominal=False):
    a = scene.a
    beams = NOMINAL if nominal else KSC
    o, d = fired(NOMINAL_FIRING if nominal else KSC_FIRING, previous, a)
    if not clean:
        size = shaking.strength(shaking.drive_shares(a), shaking.BEAM_SHAKING)
        if size:
            d = d + np.cross(shaking.swing(rng, beams[:, 0], size), d)
    body = (NOMINAL_VIEW if nominal else KSC_VIEW).ranges(a)
    if body is not None:
        scene = scene.without_robot()
    elif not nominal:
        body = HOUSING  # LANCE-2 at the start of a run, beside the robot's boxes
    r, xyz, n, c, inst, _, _ = scene.trace(o, d)
    if body is not None:
        own = body < r
        r[own] = body[own]
        c[own], inst[own] = 8, 0
        xyz[own] = o[own] + d[own] * r[own, None]
    # The sensor evens out range and angle: soil and walls look alike to it.
    signal = INTENSITY + INTENSITY_NEAR * np.exp(-r / INTENSITY_FADE)
    # The corner reflector returns full intensity and is flagged for consumers.
    reflective = (scene.materials == REFLECTOR_ID) & (c == 7)
    signal[reflective] = 1.0
    if a.lidar_errors and not clean:
        measure_wrongly(a, beams, r, signal, c, inst, reflective, xyz, o, d)
    valid = (c != 0) & (r >= 0.05)
    measured = r.copy()
    if not clean:
        valid &= rng.random(len(r)) < 1 - (0.04 if nominal else DROP) * (0.8 + 0.6 * (1 - signal))
        measured += rng.normal(0, RANGE_NOISE + RANGE_NOISE_PER_M * r)
        spread = rng.normal(0, INTENSITY_SPREAD + INTENSITY_SPREAD_PER_M * r)
        signal += np.where(reflective, 0.0, spread)
    return dict(
        beam=np.flatnonzero(valid).astype(np.uint16),
        pts_mm=np.rint(beams[valid, 2:] * measured[valid, None] * 1000).astype(np.int32),
        reflective=reflective[valid],
        intensity=signal[valid].clip(0, 1).astype('f'),
        truth_xyz=xyz[valid].astype('f'),
        semantic=c[valid],
        instance=inst[valid],
    )


def reported(sweep, a):
    """A sweep's points (m) where whoever takes them for one instant puts them: as the
    sensor measured them, at the robot's pose at its end. While the robot moves they are
    skewed, since the sensor's two heads look opposite ways and take 50 ms for a turn."""
    own = sweep['pts_mm'] / 1000 @ LR.T + LIDAR
    return own @ a.R.T + a.base


def measure_wrongly(a, beams, r, signal, c, inst, reflective, xyz, o, d):
    """Put the sweep's false points (lidar_errors.py) into its returns, in place."""
    distance = np.where(c == 0, np.inf, r)
    sweep = Sweep(o, d, a.ground_at)
    wrong = a.lidar_errors.disturb(beams, distance, signal, sweep, reflective)
    r[wrong] = distance[wrong]
    xyz[wrong] = o[wrong] + d[wrong] * r[wrong, None]
    c[wrong], inst[wrong], reflective[wrong] = ERROR_CLASS, 0, False


LENS_STEPS = 257  # samples of a lens from the image's centre to its corner
STEEPEST_RAY = 1.45  # radians off the axis; no lens here sees farther


@dataclass(frozen=True)
class Lens:
    """A wide-angle lens, for a view a pinhole can't show: a ray at angle t
    from the axis lands focal * width * (t + distortion * t**3) pixels from
    the image's centre."""

    focal: float  # image widths per radian at the centre
    distortion: float

    def radius(self, angle):
        return self.focal * (angle + self.distortion * angle**3)

    def tangent(self, radius):
        """tan of the angle that lands at each radius (image widths)."""
        angles = np.linspace(0.0, STEEPEST_RAY, 1501)
        radii = self.radius(angles)
        rising = int(np.argmax(radii)) + 1  # a barrel lens folds back past here
        return np.tan(np.interp(radius, radii[:rising], angles[:rising]))

    def plane(self, width, height):
        """Each pixel's ray as (x, y) at depth 1: image right and down."""
        x = (np.arange(width) - (width - 1) / 2) / width
        y = (np.arange(height)[:, None] - (height - 1) / 2) / width
        radius = np.maximum(np.hypot(x, y), 1e-9)
        stretch = self.tangent(radius) / radius
        return x * stretch, y * stretch

    def table(self, width, height):
        """For the CUDA renderer: the radius of the image's corner, plane's
        stretch at LENS_STEPS even radii out to it, and the half extents at
        depth 1 of the pinhole view that covers the picture."""
        corner = np.hypot(width, height) / 2 / width
        radius = np.maximum(np.linspace(0.0, corner, LENS_STEPS), 1e-9)
        stretch = self.tangent(radius) / radius
        return corner, stretch, stretch.max() * np.array([0.5, 0.5 * height / width])


def pixel_angle(K, width, lens=None):
    """What a pixel in the middle of the picture spans (rad)."""
    return 1 / (lens.focal * width if lens else K[0, 0])


def intrinsics(width, height, fov):
    f = width / (2 * np.tan(np.deg2rad(fov) / 2))
    return np.array([[f, 0, (width - 1) / 2], [0, f, (height - 1) / 2], [0, 0, 1]])


def camera(scene, K, width, height, rng, clean=False, view=None, lens=None):
    """One picture: by the pinhole K, or by a Lens (then K is not used)."""
    a = scene.a
    R, o = (a.R @ CR, a.base + a.R @ CAM) if view is None else view
    light, angle = surface.lighting(a), pixel_angle(K, width, lens)
    if cuda_backend.current():
        data = cuda_backend.current().render(
            scene, K, width, height, R, o, light, angle, rng, clean, lens
        )
        return dict(**data, T_world_camera=transform(R, o), K=K, lens=lens)
    if lens is None:
        v, u = np.indices((height, width))
        d = np.c_[u.ravel(), v.ravel(), np.ones(u.size)] @ np.linalg.inv(K).T
    else:
        x, y = lens.plane(width, height)
        d = np.c_[x.ravel(), y.ravel(), np.ones(x.size)]
    norm = np.linalg.norm(d, axis=1)
    rays = d / norm[:, None] @ R.T
    r, p, n, c, inst, lit, _ = scene.trace(o, rays, light.lamps)
    pixels = surface.pixel_sizes(r, n, rays, angle)
    rgb = surface.paint(scene, o, light, p, n, rays, scene.materials, pixels, lit, THREADS)
    linear = rgb * light.exposure
    if not clean:
        shot = np.sqrt(np.maximum(linear, 0))
        linear += rng.normal(size=linear.shape) * (0.003 + 0.012 * shot)
    image = np.rint(255 * np.clip(linear, 0, 1) ** (1 / 2.2)).astype('uint8')
    image[c == 0] = scene.background
    return dict(
        rgb=image.reshape(height, width, 3),
        depth=np.where(c, r / norm, 0).astype('f').reshape(height, width),
        semantic=c.reshape(height, width),
        instance=inst.reshape(height, width),
        T_world_camera=transform(R, o),
        K=K,
        lens=lens,
    )
