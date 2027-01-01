"""External observer cameras and a procedural articulated LANCE display model."""

import numpy as np

from ..parameters import value
from ..robot import moving_cad, robot_cad
from ..sim.belts import AXLES, SIDES
from ..sim.ground import rotation
from ..sim.mechanism import PIVOT
from .scene import Lens, Scene, camera, intrinsics

# Each box is described by six half spaces. All poses use the physical chassis.
BASIS = np.vstack([np.eye(3), -np.eye(3)])


def vehicle(scene):
    a = scene.a
    objects, planes = [], []
    first = len(scene.planes)

    def add(center, size, material, pitch=0, wheel=False):
        nonlocal first
        r = a.R if not pitch else a.R @ rotation(0, pitch)
        origin = a.base + a.R @ center
        half = np.asarray(size) * 0.5
        extent = abs(r) @ half
        if wheel:
            t = np.arange(12) * np.pi / 6
            normals = (
                np.vstack((np.column_stack([np.cos(t), np.zeros(12), np.sin(t)]), BASIS[[1, 4]]))
                @ r.T
            )
            support = np.r_[np.full(12, half[0] * 0.966), half[1], half[1]]
        else:
            normals = BASIS @ r.T
            support = np.tile(half, 2)
        objects.append(
            [*(origin - extent), *(origin + extent), first, first + len(normals), material]
        )
        planes.append(np.column_stack([normals, -support - normals @ origin]))
        first += len(normals)

    # Dark running gear, alloy rails, orange guards, red rear markers.
    for *center, sx, sy, sz, material in value('procedural', 'chassis_boxes'):
        add(tuple(center), (sx, sy, sz), material)
    belt_x, belt_z, *belt_size, belt_material = value('procedural', 'belt_box')
    rail_x, rail_y, rail_z, *rail_size, rail_material = value('procedural', 'side_rail')
    for k, y in enumerate(SIDES):
        add((belt_x, y, belt_z), tuple(belt_size), belt_material)
        for u, offset in zip(AXLES, a.chassis.offset[k]):
            for z, *size, material, wheel in value('procedural', 'station_parts'):
                add((u, y, z + offset), tuple(size), material, wheel=bool(wheel))
        side = np.sign(y)
        add((rail_x, side * rail_y, rail_z), tuple(rail_size), rail_material)
    # The lightweight model uses the same hinge, lift and parcel state.
    angle = a.rig.angle
    upper = rotation(0, angle)

    def mounted(center, size, material, pitch=0):
        add(PIVOT + upper @ center, size, material, angle + pitch)

    *floor_center, fx, fy, fz, floor_material = value('procedural', 'hopper_floor')
    mounted(tuple(floor_center), (fx, fy, fz), floor_material)
    for side in [-1, 1]:
        for x, y, z, *size, material, pitch in value('procedural', 'hopper_side_boxes'):
            mounted((x, side * y, z), tuple(size), material, pitch)
    *front_center, fx, fy, fz, front_material = value('procedural', 'hopper_front')
    mounted(tuple(front_center), (fx, fy, fz), front_material)
    if a.rig.cover:
        *cover_center, cx, cy, cz, cover_material = value('procedural', 'hopper_cover')
        mounted(tuple(cover_center), (cx, cy, cz), cover_material)
    *hinge, drop, gx, gy, gz, gate_material = value('procedural', 'gate')
    gate = np.array(hinge) + rotation(0, a.rig.door.angle) @ [0, 0, drop]
    mounted(gate, (gx, gy, gz), gate_material, a.rig.door.angle)
    scene.moving = moving_cad.build(a, None, a.base, a.R @ upper, False)
    for *center, sx, sy, sz, material in value('procedural', 'mast_boxes'):
        add(tuple(center), (sx, sy, sz), material)
    scene.objects = np.vstack([scene.objects, objects])
    scene.planes = np.vstack([scene.planes, *planes])


def preset(a, follow=False, span=3.0):
    """North-up perspective from above or a stabilized rear three-quarter chase camera."""
    x, y, yaw = a.pose
    if follow:
        target = np.array([x + 0.16 * np.cos(yaw), y + 0.16 * np.sin(yaw), a.base[2] + 0.17])
        eye = a.base + rotation(yaw) @ [-1.38, -0.97, 1.05]
        eye[:2] = np.clip(eye[:2], [0.08, 0.08], [a.width_m - 0.08, a.height_m - 0.08])
        eye[2] += max(0, 1.7 - np.linalg.norm(eye[:2] - target[:2]))
        forward = target - eye
        forward /= np.linalg.norm(forward)
        right = np.cross(forward, [0, 0, 1])
        right /= np.linalg.norm(right)
        R = np.column_stack([right, np.cross(forward, right), forward])
        fov = np.degrees(2 * np.arctan(span / 4.13))
    else:
        eye = np.array([x, y, 2.42])
        R = np.diag([1.0, -1.0, -1.0])
        fov = np.degrees(2 * np.arctan(span / (2 * eye[2])))
    return R, eye, fov


BACKDROP = (20, 30, 41)  # what a view from outside shows past the arena


def observe(
    a,
    width,
    height,
    follow=False,
    span=3.0,
    preview=False,
    view=None,
    live=False,
    shadows=3,
    cad=True,
):
    """An external view of arena a. shadows (of 3 lights) and cad (the CAD
    robot, else the box stand-in) let the live window cut detail. view is the
    camera's axes, its position and its horizontal field of view (deg) or a
    Lens."""
    R, eye, optics = preset(a, follow, span) if view is None else view
    lens = optics if isinstance(optics, Lens) else None
    K = None if lens else intrinsics(width, height, optics)
    # A view from outside the arena sees in through the building's walls; the
    # live window cuts them at the terrain (Scene's live).
    scene = Scene(a, robot=False, outside=view is not None, live=live)
    scene.preview = preview
    scene.shadows = shadows
    if view is not None:
        scene.background = BACKDROP
    if not (cad and robot_cad.attach(scene)):
        vehicle(scene)
    frame = camera(scene, K, width, height, None, clean=True, view=(R, eye), lens=lens)
    return frame
