"""Run a belt command sequence and save synchronized training data."""

import argparse
import json
import time
from pathlib import Path

import numpy as np
from PIL import Image
from scipy.spatial.transform import Rotation

from .. import SCENARIO_DIR, __version__, parameters
from ..gpu import cuda_backend
from ..sensors.observer import observe
from ..sensors.scene import (
    CAM,
    CR,
    KSC,
    LIDAR,
    LR,
    NOMINAL,
    Scene,
    camera,
    intrinsics,
    scan,
    transform,
)
from ..sim import boards
from ..sim.arena import CLASSES, Arena
from ..sim.competition import DURATION
from ..sim.ground import CELL
from ..terrain import layout
from .formats import RUN_FORMAT, RUN_FORMAT_VERSION
from .truth import Scorecard


def write(path, data):
    path.write_text(json.dumps(data, indent=2))


def save_soil(a, path):
    """The bed as it is, with where each kind of moved soil came to rest."""
    np.savez_compressed(
        path,
        z=a.z,
        loose=a.loose,
        semantic=a.labels(),
        fixed=a.fixed,
        damage_m=a.damage,
        returned_m=a.returned,
        **{f'deposit_{name}_m': field for name, field in a.deposits.items()},
    )


def environment(a, out):
    env = out / 'env'
    env.mkdir()
    (out / 'dump').mkdir()
    (out / 'frames').mkdir()
    a.initial.astype('<f4').tofile(env / 'heightfield.f32')
    rocks = []
    for i, (style, parts) in enumerate(a.rocks):
        name = f'rock_{i + 1}.obj'
        with (env / name).open('w') as f:
            start = 1
            for points, faces in parts:
                np.savetxt(f, points, fmt='v %.8f %.8f %.8f')
                np.savetxt(f, faces + start, fmt='f %d %d %d')
                start += len(points)
        rock = dict(mesh=name, x=0, y=0, z=0, yaw=0, style=str(style))
        if a.bodies:
            # What raw.npz's rock_pose turns the mesh about (rocks.contact_model = push).
            rock['pivot'] = [a.bodies[i].x, a.bodies[i].y]
        rocks.append(rock)
    ny, nx = a.z.shape
    write(
        env / 'terrain.json',
        dict(
            rocks=rocks,
            craters=a.pits,
            bounds=[0, 0, a.width_m, a.height_m],
            bed=a.measured,
            regions=a.regions,
            groundwork=a.groundwork,
            stones=a.stones.record() if a.stones else [],
            reflectors=boards.record(a.boards, a.boards_placed) if a.boards else None,
            heightfield=dict(x0=0, y0=0, nx=nx, ny=ny, resolution=CELL, file='heightfield.f32'),
        ),
    )
    write(env / 'crater_outlines.json', a.outlines)
    if a.layout is not None:
        # The generator's ground truth (docs/layouts.md).
        write(env / 'layout.json', layout.terrain_record(a.layout))


def expand_commands(plan, seconds, competition):
    commands = []
    for duration, left, right, cut, dump in plan['commands']:
        if not (0 < duration and max(abs(left), abs(right)) <= 0.6 and 0 <= cut <= 0.25):
            raise ValueError('check duration, belt speeds and cutter depth')
        commands.extend([(left, right, cut, dump)] * round(duration * 20))
    if seconds:
        commands = commands[: round(seconds * 20)]
    if competition:
        commands = commands[: int(DURATION * 20)]
    if not commands:
        raise ValueError('empty command list')
    return commands


def simulate(args):
    plan = json.loads(args.plan.read_text())
    a = Arena.from_plan(args.seed, plan, **args.scene_options)
    commands = expand_commands(plan, args.seconds, a.match)
    out = args.out.resolve()
    out.mkdir(parents=True)
    environment(a, out)
    scorecard = Scorecard(a)
    K = intrinsics(args.width, args.height, args.fov)
    lidar_rng, cam_rng = [np.random.default_rng([args.seed, i]) for i in (1, 2)]
    scans, poses, frames, metrics, rock_poses = [], [], [], [], []
    start = time.monotonic()
    for i in range(len(commands) + 1):
        prev = a.R, a.base
        blocked = a.step(*commands[i - 1]) if i else False
        if i:
            scorecard.update(blocked)
        scene = Scene(a)
        scans.append(scan(scene, prev, lidar_rng, args.clean, args.nominal))
        poses.append(np.r_[a.base, Rotation.from_matrix(a.R).as_quat()])
        rock_poses.append([[body.x, body.y, body.yaw, body.dz] for body in a.bodies])
        t = i / 20
        metrics.append(
            [
                t,
                *a.pose,
                a.hopper,
                float(blocked),
                a.soft,
                a.mass() - a.original_mass,
                a.base[2],
                *np.arctan(a.grade),
                a.chassis.speed,
                a.chassis.vertical_accel,
                *a.chassis.forces.sum(axis=1),
                a.chassis.body_load,
                a.rig.angle,
                a.rig.belt,
                a.rig.airborne_kg,
                a.rig.delivered,
                a.ladder.buckets.sum(),
                a.ladder.dug_kg,
                a.ladder.spill_kg,
                a.ladder.overflow_kg,
                a.ladder.load.forward_n,
                a.ladder.load.upward_n,
                a.ladder.load.torque_nm,
                a.ladder.load.current_a,
                int(a.ladder.load.stalled),
                a.rig.load_l,
                a.rig.bin.capacity_l,
                a.ladder.volumes.sum() * 1000,
                a.rig.airborne_m3 * 1000,
                a.ladder.thrown_kg,
                a.rig.delivered_l,
                a.chassis.cutter_load,
                a.power.voltage,
                a.power.supply_a,
                a.power.chain.velocity,
                a.power.mean_a,
                a.power.peak_a,
                a.power.chain.temperature,
                a.power.left.current,
                a.power.right.current,
                a.power.left.temperature,
                a.power.right.temperature,
                *a.shear.force,
                a.ladder.recut_kg,
                a.rig.rear_spill_kg,
            ]
        )
        if i % args.camera_stride == 0 or i == len(commands):
            data = camera(scene, K, args.width, args.height, cam_rng, args.clean)
            name = f'{i:06d}'
            image = Image.fromarray(data.pop('rgb'))
            image.save(out / 'frames' / f'{name}.png', compress_level=2)
            np.savez_compressed(out / 'frames' / f'{name}.npz', **data, scan_index=i, time=t)
            if args.observers and (i % 10 == 0 or i == len(commands)):
                for follow, angle in [(False, 'overhead'), (True, 'chase')]:
                    view = observe(a, 480, 300, follow)
                    Image.fromarray(view['rgb']).save(
                        out / 'frames' / f'{name}_{angle}.jpg', quality=91
                    )
            frames.append(i)
        if i % 10 == 0 or i == len(commands):
            a.z.astype('<f4').tofile(out / 'dump' / f'z_{i * 50}.f32')
        if i % 40 == 0 or i == len(commands):
            print(progress_line(i, len(commands), a.hopper, time.monotonic() - start), flush=True)
    times = np.arange(len(scans)) / 20
    arrays = {k: np.concatenate([s[k] for s in scans]) for k in scans[0]}
    np.savez(
        out / 'raw.npz',
        **arrays,
        pose=poses,
        pose_t=times,
        scan_t=times,
        scan_ptr=np.cumsum([0] + [len(s['beam']) for s in scans]),
        beams=NOMINAL if args.nominal else KSC,
        T_base_lidar=transform(LR, LIDAR),
        T_base_camera=transform(CR, CAM),
        format_version=np.int32(RUN_FORMAT_VERSION),
        **({'rock_pose': np.array(rock_poses)} if a.bodies else {}),
    )
    save_soil(a, out / 'soil.npz')
    write(out / 'truth.json', scorecard.report())
    if a.match:
        write(out / 'score.json', a.match.report(a))
        # The simulated before/after LiDAR surveys behind the berm score.
        np.savez_compressed(
            out / 'berm_scans.npz',
            xy_m=a.match.origins[:, :2].reshape(*a.match.weights.shape, 2),
            area_m2=a.match.weights,
            before_m=a.match.before,
            after_m=a.match.after,
        )
    np.savetxt(
        out / 'physics.csv',
        metrics,
        delimiter=',',
        header='time,x,y,yaw,hopper_kg,blocked,soft,mass_error_kg,z,nose_rad,roll_rad,speed_mps,vertical_mps2,left_N,right_N,hull_N,hopper_rad,belt_m,airborne_kg,unloaded_kg,ladder_kg,dug_kg,spill_kg,overflow_kg,drag_N,lift_N,trencher_Nm,trencher_A,trencher_stalled,hopper_l,capacity_l,ladder_l,airborne_l,thrown_kg,unloaded_l,applied_lift_N,bus_V,supply_A,trencher_rps,trencher_mean_A,trencher_peak_A,trencher_C,left_A,right_A,left_C,right_C,left_shear_N,right_shear_N,recut_kg,rear_spill_kg',
    )
    write(
        out / 'run.json',
        dict(
            format=RUN_FORMAT,
            format_version=RUN_FORMAT_VERSION,
            lunasim_version=__version__,
            seed=args.seed,
            env_dir='env',
            env=str(out / 'env'),
            duration=times[-1],
            plan=plan,
            device=cuda_backend.current().name if cuda_backend.current() else 'CPU',
            robot=parameters.ROBOT,
            lance_config=str(parameters.LANCE_TF_PATH) if parameters.LANCE_TF_PATH else None,
            parameters=parameters.resolved(),
            parameters_overridden=parameters.overridden(),
            frames=frames,
            classes=CLASSES,
            clean=args.clean,
            nominal=args.nominal,
            width=args.width,
            height=args.height,
            hfov=args.fov,
        ),
    )
    print(out, 'max mass error kg', np.max(np.abs(np.array(metrics)[:, 7])))


def progress_line(tick, num_ticks, hopper_kg, elapsed_s):
    """Simulated time of the total, hopper load, wall time and an estimate of what is left."""
    sim_s, total_s = tick / 20, num_ticks / 20
    fraction = tick / num_ticks if num_ticks else 1.0
    line = (
        f'{sim_s:6.2f} / {total_s:.2f} s ({fraction:4.0%})   hopper {hopper_kg:5.2f} kg   '
        f'elapsed {elapsed_s:.1f} s'
    )
    if 0 < tick < num_ticks:
        line += f'   about {elapsed_s * (num_ticks - tick) / tick:.0f} s left'
    return line


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('out', type=Path)
    p.add_argument('--seed', type=int, default=7)
    p.add_argument('--plan', type=Path, default=SCENARIO_DIR / 'cycle.json')
    p.add_argument('--seconds', type=float)
    p.add_argument('--width', type=int, default=640)
    p.add_argument('--height', type=int, default=360)
    p.add_argument('--fov', type=float, default=90)
    p.add_argument('--camera-stride', type=int, default=4)
    p.add_argument('--clean', action='store_true')
    p.add_argument('--nominal', action='store_true')
    p.add_argument('--observers', action='store_true', help='Include external views in replay')
    p.add_argument('--cpu', action='store_true')
    layout.add_arguments(p)
    layout.add_lidar_errors(p)
    args = p.parse_args(argv)
    args.scene_options = layout.start_options(args, p)
    if min(args.width, args.height, args.camera_stride) < 1 or not 0 < args.fov < 180:
        p.error('invalid camera parameters')
    if args.seconds is not None and args.seconds < 0.05:
        p.error('minimum duration is .05 seconds')
    if not args.plan.exists() and (SCENARIO_DIR / args.plan).exists():
        args.plan = SCENARIO_DIR / args.plan
    if args.out.exists():
        p.error('choose a fresh output directory')
    cuda_backend.configure(args.cpu)
    simulate(args)


if __name__ == '__main__':
    main()
