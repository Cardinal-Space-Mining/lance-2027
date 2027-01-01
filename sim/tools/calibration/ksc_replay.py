"""Replay KSC motor setpoints on a persistent deformable bed at 20 Hz."""

import argparse
from pathlib import Path

import numpy as np
from ksc_eval import START, handoff
from scipy.ndimage import distance_transform_edt, gaussian_filter
from scipy.spatial.transform import Rotation

from lunasim.sim.arena import Arena
from lunasim.sim.chassis import METRES_PER_MOTOR_REV
from lunasim.sim.excavation import DEADZONE, LIMIT
from lunasim.sim.ground import X, Y
from lunasim.sim.mechanism import DEPTH_OFFSET, DEPTH_SLOPE, MAX_DEPTH, Tools
from lunasim.sim.motors import MotorBank

DT = 0.05

# Ground within this distance of the robot's middle may have been changed by it.
REACH_M = 0.75
BED_LAYERS = 'z', 'loose', 'tracks', 'damage', 'returned', 'repose'
MOTORS = ('track_left', 'track_right', 'hopper_act', 'trencher', 'hopper_belt')


def thermal_faults(records, t):
    """Hold active controller faults independently. Sticky bits persist after recovery."""
    flags = np.zeros((len(t), 2), bool)
    for side, name in enumerate(MOTORS[:2]):
        events = [
            (stamp, ' device_temp_fault=True' in msg)
            for stamp, topic, msg in records
            if topic == f'/lance/{name}/faults'
        ]
        if events:
            stamps, active = zip(*events)
            i = np.searchsorted(stamps, t, 'right') - 1
            flags[:, side] = (i >= 0) & np.asarray(active)[i]
    return flags


def load(root, run):
    data = handoff(root, run, events=True)
    start = START[run]
    ob = data['tf_odom_base']
    end = min(
        1800 if run == 'r1' else 1200,
        ob[-1, 0] - start,
        *(data[k + '_ctrl'][-1, 0] - start for k in MOTORS),
    )
    t = start + np.arange(int(end / DT) + 1) * DT
    # In these two bags map->odom is a static registration, repeated at 1 Hz.
    mo = data['tf_map_odom']
    if not np.allclose(mo[:, 2:], mo[0, 2:]):
        raise ValueError('Changing registration')
    rot = Rotation.from_quat(mo[0, 5:9])
    origin = mo[0, 2:5]
    xyz = rot.apply(ob[:, 2:5]) + origin
    ypr = (rot * Rotation.from_quat(ob[:, 5:9])).as_euler('ZYX')
    values = np.c_[xyz[:, :2], np.unwrap(ypr[:, 0]), xyz[:, 2], -ypr[:, 1], ypr[:, 2]]
    ref = np.column_stack([np.interp(t, ob[:, 0], v) for v in values.T])
    ctrl = []
    for k in MOTORS:
        c = data[k + '_ctrl']
        j = np.searchsorted(c[:, 0], t[:-1], 'right') - 1
        # Mode 15 is neutral. Do not interpolate commands through a stop.
        ctrl.append(np.where((j >= 0) & (c[j, 1] == 2) & (t[:-1] - c[j, 0] < 0.25), c[j, 2], 0.0))
    measured = []
    for k in MOTORS:
        m = data[k + '_info']
        measured.append(np.interp(t[1:], m[:, 0], m[:, 2 if k == 'hopper_act' else 3]))
    return (
        ref,
        np.column_stack(ctrl),
        np.column_stack(measured),
        rot.as_matrix(),
        origin,
        thermal_faults(data['faults'], t[:-1]),
    )


def tiles(folder, lo, hi, R, origin):
    for t in range(int(np.ceil(lo / 5)) * 5, int(hi) - 4, 5):
        path = folder / f'{t}.npz'
        if not path.exists():
            continue
        with np.load(path) as tile:
            k = tile['cell']
            xy = (np.c_[k % tile['size'], k // tile['size']] + 0.5) * tile['cell_m'] + tile[
                'origin_xy'
            ]
            xyz = np.c_[xy, tile['z_mm'] * 0.001] @ R.T + origin
            x, y, z = xyz.T
            good = (
                (tile['count'] >= 2)
                & (x > 0.04)
                & (x < 6.84)
                & (y > 0.04)
                & (y < 4.96)
                & (abs(z) < 0.30)
            )
            yield xyz[good]


def scans(folder, R, origin, end):
    for t in range(-60, int(end) - 4, 5):
        for points in tiles(folder, t, t + 5, R, origin):
            if len(points):
                yield t + 5, points


def level(folder, R, origin, path):
    """The transform with the bed level and the start zone at zero. The map's
    frame takes the tilt the robot started with: 5 degrees in run 1."""
    slope = np.zeros(3)
    for _ in range(3):
        flat = R.copy()
        flat[2] -= slope[:2] @ R[:2]
        base = origin - [0.0, 0.0, slope[:2] @ origin[:2] + slope[2]]
        bed = np.vstack([p for _, p in scans(folder, flat, base, len(path) * DT)])
        cells = np.rint(bed[:, :2] * 4).astype(int)
        cells, index = np.unique(cells, axis=0, return_inverse=True)
        heights = np.array([np.median(bed[index == k, 2]) for k in range(len(cells))])
        design = np.c_[cells / 4, np.ones(len(cells))]
        weight = np.ones(len(cells))
        # Least absolute deviations: the pit, craters and boulders don't count.
        for _ in range(30):
            fit = np.linalg.lstsq(design * weight[:, None], heights * weight, rcond=None)[0]
            weight = 1 / np.sqrt(np.maximum(abs(heights - design @ fit), 0.005))
        slope += fit
    start = np.hypot(*(bed[:, :2] - path[0, :2]).T) < REACH_M
    base[2] -= np.median(bed[start, 2])
    return flat, base


def initial(folder, R, origin, path):
    """Elevation before the robot changed it. Little of the bed was scanned
    before the start (2% of it in run 1), so each part is taken from the scans
    up to when the robot (path: x, y, ... every tick) first came near it.
    Ground only seen afterwards is filled in from those scans, smoothed."""
    count = np.zeros((2, *X.shape))
    height = count.copy()
    reached = np.full(X.shape, False)
    done = 0
    for end, points in scans(folder, R, origin, len(path) * DT):
        # What the robot reaches by the end of this scan is no longer its start.
        for tick in range(done, round(end / DT), 10):
            x, y = path[min(tick, len(path) - 1), :2]
            reached |= np.hypot(X - x, Y - y) < REACH_M
            done = tick + 10
        x, y, z = points.T
        cells = np.rint(y * 100).astype(int), np.rint(x * 100).astype(int)
        cells = (reached[cells].astype(int), *cells)
        np.add.at(count, cells, 1.0)
        np.add.at(height, cells, z)

    def smooth(h, w, sigma):
        return gaussian_filter(h, sigma) / np.maximum(gaussian_filter(w, sigma), 1e-8)

    seen = distance_transform_edt(count[0] == 0)
    fill = smooth(height.sum(axis=0), count.sum(axis=0), 15)
    share = np.clip((17 - seen) / 10, 0, 1)
    return smooth(height[0], count[0], 4) * share + fill * (1 - share)


def actuate(ctrl, initial_pos, run, tuned):
    act, trench, belt = ctrl.T[2:]
    tracks = ctrl[:, :2].copy()
    if tuned:
        # Mean closed-loop velocity deficit inferred from rolling, nonstalled intervals.
        tracks = np.sign(tracks) * np.maximum(0.0, abs(tracks) * 0.995 - 1.0)
    pos = np.empty(len(act))
    value = initial_pos
    for i, u in enumerate(act):
        value = np.clip(value + u * DT * (0.075 if run == 'r1' else 0.114), 0.05, 0.96)
        # During assisted mining the lowering command cuts out at its
        # target. Re-reference there rather than integrating bias indefinitely.
        if tuned and i and trench[i] > 100 and act[i - 1] < -0.2 and abs(u) < 0.1 and value < 0.32:
            value = 0.10
        pos[i] = value
    cut = np.where(trench >= DEADZONE, np.clip(DEPTH_OFFSET + DEPTH_SLOPE * pos, 0, MAX_DEPTH), 0.0)
    return np.c_[tracks * METRES_PER_MOTOR_REV, cut, belt, pos]


def predict(ctrl, initial_position, run, thermal=None):
    """20 Hz simulation feedback, [position, speed, stator current] per motor."""
    bank = MotorBank(run, initial_position)
    output = np.empty((len(ctrl), len(MOTORS), 3))
    for k, command in enumerate(ctrl):
        disabled = (False,) * 5 if thermal is None else (*thermal[k], False, False, False)
        state = bank.step(command, DT, disabled=disabled)
        output[k] = [(m.position, m.velocity, m.current_a) for m in state]
    return output


def replay(
    root,
    maps,
    out,
    run,
    tuned=True,
    anchor=0,
    seconds=None,
    feedback=False,
    faults=False,
    motor_model=False,
):
    if anchor < 0 or not np.isclose(anchor / DT, round(anchor / DT)):
        raise ValueError('Anchor must be a nonnegative multiple of 0.05 s')
    if seconds is not None and seconds < DT:
        raise ValueError('Replay must last at least one tick')
    if motor_model and (feedback or not tuned):
        raise ValueError('Choose just one of motor model, measured feedback and baseline')
    if feedback and faults:
        raise ValueError('Use either the controller faults or measured motors')
    if out.exists():
        raise FileExistsError(out)
    ref, ctrl, observed, R, origin, thermal = load(root, run)
    predicted = None
    bank = MotorBank(run, observed[0, 2]) if motor_model else None
    speeds = ctrl[:, 3]
    if bank:
        predicted = np.empty((len(ctrl), len(MOTORS), 3))
        cmd = np.empty_like(ctrl)
    elif feedback:
        inputs = observed
        speeds = inputs[:, 3]
        pos = inputs[:, 2]
        cut = np.where(
            inputs[:, 3] >= DEADZONE, np.clip(DEPTH_OFFSET + DEPTH_SLOPE * pos, 0, MAX_DEPTH), 0.0
        )
        cmd = np.c_[inputs[:, :2] * METRES_PER_MOTOR_REV, cut, inputs[:, 4], pos]
    else:
        cmd = actuate(ctrl, observed[0, 2], run, tuned)
        if faults:
            cmd[:, :2][thermal] = 0.0
    if seconds:
        cmd = cmd[: round(seconds / DT)]
    a = Arena(11, 0, [])
    R, origin = level(maps / run, R, origin, ref)
    a.z[:] = initial(maps / run, R, origin, ref)
    out.mkdir(parents=True, exist_ok=False)
    a.initial = a.z.copy()
    # The cover stays the KSC bed the driver painted (arenas/ksc.json).
    a.pose = ref[0, :3].copy()
    a.attitude()
    mass = a.mass()
    pred = []
    idle = 0
    frames = []
    for k in range(len(cmd)):
        speed = speeds[k]
        if bank:
            disabled = (*thermal[k], False, False, False) if faults else (False,) * 5
            loads = list(a.ladder.load.motor_loads())
            # A rising actuator and backing tracks unload the face.
            for i in (0, 1):
                if ctrl[k, i] <= 0:
                    loads[i] = 0.0
            if ctrl[k, 2] >= 0:
                loads[2] = 0.0
            if ctrl[k, 3] < 0:
                loads[3] = 0.0
            state = bank.step(ctrl[k], DT, disabled=disabled, extra_load_a=loads)
            predicted[k] = [(m.position, m.velocity, m.current_a) for m in state]
            speed = state[3].velocity
            pos = state[2].position
            cut = (
                np.clip(DEPTH_OFFSET + DEPTH_SLOPE * pos, 0, MAX_DEPTH)
                if ctrl[k, 3] >= DEADZONE
                else 0.0
            )
            cmd[k] = [
                state[0].velocity * METRES_PER_MOTOR_REV,
                state[1].velocity * METRES_PER_MOTOR_REV,
                cut,
                state[4].velocity,
                pos,
            ]
        left, right, cut, dump, pos = cmd[k]
        if anchor and k and k % round(anchor / DT) == 0:
            a.pose = ref[k, :3].copy()
            old = a.chassis
            depth = a.requested_cut, a.cut_depth
            a.attitude()
            a.chassis.speed, a.chassis.turn = old.speed, old.turn
            a.requested_cut, a.cut_depth = depth
            idle = 0
        idle = idle + 1 if not (left or right or cut or dump or speed) else 0
        blocked = (
            a.step(
                left,
                right,
                Tools(0, speed, dump),
                actuator=pos,
                chain_limit_a=bank.limits[3] if bank else LIMIT,
                motor_feedback=feedback or bank is not None,
            )
            if idle <= 60 or a.rig.airborne_kg
            else False
        )
        pred.append(
            [*a.pose, a.base[2], *np.arctan(a.grade), a.hopper, a.soft, a.chassis.weakness, blocked]
        )
        if (k + 1) % 100 == 0:
            frames.append((a.z - a.initial)[::2, ::2].copy().astype('f'))
        if (k + 1) % 2000 == 0:
            print(run, k + 1, '/', len(cmd), a.pose, flush=True)
    np.savez_compressed(
        out / 'replay.npz',
        ref=ref[: len(cmd) + 1],
        ctrl=ctrl[: len(cmd)],
        motors=observed[: len(cmd)],
        **({'predicted_motors': predicted[: len(cmd)]} if predicted is not None else {}),
        commands=cmd,
        pred=pred,
        initial=a.initial,
        delta=frames,
        z=a.z,
        loose=a.loose,
        R=R,
        origin=origin,
        anchor=anchor,
        thermal=thermal[: len(cmd)],
        feedback=feedback,
        faults=faults,
        tuned=tuned,
        mass_error=a.mass() - mass,
    )
    save_bed(a, out / 'bed.npz')
    print(run, 'mass error', a.mass() - mass)


def save_bed(arena, path):
    """All that the cameras need to see the bed as the run left it (load_bed)."""
    layers = {name: getattr(arena, name) for name in BED_LAYERS}
    layers |= {f'deposits_{name}': soil for name, soil in arena.deposits.items()}
    np.savez_compressed(
        path, pose=arena.pose, initial=arena.initial, finish=arena.finish.cells, **layers
    )


def load_bed(arena, path):
    with np.load(path) as saved:
        for name in BED_LAYERS:
            getattr(arena, name)[:] = saved[name]
        for name, soil in arena.deposits.items():
            soil[:] = saved[f'deposits_{name}']
        arena.initial = saved['initial']
        arena.finish.cells[:] = saved['finish']
        arena.pose[:] = saved['pose']
    arena.attitude()


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('root', type=Path)
    ap.add_argument('run', choices=START)
    ap.add_argument('out', type=Path)
    ap.add_argument('--maps', type=Path, default=Path('runs/ksc_terrain'))
    ap.add_argument(
        '--anchor',
        type=float,
        default=0,
        help='Pose reset period in seconds. Zero gives continuous replay.',
    )
    ap.add_argument('--seconds', type=float)
    ap.add_argument(
        '--baseline',
        action='store_true',
        help='Disable motor velocity and actuator stop corrections only',
    )
    source = ap.add_mutually_exclusive_group()
    source.add_argument(
        '--feedback', action='store_true', help='Use measured velocities and tool position'
    )
    source.add_argument(
        '--faults',
        action='store_true',
        help='Disable each track during its recorded temperature faults',
    )
    ap.add_argument('--motor-model', action='store_true', help='Use current-limited KSC motor bank')
    ap.add_argument('--cuda', action='store_true')
    args = ap.parse_args()
    if args.cuda:
        from lunasim.gpu import cuda_backend

        cuda_backend.enable()
    replay(
        args.root,
        args.maps,
        args.out,
        args.run,
        not args.baseline,
        args.anchor,
        args.seconds,
        args.feedback,
        args.faults,
        args.motor_model,
    )
