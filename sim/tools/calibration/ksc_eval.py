"""Compare 20 Hz KSC motor traces with free-running LunaSIM on controlled beds."""

import argparse
import csv
import json
from pathlib import Path

import numpy as np
from scipy.stats import binned_statistic_2d

from lunasim.ros.robot_interface import actuator_to_mining_depth
from lunasim.sim.arena import Arena
from lunasim.sim.chassis import METRES_PER_MOTOR_REV, TRACK_GAUGE
from lunasim.sim.ground import AREA, X, Y

START = {'r1': 142.8, 'r2': 96.4}


def handoff(root, run, events=False):
    """A run's telemetry arrays, converted by handoff_to_npz.py. With events,
    the event logs (faults, modes, ...) are added from <run>.events.json."""
    path = root / 'data' / f'{run}.npz'
    if not path.exists():
        raise SystemExit(f'{path} not found: run tools/calibration/handoff_to_npz.py {root} first')
    with np.load(path, allow_pickle=False) as arrays:
        data = dict(arrays)
    if events:
        data.update(json.loads(path.with_suffix('.events.json').read_text()))
    return data


def signals(root, run):
    data = handoff(root, run)
    start = START[run]
    t = np.arange(0, data['track_left_info'][-1, 0] - start, 0.05)

    def sample(a, values):
        return np.interp(t, a[:, 0] - start, values)

    ob = data['tf_odom_base']
    x, y, z, w = ob[:, 5:9].T
    yaw = np.unwrap(np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))
    pitch = -np.arcsin(np.clip(2 * (y * w - z * x), -1, 1))
    motors = [data[f'track_{side}_info'] for side in ('left', 'right')]
    belts = np.column_stack([sample(m, m[:, 3]) for m in motors]) * METRES_PER_MOTOR_REV
    return (
        np.column_stack([sample(ob, v) for v in ob[:, 2:5].T]),
        sample(ob, yaw),
        sample(ob, pitch),
        belts,
    )


BANDS = {
    'cut': slice(10, 15),
    'shoulder': [7, 8, 9, 15, 16, 17],
    'tracks': [5, 6, 18, 19],
    'outer': [0, 1, 2, 22, 23, 24],
}


def pass_bins(length):
    return [np.arange(0.55, length + 0.45, 0.1), np.arange(-0.625, 0.65, 0.05)]


def simulated_profile(arena, start, maps_out=None):
    """Surface budget on the full grid and change along the simulated endpoint chord."""
    delta = arena.z - arena.initial
    liters = AREA * 1000
    result = dict(
        raised_l=delta.clip(min=0).sum() * liters,
        lowered_l=-delta.clip(max=0).sum() * liters,
        net_bulk_l=delta.sum() * liters
        + arena.rig.load_l
        + 1000 * (arena.ladder.volumes.sum() + arena.rig.airborne_m3),
        peak_mm=delta.max() * 1000,
    )
    travel = arena.pose[:2] - start
    length = np.linalg.norm(travel)
    if length < 1.5:
        return result
    dx, dy = travel / length
    x, y = X - start[0], Y - start[1]
    u, v = dx * x + dy * y, dx * y - dy * x
    mask = (u >= 0.55) & (u <= length + 0.45) & (abs(v) <= 0.625)
    grid = binned_statistic_2d(u[mask], v[mask], delta[mask] * 1000, 'median', pass_bins(length))[0]
    if maps_out is not None:
        np.save(maps_out, grid)
    for name, cols in BANDS.items():
        key = 'center' if name == 'cut' else name
        result['sim_' + key + '_mm'] = np.nanmedian(grid[:, cols])
    return result


def profile(folder, start, end, p, q, maps_out=None):
    """Net change in matched 10 x 5 cm bins along an excavation pass."""
    length = np.linalg.norm(q - p)
    if length < 1.5:
        return {}
    e = (q - p) / length
    bins = pass_bins(length)

    def surface(lo, hi):
        tiles = []
        for t in range(int(np.ceil(lo / 5)) * 5, int(hi) - 4, 5):
            path = folder / f'{t}.npz'
            if not path.exists():
                continue
            with np.load(path) as m:
                k = m['cell']
                xy = np.c_[k % m['size'], k // m['size']]
                xy = (xy + 0.5) * m['cell_m'] + m['origin_xy']
                tiles.append(np.c_[xy, m['z_mm']][m['count'] >= 2])
        if not tiles:
            return np.nan
        pts = np.vstack(tiles)
        u, v = ((pts[:, :2] - p) @ np.array([e, [-e[1], e[0]]]).T).T

        def grid(stat):
            return binned_statistic_2d(u, v, pts[:, 2], stat, bins)[0]

        return np.where(grid('count') >= 3, grid('median'), np.nan)

    diff = surface(end, end + 55) - surface(start - 50, start)
    result = {}
    if np.ndim(diff) == 2:
        if maps_out is not None:
            np.save(maps_out, diff)
        for name, cols in BANDS.items():
            dz = diff[:, cols]
            n = np.isfinite(dz).sum()
            result[name + '_bins'] = int(n)
            if n >= 30:
                result[name + '_mm'] = float(np.nanmedian(dz))
    return result


def evaluate(event, signals, out, maps, replay):
    run = event['run']
    start, end = (float(event['run_t' + k]) for k in '01')
    i, j = round(start * 20), round(end * 20)
    xyz, yaw, pitch, belts = signals
    turn = event['kind'] == 'point_turn'
    weak = turn and run == 'r1' and 35 <= start < 70
    cut = 0.0 if turn else actuator_to_mining_depth(0.10)
    left, right = belts[i:j].T
    kin = (right - left).sum() * 0.05 / TRACK_GAUGE
    result = dict(
        id=event['id'],
        bed='weak' if weak else 'firm',
        real_dx_m=np.linalg.norm(xyz[j, :2] - xyz[i, :2]),
        real_dz_m=xyz[j, 2] - xyz[i, 2],
        real_nose_deg=np.degrees(np.median(pitch[i:j])),
    )
    if turn:
        result['real_turn'] = (yaw[j] - yaw[i]) / kin
    elif maps:
        result.update(
            profile(
                maps / run, start, end, xyz[i, :2], xyz[j, :2], out / (event['id'] + '.real.npy')
            )
        )
    if not replay:
        return result
    # Standardized surface isolates traction from unknown prior excavation.
    # Compactable cover that matches the sinkage beside the cuts.
    depth = 0.15 if weak else 0.045
    plan = dict(
        start=[1.35, 3.55, 0.0],
        roughness=0,
        features=[],
        loose_m=depth,
        commands=[
            [0.05, left_mps, right_mps, cut, False] for left_mps, right_mps in zip(left, right)
        ],
    )
    (out / (event['id'] + '.json')).write_text(json.dumps(plan))
    a = Arena.from_plan(11, plan)
    initial = a.mass()
    angles = []
    for _, left_mps, right_mps, tool, dump in plan['commands']:
        a.step(left_mps, right_mps, tool, dump, motor_feedback=True)
        angles.append(np.arctan(a.grade[0]))
    result.update(
        sim_dx_m=np.linalg.norm(a.pose[:2] - plan['start'][:2]),
        sim_dz_m=a.base[2],
        sim_nose_deg=np.degrees(np.median(angles)),
        hopper_kg=a.hopper,
        mass_error_kg=a.mass() - initial,
    )
    if turn:
        result['sim_turn'] = a.pose[2] / kin
    else:
        result.update(simulated_profile(a, plan['start'][:2], out / (event['id'] + '.sim.npy')))
    return result


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('handoff', type=Path)
    ap.add_argument('out', type=Path)
    ap.add_argument('--maps', type=Path)
    ap.add_argument('--all-passes', action='store_true', help='Also replay every excavation')
    ap.add_argument('--cuda', action='store_true')
    ap.add_argument('--event', action='append', default=[], help='additional excavation id')
    args = ap.parse_args()
    if args.cuda:
        from lunasim.gpu import cuda_backend

        cuda_backend.enable()
    args.out.mkdir(exist_ok=False, parents=True)
    with (args.handoff / 'events.csv').open() as f:
        events = list(csv.DictReader(f))
    rows = []
    for run in START:
        data = signals(args.handoff, run)
        for e in events:
            if (
                e['run'] != run
                or e['kind'] not in ('point_turn', 'excavate')
                or e['in_run'] != 'True'
            ):
                continue
            replay = (
                args.all_passes
                or e['kind'] == 'point_turn'
                or e['id'] in args.event + ['r2_excavate_0314p9']
            )
            rows.append(evaluate(e, data, args.out, args.maps, replay))
            print(e['id'], flush=True)
    with (args.out / 'metrics.csv').open('w') as stream:
        writer = csv.DictWriter(
            stream, fieldnames=list(dict.fromkeys(k for row in rows for k in row))
        )
        writer.writeheader()
        writer.writerows(rows)
