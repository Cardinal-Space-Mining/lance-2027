"""Paired KSC replay errors in the competition map frame."""

import argparse
import csv
import json
from pathlib import Path

import numpy as np
from ksc_replay import DT, START, tiles
from scipy.stats import binned_statistic_2d


def errors(a, b):
    e = a - b
    return dict(mae=float(np.mean(abs(e))), rmse=float(np.sqrt(np.mean(e**2))))


def odometry(ref, pred):
    d = pred[:, :3] - ref[1:, :3]
    distance = np.linalg.norm(d[:, :2], axis=1)
    yaw = np.degrees(np.arctan2(np.sin(d[:, 2]), np.cos(d[:, 2])))
    return distance, yaw


def passage(folder, data, start, end, frames):
    """Compare clearance changes in the same cells at the same times."""
    i, j = round(start / DT), round(end / DT)
    if start < 5 or j >= len(data['ref']) or end > 5 * len(frames):
        return
    p, q = data['ref'][[i, j], :2]
    length = np.linalg.norm(q - p)
    if length < 1.5:
        return
    ex = (q - p) / length
    axes = np.array([ex, [-ex[1], ex[0]]])
    bins = [np.arange(0.55, length + 0.45, 0.10), np.arange(-0.625, 0.65, 0.05)]

    def observed(lo, hi):
        parts = list(tiles(folder, lo, hi, data['R'], data['origin']))
        if not parts:
            return np.nan
        pts = np.vstack(parts)
        u, v = ((pts[:, :2] - p) @ axes.T).T

        def grid(stat):
            return binned_statistic_2d(u, v, pts[:, 2], stat, bins)[0]

        return np.where(grid('count') >= 3, grid('median'), np.nan)

    real = observed(end, end + 55) - observed(start - 50, start)
    if np.ndim(real) != 2 or np.isfinite(real[:, 10:15]).sum() < 30:
        return
    # Median simulated surface change in the same 10 x 5 cm bins.
    delta = frames[int(np.ceil(end / 5)) - 1] - frames[int(start // 5) - 1]
    y, x = np.indices(delta.shape)
    u, v = ((np.c_[x.ravel(), y.ravel()] * 0.02 - p) @ axes.T).T
    sim = binned_statistic_2d(u, v, delta.ravel(), 'median', bins)[0]
    return real * 1000, sim * 1000


def map_change(folder, data):
    """Sample simulated elevation only where and when the lidar observed it."""
    frames = data['delta']
    shape = (50, 68)
    first = np.full(shape, -1)
    last = first.copy()
    before = np.full((2, *shape), np.nan)
    after = before.copy()
    for i, frame in enumerate(frames):
        points = next(tiles(folder, 5 * i, 5 * i + 5, data['R'], data['origin']), None)
        if points is None or not len(points):
            continue
        x, y, z = points.T
        # Compare identical samples in 10 cm squares. Average the simulated
        # endpoints to approximate the time within each five-second scan.
        iy, ix = np.rint(y * 50).astype(int), np.rint(x * 50).astype(int)
        surface = data['initial'][::2, ::2][iy, ix] + 0.5 * frame[iy, ix]
        if i:
            surface += 0.5 * frames[i - 1][iy, ix]
        bins = [np.arange(51) / 10, np.arange(69) / 10]
        measured = binned_statistic_2d(y, x, [z, surface], 'median', bins)[0]
        valid = binned_statistic_2d(y, x, z, 'count', bins)[0] >= 4
        new = valid & (first < 0)
        first[new] = i
        before[:, new] = measured[:, new]
        last[valid] = i
        after[:, valid] = measured[:, valid]
    delta = (after - before) * 1000
    delta[:, last - first < 12] = np.nan
    return delta, first, last


def score(path, maps, handoff, run):
    with np.load(path / 'replay.npz') as f:
        data = dict(f)
    pred = data['pred']
    xy, yaw = odometry(data['ref'], pred)
    metrics = dict(
        seconds=len(xy) * DT,
        anchor_s=float(data['anchor']),
        xy_m=errors(xy, 0),
        yaw_deg=errors(yaw, 0),
        collision_fraction=float(pred[:, 9].mean()),
        mass_error_kg=float(data['mass_error']),
    )
    metrics['source'] = (
        'feedback'
        if data.get('feedback', False)
        else ('commands + thermal faults' if data.get('faults', False) else 'commands')
    )
    if 'thermal' in data:
        metrics['thermal_seconds'] = list(data['thermal'].sum(axis=0) * DT)
    moving = np.max(abs(data['ctrl'][:, :2]), axis=1) > 1.0
    if moving.any():
        metrics['drive_requested'] = dict(
            seconds=float(moving.sum() * DT),
            xy_m=errors(xy[moving], 0),
            yaw_deg=errors(yaw[moving], 0),
        )
    # Report endpoint errors separately from the average within each window.
    if data['anchor']:
        last = slice(round(float(data['anchor']) / DT) - 1, None, round(float(data['anchor']) / DT))
        if xy[last].size:
            metrics['end_xy_m'] = errors(xy[last], 0)
            metrics['end_yaw_deg'] = errors(yaw[last], 0)
    change, first, last = map_change(maps / run, data)
    np.savez_compressed(path / 'map.npz', change_mm=change, first=first, last=last)
    mask = np.isfinite(change).all(axis=0)
    if mask.any():
        actual, simulated = change[:, mask]
        metrics['map'] = dict(
            cells=int(mask.sum()),
            mae_mm=errors(actual, simulated)['mae'],
            unchanged_mm=errors(actual, 0)['mae'],
        )
        if np.std(actual) > 0 and np.std(simulated) > 0:
            metrics['map']['correlation'] = float(np.corrcoef(actual, simulated)[0, 1])
    with (path / 'trajectory.csv').open('w') as f:
        writer = csv.writer(f)
        writer.writerow(
            (
                'seconds real_x real_y real_yaw sim_x sim_y sim_yaw xy_error_m yaw_error_deg'
                ' hopper_kg surface_loose substrate_weak blocked left_rps right_rps'
            ).split()
        )
        for k, row in enumerate(pred):
            writer.writerow(
                [
                    round((k + 1) * DT, 2),
                    *data['ref'][k + 1, :3],
                    *row[:3],
                    xy[k],
                    yaw[k],
                    *row[6:],
                    *data['ctrl'][k, :2],
                ]
            )
    fields = {}
    samples = []
    with (handoff / 'events.csv').open() as f:
        for event in csv.DictReader(f):
            if event['run'] != run or event['kind'] != 'excavate':
                continue
            start, end = (float(event['run_t' + n]) for n in '01')
            pair = passage(maps / run, data, start, end, data['delta'])
            if pair is None:
                continue
            real, sim = pair
            fields[event['id']] = np.stack([real, sim])
            # Compare the center against a local shoulder to reduce registration bias.
            outer = np.r_[0:3, 22:25]
            core = np.r_[10:15]
            tracks = np.r_[5:7, 18:20]
            mask = np.isfinite(real[:, outer])
            if not mask.any():
                continue
            real = real - np.median(real[:, outer][mask])
            sim = sim - np.median(sim[:, outer][mask])
            for band, idx in [('cut', core), ('belts', tracks)]:
                valid = np.isfinite(real[:, idx]) & np.isfinite(sim[:, idx])
                if valid.sum() < 30:
                    continue
                a, b = real[:, idx][valid], sim[:, idx][valid]
                samples.append(
                    (
                        event['id'],
                        band,
                        len(a),
                        np.median(a),
                        np.median(b),
                        np.mean(abs(a - b)),
                        np.mean(abs(a)),
                    )
                )
    with (path / 'passages.csv').open('w') as f:
        writer = csv.writer(f)
        writer.writerow(
            'event band bins real_median_mm sim_median_mm mae_mm unchanged_mae_mm'.split()
        )
        writer.writerows(samples)
    for band in ('cut', 'belts'):
        subset = [s for s in samples if s[1] == band]
        if subset:
            metrics[band] = dict(
                passes=len(subset),
                mae_mm=float(np.mean([s[-2] for s in subset])),
                unchanged_mm=float(np.mean([s[-1] for s in subset])),
            )
    np.savez_compressed(path / 'passages.npz', **fields)
    (path / 'scores.json').write_text(json.dumps(metrics, indent=2))
    return metrics


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('handoff', type=Path)
    ap.add_argument('path', type=Path)
    ap.add_argument('--maps', type=Path, default=Path('runs/ksc_terrain'))
    args = ap.parse_args()
    runs = [run for run in START if (args.path / run / 'replay.npz').exists()]
    if not runs:
        ap.error('Expected r1/replay.npz or r2/replay.npz under the supplied directory')
    for run in runs:
        print(run, score(args.path / run, args.maps, args.handoff, run))
