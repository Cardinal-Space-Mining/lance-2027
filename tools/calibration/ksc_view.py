"""Pack scored KSC runs into an offline comparison viewer."""

import argparse
import json
from pathlib import Path

import numpy as np
from ksc_replay import DT


def dataset(path):
    stats = json.loads((path / 'scores.json').read_text())
    with np.load(path / 'replay.npz') as f:
        # Display 5 Hz, including every 5 s endpoint before the next reset.
        indices = np.unique(np.r_[np.arange(3, len(f['pred']), 4), len(f['pred']) - 1])
        pose = f['pred'][indices]
        thermal = f['thermal'][indices]
        samples = np.c_[
            (indices + 1) * DT,
            f['ref'][indices + 1, :3],
            pose[:, :3],
            pose[:, 6:10],
            thermal,
            f['ctrl'][indices, :2],
            f['motors'][indices, :2],
        ]
    with np.load(path / 'map.npz') as f:
        maps = f['change_mm']
        # Mark cells outside the repeated observation mask separately.
        maps = np.where(np.isfinite(maps), np.rint(maps), -9999).astype(int)
    profiles = {}
    with np.load(path / 'passages.npz') as fields:
        for key in fields.files:
            # Use the same observed cells in each lateral strip.
            pair = fields[key]
            pair[:, ~np.isfinite(pair).all(axis=0)] = np.nan
            outer = pair[:, :, np.r_[0:3, 22:25]]
            if not np.isfinite(outer).any():
                continue
            pair -= np.nanmedian(outer, axis=(1, 2), keepdims=True)

            def strip(v):
                return round(float(np.nanmedian(v)), 1) if np.isfinite(v).sum() >= 3 else None

            start = float(key.split('_')[-1].replace('p', '.'))
            profiles[start] = [[strip(col) for col in grid.T] for grid in pair]
    return dict(
        stats=stats, samples=samples.round(4).tolist(), maps=maps.tolist(), profiles=profiles
    )


def build(root):
    data = {}
    for run in ['r1', 'r2']:
        modes = {}
        for mode in ['free', 'thermal', 'local', 'assisted', 'actual']:
            path = root / mode / run
            if (path / 'scores.json').exists():
                modes[mode] = dataset(path)
        if modes:
            data[run] = modes
    if not data:
        raise ValueError('Run ksc_score.py on a replay first')
    template = Path(__file__).with_name('ksc_view.html').read_text()
    output = root / 'comparison.html'
    output.write_text(
        template.replace('/*DATA*/', json.dumps(data, allow_nan=False, separators=(',', ':')))
    )
    print(output)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    build(parser.parse_args().root)
