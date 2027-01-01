"""Convert a KSC telemetry handoff's pickles to .npz, once, so ksc_eval.py never unpickles.

The handoff (`<handoff>/data/<run>.pkl`) is a dict of NumPy arrays. Only open
pickles you trust: the loader below refuses anything but array reconstruction,
which narrows the risk but does not remove it. The .npz files it writes are
read with allow_pickle=False.

    python3 tools/calibration/handoff_to_npz.py <handoff> [--out <dir>]

Writes `<out>/data/<run>.npz` and `<run>.events.json` (default: next to the
pickles), and copies events.csv when --out is given.
"""

import argparse
import json
import pickle
import shutil
from pathlib import Path

import numpy as np

ARRAY_CLASSES = {
    'numpy': ('dtype', 'ndarray', 'scalar'),
    'numpy.core.multiarray': ('_reconstruct', 'scalar'),
    'numpy._core.multiarray': ('_reconstruct', 'scalar'),
    'numpy.core.numeric': ('_frombuffer',),
    'numpy._core.numeric': ('_frombuffer',),
}


class ArrayUnpickler(pickle.Unpickler):
    """Refuses every class except the ones NumPy arrays are rebuilt from."""

    def find_class(self, module, name):
        if name in ARRAY_CLASSES.get(module, ()):
            return super().find_class(module, name)
        raise pickle.UnpicklingError(f'refusing {module}.{name}')


def convert(pickle_path, npz_path):
    """Numeric arrays go to <run>.npz; the event logs (lists of tuples: modes,
    joystick, rosout, faults, paths) go to <run>.events.json beside it."""
    with pickle_path.open('rb') as stream:
        data = ArrayUnpickler(stream).load()
    if not isinstance(data, dict):
        raise ValueError(f'{pickle_path}: expected a dict')
    arrays = {
        key: value
        for key, value in data.items()
        if isinstance(value, np.ndarray) and value.dtype != object
    }
    events = {key: value for key, value in data.items() if key not in arrays}
    npz_path.parent.mkdir(parents=True, exist_ok=True)
    np.savez(npz_path, **arrays)
    events_path = npz_path.with_suffix('.events.json')
    events_path.write_text(json.dumps(events, default=str))
    return len(arrays), len(events)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('handoff', type=Path)
    parser.add_argument('--out', type=Path, help='write here instead of next to the pickles')
    args = parser.parse_args(argv)
    out = args.out or args.handoff
    for pickle_path in sorted((args.handoff / 'data').glob('*.pkl')):
        npz_path = out / 'data' / (pickle_path.stem + '.npz')
        num_arrays, num_logs = convert(pickle_path, npz_path)
        print(f'{pickle_path.name} -> {npz_path}: {num_arrays} arrays, {num_logs} event logs')
    if args.out:
        shutil.copy2(args.handoff / 'events.csv', out / 'events.csv')


if __name__ == '__main__':
    main()
