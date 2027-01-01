"""The start of a KSC run as lance's controllers saw it, for tests/ros/test_ksc_talons.py.

    python tools/calibration/ksc_talon_excerpt.py HANDOFF LOGS.npz tests/ros/ksc26_run2_start.npz

Per 50 ms, by motor in talon.MOTORS' order: the command in force (mode and value), and the
speed (turns/s; the lift's stroke) and output current that the controller reported. Commands
older than 0.25 s count as none, as for the driver. Run 2, whose current limits are still
the robot's.
"""

import argparse
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import ksc_replay

from lunasim.ros import talon

RUN, SECONDS, STALE_S = 'r2', 100, 0.25
CURRENT = 11  # column of an info row


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('handoff', type=Path)
    parser.add_argument('logs', type=Path)
    parser.add_argument('out', type=Path)
    args = parser.parse_args()
    path, _, measured, *_ = ksc_replay.load(args.handoff, RUN)
    data, logs = ksc_replay.handoff(args.handoff, RUN), np.load(args.logs)
    start = ksc_replay.START[RUN]
    ticks = start + ksc_replay.DT * np.arange(SECONDS * round(1 / ksc_replay.DT))
    modes, values, speeds, currents = [], [], [], []
    for name in talon.MOTORS:
        sent = data[name + '_ctrl']
        last = np.searchsorted(sent[:, 0], ticks, 'right') - 1
        fresh = (last >= 0) & (ticks - sent[last, 0] < STALE_S)
        modes.append(np.where(fresh, sent[last, 1], talon.DISABLED).astype(np.uint8))
        values.append(np.where(fresh, sent[last, 2], 0))
        speeds.append(measured[: len(ticks), ksc_replay.MOTORS.index(name)])
        info = logs[name + '.info']
        shift = start if info[0, 0] < 0 else 0
        currents.append(np.interp(ticks + ksc_replay.DT, info[:, 0] + shift, info[:, CURRENT]))
    columns = dict(value=values, speed=speeds, current=currents)
    np.savez_compressed(
        args.out,
        mode=np.stack(modes, 1),
        start=path[0, :3],
        **{name: np.stack(rows, 1).astype(np.float32) for name, rows in columns.items()},
    )


if __name__ == '__main__':
    main()
