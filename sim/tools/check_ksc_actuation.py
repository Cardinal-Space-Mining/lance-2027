"""Check the ROS hopper discharge against the five full unloads of KSC run 2."""

import argparse
import sys
from pathlib import Path

import numpy as np

from lunasim.ros import robot_interface
from lunasim.ros.session import TICK_S
from lunasim.sim.hopper import Hopper


def intervals(active, minimum_s):
    edges = np.flatnonzero(np.diff(np.r_[False, active, False]))
    for start, stop in edges.reshape(-1, 2):
        if (stop - start) * TICK_S >= minimum_s:
            yield slice(start, stop)


def dump_errors(commands, reference):
    # No individual measured hopper masses are available. Start every
    # complete offload with the same nominal full load as the KSC benchmark.
    for window in intervals(reference[:, 3] > 100, 3):
        model = Hopper()
        initial = 0.026 * robot_interface.LOOSE_DENSITY_KG_PER_M3
        model.preload(initial)
        speeds = commands[window, 4]
        for speed in speeds:
            model.drive(speed, TICK_S)
        target_kg = initial
        error = abs(model.discharged_kg - target_kg) / target_kg
        print(
            f'dump {window.start * TICK_S:.2f} s: '
            f'{model.discharged_kg:.2f} kg of {target_kg:.2f} kg ({error:.2%})'
        )
        yield error


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        'handoff', type=Path, help='folder containing data/r2.npz and data/r2.events.json'
    )
    args = parser.parse_args()
    # ksc_replay imports its sibling ksc_eval by name.
    sys.path.insert(0, str(Path(__file__).resolve().parent / 'calibration'))
    from ksc_replay import DT, actuate, load

    if DT != TICK_S:
        parser.error('the bridge and KSC replay must have the same sample period')
    _, commands, measured, *_ = load(args.handoff, 'r2')
    reference = actuate(commands, measured[0, 2], 'r2', tuned=True)
    dumps = list(dump_errors(commands, reference))
    if len(dumps) != 5:
        parser.error('expected five full offload commands')
    return int(not all(error <= 0.10 for error in dumps))


if __name__ == '__main__':
    sys.exit(main())
