"""Report active-command errors on the final third of each KSC run."""

import argparse
from pathlib import Path

import numpy as np
from ksc_eval import START, handoff
from ksc_replay import DT, MOTORS, load, predict
from scipy.optimize import least_squares


def fit_tracks(root, run):
    """Fit the steady terms while accounting for changes in setpoint."""
    data = handoff(root, run)
    _, ctrl, observed, _, _, thermal = load(root, run)
    stop = int(len(ctrl) * 0.67)
    times = START[run] + DT * np.arange(1, stop + 1)
    steering = abs(ctrl[:stop, 0] - ctrl[:stop, 1])
    for i, name in enumerate(MOTORS[:2]):
        info = data[name + '_info']
        current = np.interp(times, info[:, 0], info[:, 6])
        request = ctrl[:stop, i]
        deficit = (request - observed[:stop, i]) * np.sign(request)
        moving = (
            (abs(request) > 1)
            & ~thermal[:stop, i]
            & (abs(deficit) < np.maximum(abs(request) * 0.25, 6))
        )
        change = abs(np.diff(request, prepend=request[0]))
        design = np.column_stack((np.ones(stop), abs(request), change, steering))[moving]
        for quantity, values in [('current_a', current), ('deficit_rps', deficit)]:
            target = values[moving]
            fit = least_squares(residual, np.zeros(4), args=(design, target), loss='soft_l1')
            print(run, name, quantity, len(target), *fit.x.round(5), sep=',')


def residual(coefficients, design, target):
    return design @ coefficients - target


def report(root, run):
    data = handoff(root, run)
    _, ctrl, observed, _, _, thermal = load(root, run)
    model = predict(ctrl, observed[0, 2], run, thermal)
    times = START[run] + DT * np.arange(1, len(ctrl) + 1)
    for i, name in enumerate(MOTORS):
        info = data[name + '_info']
        current = np.interp(times, info[:, 0], info[:, 6])
        active = (np.arange(len(ctrl)) >= int(len(ctrl) * 0.67)) & (abs(ctrl[:, i]) > 0)
        if not active.any():
            continue
        measured = observed[:, i]
        prediction = model[:, i, 0 if i == 2 else 1]

        def error(a, b, active=active):
            return round(float(np.abs(a[active] - b[active]).mean()), 4)

        baseline = ''
        if i != 2:
            raw = ctrl[:, i].copy()
            if i < 2:
                raw[thermal[:, i]] = 0
            baseline = error(raw, measured)
        print(
            run,
            name,
            active.sum(),
            baseline,
            error(prediction, measured),
            error(model[:, i, 2], current),
            sep=',',
        )


def check_cut(root, start, end):
    """Prescribe recorded speeds for an isolated run 2 pass on level soil."""
    from lunasim.sim.arena import Arena
    from lunasim.sim.chassis import METRES_PER_MOTOR_REV
    from lunasim.sim.mechanism import Tools

    data = handoff(root, 'r2')
    times = np.arange(start, end, DT)

    def signal(name, column=3):
        rows = data[name + '_info']
        return np.interp(times, rows[:, 0], rows[:, column])

    chain = signal('trencher')
    active = chain > 150
    if not active.any():
        raise ValueError('Select a run 2 bag interval with forward trenching above 150 rev/s')
    temp = signal('trencher', 10)
    a = Arena(11, 0, [])
    a.z.fill(0.0)
    a.loose.fill(0.020)
    a.attitude()
    a.power.chain.temperature = temp[0]
    mass = a.mass()
    samples = []
    for left, right, position, rps, belt in zip(
        signal('track_left'),
        signal('track_right'),
        signal('hopper_act', 2),
        chain,
        signal('hopper_belt'),
    ):
        a.step(
            left * METRES_PER_MOTOR_REV,
            right * METRES_PER_MOTOR_REV,
            Tools(0, rps, belt),
            actuator=position,
            motor_feedback=True,
            dt=DT,
        )
        samples.append((a.ladder.load.current_a, a.power.voltage))
    current, voltage = np.array(samples).T
    print('source,current_p50_A,current_p95_A,current_p99_A,bus_p05_V,bus_p50_V,end_C')
    for name, amps, volts, degrees in (
        ('recorded', signal('trencher', 6), signal('trencher', 8), temp[-1]),
        ('simulated', current, voltage, a.power.chain.temperature),
    ):
        values = [
            *np.percentile(amps[active], [50, 95, 99]),
            *np.percentile(volts[active], [5, 50]),
            degrees,
        ]
        print(name, *np.round(values, 3), sep=',')
    print(f'Mass residual {a.mass() - mass:.3g} kg')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('handoff', type=Path)
    parser.add_argument('--fit', action='store_true', help='Fit first 67%% of each track trace')
    parser.add_argument(
        '--cut',
        type=float,
        nargs=2,
        metavar=('START', 'END'),
        help='Run 2 motor check in bag seconds',
    )
    args = parser.parse_args()
    if args.cut:
        check_cut(args.handoff, *args.cut)
        raise SystemExit(0)
    if args.fit:
        print('run,motor,quantity,ticks,bias,speed,step,differential')
        for run in START:
            fit_tracks(args.handoff, run)
        raise SystemExit(0)
    print('run,motor,ticks,fault_masked_mae_rps,model_mae_rps_or_stroke,current_mae_a')
    for run in START:
        report(args.handoff, run)
