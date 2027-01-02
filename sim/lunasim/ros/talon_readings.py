"""What the motor controllers' reports lose on the way from the motors to the program.

As logged at KSC 2026 (docs/calibration.md, What the Talons report):

- Speed, acceleration and voltage are new in each report and scatter from one to the next.
  A speed read too high also has the controller put out less.
- Currents, supply voltage, temperatures and the lift's potentiometer were only sent four
  times a second, each controller at its own moments, and the reports in between repeated
  them. That was a default which 2026's driver left as it was. Ours asks for them, so here they
  are new in each report too, unless slow_refresh_s says otherwise.
- Every value comes in steps.

The motors and the rest of the simulation never see any of this.
"""

from dataclasses import replace

import numpy as np

from ..parameters import value
from ..sim.power import BELT, CHAIN, TRACK
from .talon import (
    HOPPER_ACT,
    HOPPER_BELT,
    STATOR_LIMIT,
    TRACK_LEFT,
    TRACK_RIGHT,
    TRENCHER,
    wrapped,
)

LIFT = 3
KINDS = {
    TRACK_LEFT: TRACK,
    TRACK_RIGHT: TRACK,
    TRENCHER: CHAIN,
    HOPPER_BELT: BELT,
    HOPPER_ACT: LIFT,
}
SPEED_NOISE = value('talon', 'speed_noise')
ACCELERATION_NOISE = value('talon', 'acceleration_noise')
VOLTAGE_NOISE = value('talon', 'voltage_noise')
FOLLOWS_SPEED = value('talon', 'follows_speed_noise')
READ_LATE_S = value('talon', 'position_timing_s')
CURRENT_SCATTER = value('talon', 'current_scatter')
AT_LIMIT_A = value('talon', 'current_scatter_at_limit_a')
SUPPLY_NOISE_V = value('talon', 'supply_noise_v')
DEVICE_NOISE_C, PROCESSOR_NOISE_C = value('talon', 'temperature_noise_c')
STROKE_NOISE = value('talon', 'stroke_noise')
REFRESH_S = value('talon', 'slow_refresh_s')
STEPS = value('talon', 'resolution')


class TalonReadings:
    """Turns true Statuses into what the program gets, 20 times a second."""

    def __init__(self, rng):
        self.rng = rng
        self.moments = {name: rng.random() for name in KINDS}  # of each refresh, 0 to 1
        self.held = {}  # by controller, the slow values last sent
        self.num_reports = 0

    def read(self, reports, chain_a, supply_ohm, dt):
        """chain_a: the chain motor's current averaged over the bites of its scoops, as the
        controller sends it. supply_ohm: what the battery's voltage falls by per amp."""
        amps = {name: report.output_current for name, report in reports.items()}
        amps[TRENCHER] = chain_a
        currents = {name: self.currents(name, reports[name], amps[name]) for name in reports}
        # The supply falls and rises with all of them together.
        drawn_a = sum(currents[name][1] - reports[name].supply_current for name in reports)
        every = max(1, round(REFRESH_S / dt))
        readings = {}
        for name, report in reports.items():
            reading = self.fast(name, report, dt)
            if name not in self.held or self.num_reports % every == int(self.moments[name] * every):
                self.held[name] = self.slow(name, report, currents[name], drawn_a * supply_ohm)
            readings[name] = stepped(name, replace(reading, **self.held[name]))
        self.num_reports += 1
        return readings

    def currents(self, name, report, amps):
        """Stator and supply current at this moment, around a stator current of amps."""
        if not amps or not report.output_current:
            return report.output_current, report.supply_current
        share, most_a = CURRENT_SCATTER[KINDS[name]]
        scatter = min(share * amps, most_a)
        if report.faults & STATOR_LIMIT:
            scatter = min(scatter, AT_LIMIT_A)
        read = max(0.0, amps + self.rng.normal(0, scatter))
        return read, report.supply_current * read / report.output_current

    def fast(self, name, report, dt):
        """The values that are new in each report. A motor at rest reads exactly so."""
        if name == HOPPER_ACT or not report.velocity:
            return report
        kind, rng = KINDS[name], self.rng
        speed, late = rng.normal(), rng.normal(0, READ_LATE_S)
        late = min(dt / 2, max(-dt / 2, late))
        by_acceleration, by_voltage = (
            follows * speed + np.sqrt(1 - follows**2) * rng.normal() for follows in FOLLOWS_SPEED
        )
        volts = report.output_voltage + VOLTAGE_NOISE[kind] * by_voltage
        return replace(
            report,
            position=wrapped(report.position + report.velocity * late),
            velocity=report.velocity + SPEED_NOISE[kind] * speed,
            acceleration=report.acceleration + ACCELERATION_NOISE[kind] * by_acceleration,
            output_voltage=volts,
            output_percent=volts / report.bus_voltage if report.bus_voltage > 0 else 0.0,
        )

    def slow(self, name, report, currents, fallen_v):
        """The values of a refresh, to be repeated until the next."""
        rng = self.rng
        stator_a, supply_a = currents
        volts = report.bus_voltage
        if volts > 0:
            volts = max(0.0, volts - fallen_v + rng.normal(0, SUPPLY_NOISE_V))
        held = dict(
            device_temp=report.device_temp + rng.normal(0, DEVICE_NOISE_C),
            processor_temp=report.processor_temp + rng.normal(0, PROCESSOR_NOISE_C),
            bus_voltage=volts,
            supply_current=supply_a,
            output_current=stator_a,
        )
        if name == HOPPER_ACT:
            stroke = report.position + rng.normal(0, STROKE_NOISE)
            held['position'] = min(1.0, max(0.0, stroke))
        return held


def stepped(motor, reading):
    """A reading in the steps its values come in."""
    steps = dict(STEPS)
    if motor == HOPPER_ACT:
        steps['position'] = steps['stroke']
    del steps['stroke']
    return replace(
        reading,
        **{
            field: float(round(getattr(reading, field) / step) * step)
            for field, step in steps.items()
        },
    )
