"""The motor controllers' reports as lance gets them: noise, late values and steps."""

import unittest
from unittest import mock

import numpy as np

from lunasim.ros import talon, talon_readings
from lunasim.ros.session import TICK_S, SimSession
from lunasim.ros.talon_readings import SPEED_NOISE, STEPS, VOLTAGE_NOISE
from lunasim.sim.power import CHAIN, TRACK

KSC_REFRESH_S = 0.25  # as the controllers sent them in 2026
at_ksc = mock.patch.object(talon_readings, 'REFRESH_S', KSC_REFRESH_S)
SLOW = 'output_current', 'supply_current', 'bus_voltage', 'processor_temp'


def drive(seconds, seed=7, clean=False, **speeds):
    """A session's reports by motor, and what the motors really did."""
    session = SimSession(
        seed=seed, talons=True, lidar=False, clean=clean, start=(1.0, 2.0, 0.0),
    )  # fmt: skip
    session.talons.enabled = True
    for name, speed in speeds.items():
        session.talons.receive(name, talon.VELOCITY, speed)
    ticks = [session.step() for _ in range(round(seconds / TICK_S))]
    return {name: [tick.talons[name] for tick in ticks] for name in talon.MOTORS}, ticks


def column(reports, field):
    return np.array([getattr(report, field) for report in reports])


class TalonReadingsTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        speeds = dict(track_left=60, track_right=-60, trencher=175)
        cls.read, cls.ticks = drive(12, **speeds)
        cls.true, cls.true_ticks = drive(12, clean=True, **speeds)

    def test_the_simulation_itself_stays_as_it_is(self):
        last, true = self.ticks[-1], self.true_ticks[-1]
        np.testing.assert_array_equal(last.base_position_m, true.base_position_m)
        self.assertEqual(last.bus_voltage_v, true.bus_voltage_v)

    def test_speed_and_voltage_scatter_in_every_report(self):
        for name, kind in ((talon.TRACK_LEFT, TRACK), (talon.TRENCHER, CHAIN)):
            for field, noise in (('velocity', SPEED_NOISE), ('output_voltage', VOLTAGE_NOISE)):
                off = column(self.read[name], field) - column(self.true[name], field)
                off = off[20:]
                self.assertAlmostEqual(off.std() / noise[kind], 1, delta=0.25, msg=(name, field))
                self.assertLess(abs(off.mean()), 0.3 * noise[kind])
                self.assertGreater((np.diff(off) != 0).mean(), 0.9)

    def test_currents_and_supply_are_new_in_every_report(self):
        for name in (talon.TRACK_LEFT, talon.TRACK_RIGHT, talon.TRENCHER):
            for field in ('output_current', 'supply_current', 'bus_voltage'):
                values = column(self.read[name], field)[20:]
                self.assertGreater((np.diff(values) != 0).mean(), 0.8, (name, field))
            amps, true = (column(r[name], 'output_current')[20:] for r in (self.read, self.true))
            self.assertAlmostEqual(amps.mean() / true.mean(), 1, delta=0.1)
            self.assertGreater(amps.std(), 0.15 * amps.mean())

    def test_currents_and_supply_can_come_four_times_a_second(self):
        with at_ksc:
            reports, _ = drive(6, track_left=60, track_right=-60, trencher=175)
        moments, every = set(), round(KSC_REFRESH_S / TICK_S)
        for name in (talon.TRACK_LEFT, talon.TRACK_RIGHT, talon.TRENCHER):
            for field in SLOW:
                changed = np.flatnonzero(np.diff(column(reports[name], field))) % every
                self.assertLessEqual(len(set(changed)), 1, (name, field))
            moments |= set(changed)
        self.assertGreater(len(moments), 1)  # each controller at its own

    def test_the_lift_is_read_within_a_step_or_two(self):
        read, _ = drive(4, hopper_act=0.5)
        true, _ = drive(4, clean=True, hopper_act=0.5)
        read, true = (column(r[talon.HOPPER_ACT], 'position') for r in (read, true))
        self.assertGreater(true[-1] - true[0], 0.1)
        self.assertLess(abs(read - true).max(), 0.004)

    def test_the_lift_can_be_read_late(self):
        with at_ksc:
            read, _ = drive(4, hopper_act=0.5)
        true, _ = drive(4, clean=True, hopper_act=0.5)
        read, true = (column(r[talon.HOPPER_ACT], 'position') for r in (read, true))
        self.assertGreater(true[-1] - true[0], 0.1)
        self.assertLess((np.diff(read) != 0).mean(), 0.3)
        rate = np.diff(true).max() / TICK_S
        self.assertLess(abs(read - true).max(), rate * KSC_REFRESH_S + 0.004)

    def test_everything_comes_in_steps_and_as_plain_numbers(self):
        for reports in self.read.values():
            for report in reports[::7]:
                for field, step in STEPS.items():
                    if field in ('stroke', 'position'):
                        continue
                    reading = getattr(report, field)
                    self.assertIs(type(reading), float, field)
                    self.assertAlmostEqual(reading / step, round(reading / step), places=5)
                self.assertIs(type(report.faults), int)

    def test_a_motor_at_rest_reads_exactly_so(self):
        for report in self.read[talon.HOPPER_BELT]:
            self.assertEqual(
                (report.velocity, report.output_current, report.output_voltage), (0,) * 3
            )

    def test_a_seed_repeats_its_noise(self):
        again, _ = drive(1, track_left=60)
        first, _ = drive(1, track_left=60)
        other, _ = drive(1, seed=8, track_left=60)
        name = talon.TRACK_LEFT
        self.assertEqual(again[name], first[name])
        self.assertNotEqual(
            column(first[name], 'velocity')[-1], column(other[name], 'velocity')[-1]
        )


if __name__ == '__main__':
    unittest.main()
