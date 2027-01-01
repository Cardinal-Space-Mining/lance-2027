"""The motors as lance sees them: phoenix-driver's commands, status and faults."""

import json
import unittest

from lunasim import parameters
from lunasim.parameters import value
from lunasim.ros import talon
from lunasim.ros.session import TICK_S, SimSession
from lunasim.sim.chassis import METRES_PER_MOTOR_REV
from lunasim.sim.power import AMBIENT, CUTOUT_REST

# lance robot/core/stall_analyzer.cpp, with config/actions/robot_control.json.
STALL_PROPORTION, STALL_DEBOUNCE_S = 0.2, 0.5


def looks_stalled(status, command):
    """lance's stall condition for one motor."""
    limited = bool(status.faults & talon.STATOR_LIMIT)
    return limited and status.velocity / command < STALL_PROPORTION


class TalonTest(unittest.TestCase):
    def setUp(self):
        self.session = SimSession(talons=True, lidar=False, clean=True, start=(1.0, 2.0, 0.0))
        self.bank = self.session.talons
        self.bank.enabled = True

    def run_for(self, seconds, **speeds):
        for name, speed in speeds.items():
            self.bank.receive(name, talon.VELOCITY, speed)
        for _ in range(round(seconds / TICK_S)):
            tick = self.session.step()
        return tick

    def test_disabled_motors_stay_still_and_say_so(self):
        self.bank.enabled = False
        report = self.run_for(0.5, track_left=100, trencher=175, hopper_act=1).talons
        for name in talon.MOTORS:
            self.assertEqual(report[name].velocity, 0)
            self.assertEqual(report[name].status, talon.CONNECTED)
            self.assertEqual(report[name].control_mode, talon.NEUTRAL_OUT)
        self.assertEqual(self.session.arena.travel[0], 0)

    def test_tracks_reach_their_speed_and_report_it(self):
        tick = self.run_for(2, track_left=100, track_right=100)
        left = tick.talons['track_left']
        self.assertAlmostEqual(left.velocity, 100, delta=4)
        self.assertGreater(left.position, 150)
        self.assertGreater(left.output_current, 5)
        self.assertAlmostEqual(
            left.supply_current, left.output_current * left.output_voltage / left.bus_voltage
        )
        self.assertEqual(left.status, talon.CONNECTED | talon.ENABLED)
        self.assertEqual(left.faults, 0)
        self.assertGreater(tick.base_position_m[0], 1.4)

    def test_a_track_at_its_limit_reports_a_plain_integer(self):
        # ROS refuses numpy's integers (#62). A loaded turn on the spot
        # with soil packed in the tracks.
        self.session.arena.power.clogging.buildup[:] = 2.0
        self.session.arena.hopper = 45.0
        speed = 0.7 / METRES_PER_MOTOR_REV
        track = self.run_for(1, track_left=-speed, track_right=speed).talons['track_left']
        self.assertTrue(track.sticky_faults & talon.STATOR_LIMIT)
        for name in talon.MOTORS:
            report = self.bank.observe(self.session.arena, TICK_S)[name]
            self.assertIs(type(report.faults), int, name)
            self.assertIs(type(report.sticky_faults), int, name)

    def test_a_command_inside_the_neutral_deadband_does_nothing(self):
        self.assertEqual(self.run_for(0.5, track_left=2).talons['track_left'].velocity, 0)

    def test_stroke_follows_voltage_and_the_limit_switches(self):
        start = self.session.arena.rig.position
        tick = self.run_for(1, hopper_act=0.5)
        slow = tick.talons['hopper_act'].position - start
        self.assertGreater(slow, 0.01)
        tick = self.run_for(1, hopper_act=1)
        fast = tick.talons['hopper_act'].position - start - slow
        self.assertGreater(fast, 1.5 * slow)
        self.assertGreater(tick.hopper_joint_radps * tick.talons['hopper_act'].output_voltage, -1)
        self.assertEqual(self.run_for(12).talons['hopper_act'].position, 1)

    def test_lance_would_see_a_stalled_chain(self):
        self.run_for(1, trencher=175)
        load = self.session.arena.ladder.load
        stalled_s = 0.0
        for _ in range(round(2 * STALL_DEBOUNCE_S / TICK_S)):
            load.stalled = True
            self.session.arena.power.finish(load, 175, TICK_S)
            report = self.bank.observe(self.session.arena, TICK_S)['trencher']
            stalled_s += TICK_S * looks_stalled(report, 175)
        self.assertGreater(stalled_s, STALL_DEBOUNCE_S)
        self.assertEqual(report.output_current, value('excavation', 'chain_limit_a'))
        self.assertFalse(report.faults & talon.DEVICE_TEMP)

    def test_a_hot_track_cuts_out_with_both_faults_then_tries_again(self):
        self.run_for(1, track_left=100, track_right=100)
        left = self.session.arena.power.left
        left.temperature, left.strain = left.cutout_c + 3, 1.0
        report = self.run_for(TICK_S).talons['track_left']
        report = self.run_for(TICK_S).talons['track_left']
        self.assertEqual(report.faults, talon.DEVICE_TEMP | talon.STATOR_LIMIT)
        self.assertEqual((report.velocity, report.output_current), (0, 0))
        self.assertTrue(looks_stalled(report, 100))
        # The limit's fault needs a command, the heat's does not.
        self.assertEqual(self.run_for(1, track_left=0).talons['track_left'].faults, 1 << 2)
        report = self.run_for(CUTOUT_REST, track_left=100).talons['track_left']
        self.assertEqual(report.faults, 0)
        self.assertEqual(report.sticky_faults, talon.DEVICE_TEMP | talon.STATOR_LIMIT)
        self.assertGreater(report.velocity, 0)

    def test_position_wraps_and_the_board_warms_with_the_motor(self):
        self.assertEqual(talon.wrapped(talon.TURNS_WRAP + 1), 1 - talon.TURNS_WRAP)
        self.assertGreater(talon.board_temperature(AMBIENT + 40), talon.board_temperature(AMBIENT))


class DriverConfigTest(unittest.TestCase):
    PATH = parameters.REPO_DIR.parent / 'lance/config/actions/phoenix_driver.json'

    @unittest.skipUnless(PATH.is_file(), "lance's config is not next to LunaSIM")
    def test_gains_and_limits_are_lances(self):
        config = json.loads(self.PATH.read_text())['phx6_driver']['enabled']
        motors = {motor['name']: motor for motor in config['motors']}
        groups = parameters.read_defaults(robot='lance2')
        gains = groups['talon']['velocity_gains']['value']
        for name, expected in zip(('track_left', 'trencher', 'hopper_belt'), gains):
            self.assertEqual([motors[name][k] for k in ('kP', 'kI', 'kV')], expected)
        limits = (
            ('track_left', groups['power']['track_limit_a']),
            ('trencher', groups['excavation']['chain_limit_a']),
            ('hopper_belt', groups['power']['belt_limit_a']),
        )
        for name, limit in limits:
            self.assertEqual(motors[name]['stator_current_limit'], limit['value'])
        self.assertEqual(motors['hopper_act']['kV'], groups['talon']['actuator_volts']['value'])


if __name__ == '__main__':
    unittest.main()
