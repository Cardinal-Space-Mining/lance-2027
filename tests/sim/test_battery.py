"""The battery: voltage against charge, what it does to the motors, and the electronics on it."""

import unittest
from unittest import mock

import numpy as np

from lunasim.parameters import value
from lunasim.sim import power as electrical
from lunasim.sim.arena import Arena
from lunasim.sim.battery import BUS, CAPACITY_AH, CELLS, SOURCE, STEADY, Battery
from lunasim.sim.electronics import BUSY_W, HOLDS_S, IDLE_W, LEAST_V, Electronics
from lunasim.sim.mechanism import Tools
from lunasim.sim.power import (
    ACTUATORS,
    CHAIN,
    IDLE,
    RESISTANCE,
    Power,
    actuator_amps,
    actuator_rate,
    actuator_volts,
    belt_amps,
)


class BatteryTest(unittest.TestCase):
    def test_voltage_falls_as_charge_is_drawn(self):
        battery = Battery(1.0)
        full_v = battery.open_v
        self.assertAlmostEqual(full_v, CELLS * value('power', 'cell_curve')[0][1])
        previous_v = full_v
        for _ in range(9):
            battery.draw(CAPACITY_AH, 360)  # a tenth of it
            self.assertLess(battery.open_v, previous_v)
            previous_v = battery.open_v
        self.assertAlmostEqual(battery.charge, 0.1)
        self.assertFalse(battery.flat)

    def test_it_gives_out_little_by_little_past_its_rated_charge(self):
        battery = Battery(0.2)
        self.assertAlmostEqual(battery.ohm, SOURCE)
        before = np.inf
        for _ in range(28):
            most_a = battery.open_v / battery.ohm  # into a short circuit
            self.assertLess(most_a, before)
            before = most_a
            battery.draw(CAPACITY_AH, 36)  # a hundredth of it
        self.assertTrue(battery.flat)
        self.assertEqual(battery.left, 0)
        self.assertAlmostEqual(battery.open_v, 0, places=6)

    def test_a_steady_supply_never_drains(self):
        battery = Battery(STEADY)
        battery.draw(1000, 3600)
        self.assertEqual(battery.open_v, BUS)
        self.assertEqual(battery.ohm, SOURCE)
        self.assertFalse(battery.flat)

    def test_the_motors_slow_down_before_it_is_dead(self):
        speeds, volts = [], []
        for charge in (1.0, 0.05, 0.02, 0.0):
            arena = Arena.from_plan(3, {'features': [], 'start': [1, 2, 0]}, battery=1.0)
            arena.power.battery.charge = charge
            for _ in range(30):
                arena.step(0, 0, Tools(1, 175, 100))
            self.assertFalse(arena.power.out)
            speeds.append((arena.power.chain.velocity, arena.rig.position))
            volts.append(arena.power.voltage)
        self.assertEqual(volts, sorted(volts, reverse=True))
        chain, lift = np.array(speeds).T
        self.assertLess(chain[-1], 0.9 * chain[0])
        self.assertLess(lift[-1], lift[0])

    def test_the_supply_gives_what_the_motors_take(self):
        """Also where the battery is so weak that stepping towards it swings about."""
        for charge in (0.5, 0.05, 0.0, -0.02, -0.04, -0.06):
            power = Power(battery=0.5)
            power.battery.charge = charge
            for asked in (0.0, 60.0, 175.0):
                targets, loads = (0.0, 0.0, asked), (0.0, 0.0, IDLE + 30)
                limits = 120.0, 120.0, 120.0
                voltage, supply, state = power.share_supply(targets, loads, limits, 0.05)
                left = power.battery.open_v - power.battery.ohm * supply
                self.assertAlmostEqual(left, voltage, delta=0.2, msg=(charge, asked))
                self.assertLessEqual(state[CHAIN][1] * RESISTANCE[CHAIN], voltage + 1e-6)

    def test_a_dead_battery_stops_the_robot_for_good(self):
        arena = Arena.from_plan(3, {'features': [], 'start': [1, 2, 0]}, battery=0.5)
        arena.step(0.3, 0.3, Tools(0, 175, 100))
        self.assertGreater(arena.travel[0], 0)
        self.assertLess(arena.power.battery.charge, 0.5)
        arena.power.battery.charge = -0.07
        for _ in range(round(HOLDS_S / 0.05) + 1):
            arena.step(0.3, 0.3, Tools(0, 175, 100))
        self.assertTrue(arena.power.out)
        travel, stroke = arena.travel.copy(), arena.rig.position
        arena.step(0.3, 0.3, Tools(1, 175, 100))
        self.assertEqual(list(arena.travel), list(travel))
        self.assertEqual(arena.rig.position, stroke)
        self.assertEqual(arena.rig.belt_speed, 0)
        self.assertEqual(arena.power.supply_a, 0)
        arena.power.battery.charge = 0.5  # nobody is there to start it again
        arena.step(0.3, 0.3, Tools(1, 175, 100))
        self.assertEqual(arena.rig.position, stroke)

    def test_belt_and_actuators_draw_from_it(self):
        idle, busy = Power(), Power()
        busy.run_hopper(100, 0.1, 30, 0.05)
        idle.run_hopper(0, 0, 30, 0.05)
        belt, actuator = busy.belt, abs(busy.actuator_v) * busy.actuator_a
        self.assertGreater(belt.temperature, idle.belt.temperature)
        self.assertAlmostEqual(
            busy.others_w - idle.others_w, belt.volts * belt.current + ACTUATORS * actuator
        )

    def test_the_belt_draws_more_the_more_it_carries(self):
        def amps(load_kg):
            power = Power()
            for _ in range(20):
                power.run_hopper(100, 0, load_kg, 0.05)
            self.assertAlmostEqual(power.belt.velocity, 100)
            return power.belt.current

        self.assertAlmostEqual(amps(0), belt_amps(0))
        self.assertGreater(amps(40), amps(10))

    def test_a_full_hopper_sticks_the_belt_at_the_limit_of_run_1(self):
        power = Power()
        with mock.patch.object(electrical, 'BELT_LIMIT', 50):
            for load_kg, stuck in ((38, False), (0, False), (50, True), (30, False)):
                power.run_hopper(0, 0, load_kg, 0.05)
                for _ in range(20):
                    power.run_hopper(135, 0, load_kg, 0.05)
                self.assertEqual(power.belt_stuck, stuck, load_kg)
                self.assertEqual(power.belt.velocity == 0, stuck)
            self.assertLessEqual(power.belt.current, 50)

    def test_actuator_speed_and_voltage_are_inverse(self):
        for rate, load_kg in ((0.08, 0), (0.08, 40), (-0.1, 40)):
            volts = actuator_volts(rate, actuator_amps(rate, load_kg))
            self.assertAlmostEqual(actuator_rate(volts, load_kg), rate)
        # A loaded hopper rises slower than an empty one at the same voltage.
        self.assertLess(actuator_rate(16, 40), actuator_rate(16, 0))
        self.assertEqual(actuator_rate(0, 40), 0)


class ElectronicsTest(unittest.TestCase):
    def loads(self, seed, seconds=600):
        electronics, found = Electronics(seed), []
        for _ in range(seconds * 20):
            found.append(electronics.computer_w)
            electronics.advance(BUS, 0.05)
        return np.array(found)

    def test_the_computers_load_wanders_and_repeats_for_a_seed(self):
        load = self.loads(1)
        self.assertTrue(load.min() >= IDLE_W and load.max() <= BUSY_W)
        self.assertGreater(load.std(), 0.1 * (BUSY_W - IDLE_W))
        self.assertLess(abs(np.diff(load)).max(), 2.0)
        np.testing.assert_array_equal(load, self.loads(1))
        self.assertGreater(abs(load - self.loads(2)).max(), 1.0)

    def test_they_drain_the_battery_at_rest(self):
        power = Power(battery=1.0)
        for _ in range(20 * 60):
            power.drive(
                0, 0, 0, 120, (0, 0), type('Load', (), dict(torque_nm=0, stalled=False)), 0.05
            )
            power.battery.draw(power.supply_a, 0.05)
        self.assertTrue(0.8 < power.supply_a < 2.0, power.supply_a)

    def test_only_a_lasting_low_voltage_puts_them_out(self):
        electronics = Electronics()
        for _ in range(10):
            electronics.advance(LEAST_V - 1, HOLDS_S / 2)
            electronics.advance(LEAST_V + 1, 0.05)
        self.assertFalse(electronics.out)
        electronics.advance(LEAST_V - 1, HOLDS_S)
        self.assertTrue(electronics.out)
        self.assertEqual(electronics.watts, 0)
