"""Motor supply, contact memory and their coupling in live physics."""

import unittest

import numpy as np

from lunasim.sim.arena import Arena
from lunasim.sim.battery import BUS, SOURCE
from lunasim.sim.excavation import LIMIT, Load
from lunasim.sim.mechanism import Tools
from lunasim.sim.power import (
    AMBIENT,
    BELT,
    CHAIN,
    CUTOUT_AMPS,
    CUTOUT_REST,
    DUTY,
    TRACK,
    TRACK_LIMIT,
    Power,
    Shaft,
)
from lunasim.sim.shear import LENGTH, mobilize

# From the fit to the bench and both KSC runs (#82): the sensor's temperature after 10, 60,
# 300 and 600 s at a steady speed (turns/s) and current (A), from 24 deg C.
STEADY_WORK = (
    (TRACK, 60, 30, (28.9, 45.1, 72.2, 84.5)),
    (TRACK, 60, 50, (32.0, 58.2, 100.8, 119.8)),
    (CHAIN, 160, 15, (27.1, 33.4, 53.0, 69.5)),
    (CHAIN, 0, 60, (38.5, 54.5, 86.7, 118.1)),
    (BELT, 135, 41, (35.4, 68.0, 105.8, 117.6)),
)


class PowerTests(unittest.TestCase):
    def test_shared_bus_and_acceleration(self):
        free, loaded = Power(), Power()
        for power, speed in ((free, 0.0), (loaded, 0.44)):
            for _ in range(5):
                power.drive(speed, speed, 220, LIMIT, (0, 0), Load(), 0.05)
                power.finish(Load(), 220, 0.05)
        self.assertLess(loaded.voltage, free.voltage)
        self.assertLess(loaded.chain.velocity, free.chain.velocity)
        self.assertAlmostEqual(loaded.voltage, BUS - SOURCE * loaded.supply_a)
        self.assertLess(free.chain.velocity, 220)
        self.assertGreater(loaded.left.temperature, AMBIENT)

    def test_pulse_preserves_mean_and_heats_winding(self):
        samples = []
        for phase in (0.0, 0.5):
            power = Power()
            power.chain.velocity = 175
            q = Load(bite_a=8, phase=phase)
            power.drive(0, 0, 175, 25, (0, 0), q, 0.05)
            power.finish(q, 175, 0.05)
            samples.append(q.current_a)
            self.assertGreater(power.chain.temperature, AMBIENT)
        self.assertEqual(samples[0], 25)
        self.assertAlmostEqual(samples[0] * DUTY + samples[1] * (1 - DUTY), power.mean_a)

    def test_motors_warm_up_as_on_the_bench_and_at_ksc(self):
        for kind, speed, amps, expected in STEADY_WORK:
            motor = Shaft(kind)
            motor.protected, motor.velocity = False, speed
            reached = []
            for _ in range(600 * 20):
                motor.heat(amps, amps**2, 0.05)
                reached.append(motor.temperature)
            for seconds, celsius in zip((10, 60, 300, 600), expected, strict=True):
                with self.subTest(kind=kind, speed=speed, amps=amps, seconds=seconds):
                    self.assertAlmostEqual(reached[seconds * 20 - 1], celsius, delta=0.5)

    def test_a_motor_set_hot_is_hot_all_through(self):
        # Else a short rest would cool the winding into the cold rest of the motor.
        def after_a_rest(motor):
            for _ in range(round(CUTOUT_REST / 0.05)):
                motor.heat(0, 0, 0.05)
            return motor.temperature

        for kind in (TRACK, CHAIN, BELT):
            hot, only_winding = Shaft(kind), Shaft(kind)
            hot.temperature = only_winding.winding_c = hot.cutout_c + 5
            self.assertEqual(hot.body_c, hot.winding_c)
            self.assertGreater(after_a_rest(hot), hot.cutout_c)
            self.assertLess(after_a_rest(only_winding), hot.cutout_c + 3)

    def test_a_hot_motor_cuts_out_sooner_the_harder_it_works(self):
        def seconds_running(amps, over_c):
            motor = Shaft()
            for step in range(4000):
                motor.temperature = motor.cutout_c + over_c
                motor.protect(amps**2, 0.05)
                if motor.tripped:
                    return step * 0.05
            return None

        self.assertIsNone(seconds_running(CUTOUT_AMPS, -1))
        self.assertAlmostEqual(seconds_running(CUTOUT_AMPS, 1), 1, delta=0.1)
        self.assertLess(seconds_running(CUTOUT_AMPS + 20, 1), 0.2)
        self.assertGreater(seconds_running(CUTOUT_AMPS - 25, 1), 5)

    def test_thermal_cutout_rests_and_starts_again_still_hot(self):
        a = Arena(11, 0, [])
        for motor in (a.power.chain, a.power.left):
            motor.temperature = motor.cutout_c + 5
            motor.tripped, motor.rest_s = True, CUTOUT_REST
        a.step(0.1, 0.1, Tools(0, 175, 0))
        self.assertTrue(a.ladder.load.stalled)
        self.assertEqual(a.travel[0], 0)
        self.assertGreater(a.travel[1], 0)
        for _ in range(round(CUTOUT_REST / 0.05) - 2):
            a.step(0, 0, Tools(0, 175, 0))
        self.assertEqual(a.rig.chain, 0)
        a.step(0, 0, Tools(0, 175, 0))
        self.assertFalse(a.power.chain.tripped)
        self.assertGreater(a.power.chain.temperature, a.power.chain.cutout_c)
        a.step(0, 0, Tools(0, 175, 0))
        self.assertGreater(a.rig.chain, 0)
        self.assertFalse(a.ladder.load.stalled)

    def test_without_the_cutoff_a_hot_motor_keeps_its_torque(self):
        cool, hot = Power(), Power()
        self.assertTrue(hot.thermal_cutoff)
        hot.thermal_cutoff = False
        self.assertFalse(any(shaft.protected for shaft in hot.shafts))
        results = []
        for power, start_c in ((cool, AMBIENT), (hot, hot.chain.cutout_c + 5)):
            power.chain.temperature = start_c
            power.chain.velocity = 175
            load = Load(bite_a=8)
            power.drive(0, 0, 175, 25, (0, 0), load, 0.05)
            power.finish(load, 175, 0.05)
            self.assertFalse(power.chain.tripped)
            results.append(load.current_a)
        self.assertEqual(*results)
        hot.thermal_cutoff = True
        hot.chain.protect((CUTOUT_AMPS + 60) ** 2, 0.05)
        self.assertTrue(hot.chain.tripped)

    def test_a_motor_at_its_limit_says_so(self):
        power = Power()
        power.drive(0.4, 0, 0, LIMIT, (5000, 0), Load(), 0.05)
        self.assertEqual(power.left.velocity, 0)
        self.assertEqual(power.left.current, TRACK_LIMIT)
        self.assertTrue(power.left.limited)
        self.assertFalse(power.right.limited)
        for _ in range(20):
            power.drive(0.2, 0, 0, LIMIT, (0, 0), Load(), 0.05)
        self.assertFalse(power.left.limited)

    def test_stall_release_and_measured_feedback(self):
        a = Arena(11, 0, [])
        a.step(0, 0, Tools(0, 175, 0), chain_limit_a=4)  # less than it takes in the air
        self.assertTrue(a.ladder.load.stalled)
        self.assertEqual(a.ladder.load.current_a, 4)
        a.step(0, 0, Tools())
        self.assertEqual(a.ladder.load.current_a, 0)
        self.assertFalse(a.ladder.load.stalled)
        a.step(0, 0, Tools(0, 175, 0), motor_feedback=True)
        self.assertEqual(a.power.chain.velocity, 175)
        self.assertEqual(a.power.chain.acceleration_a, 0)

    def test_powered_rock_approach_and_retreat(self):
        # Too tall to climb.
        a = Arena(100, 0.3, [['rock', 2.0, 3.8, 0.42, 0.38, 0.32, 'block']])
        a.pose = np.array([0.9, 3.8, 0.0])
        a.attitude()
        for _ in range(70):
            a.step(1.0, 1.0)
        self.assertEqual(a.contact, 'rock')
        self.assertLess(a.travel[0], 70 * 0.05)
        stuck = a.pose[0]
        for _ in range(20):
            a.step(-1.0, -1.0)
        self.assertLess(a.pose[0], stuck - 0.1)


class ShearTests(unittest.TestCase):
    def test_build_up_and_reversal(self):
        d = np.array([[LENGTH, 0.0]])
        initial = np.zeros_like(d)
        once = mobilize(initial, d)
        self.assertAlmostEqual(once[0, 0], 1 - np.exp(-1))
        np.testing.assert_allclose(mobilize(once, d), mobilize(initial, 2 * d))
        self.assertLess(np.linalg.norm(mobilize(once, -d)), np.linalg.norm(once))

    def test_standing_shears_nothing(self):
        a = Arena(11, 0, [])
        a.loose.fill(0.05)
        for _ in range(10):
            a.step(0, 0)
        self.assertEqual(a.shear.mobilized.max(), 0.0)

    def test_sliding_load_reaches_motor(self):
        a = Arena(11, 0, [])
        a.step(0.3, 0.3)
        force = a.shear.force.copy()
        self.assertGreater(force.min(), 0)
        a.step(0.3, 0.3)
        unloaded = Power()
        unloaded.drive(0.3, 0.3, 0, LIMIT, (0, 0), Load(), 0.05)
        unloaded.drive(0.3, 0.3, 0, LIMIT, (0, 0), Load(), 0.05)
        self.assertGreater(a.power.left.current, unloaded.left.current)
