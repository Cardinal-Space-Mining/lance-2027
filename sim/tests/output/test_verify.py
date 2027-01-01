"""Plan verification should take exactly the recorder's ticks."""

import json
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

from lunasim import SCENARIO_DIR
from lunasim.output import record, verify


class VerificationTests(unittest.TestCase):
    def test_seeds(self):
        self.assertEqual(verify.parse_seeds('3,8-10'), [3, 8, 9, 10])
        for text in ('', '2,1-3', '3-1', '-1'):
            with self.assertRaises(ValueError):
                verify.parse_seeds(text)

    def test_command_limits(self):
        plan = dict(commands=[[1000, 0.1, 0.1, 0, False]])
        self.assertEqual(len(record.expand_commands(plan, None, True)), 18000)
        self.assertEqual(len(record.expand_commands(plan, 0.2, False)), 4)
        with self.assertRaises(ValueError):
            record.expand_commands(dict(commands=[]), None, True)

    def test_failed_seed_replay_limit(self):
        def fake(seed, *_):
            return dict(seed=seed, failed=['blocked ticks'])

        with (
            tempfile.TemporaryDirectory() as tmp,
            patch.object(verify, 'run_trial', fake),
            patch.object(verify, 'replay') as replay,
            patch.object(verify.os, 'nice', create=True),
            patch.dict(verify.os.environ),
            self.assertRaises(SystemExit) as error,
        ):
            root = Path(tmp) / 'out'
            try:
                verify.main([str(root), '--seeds', '41-42', '--replay-failures', '1'])
            finally:
                self.assertEqual(
                    json.loads((root / 'summary.json').read_text())['failed'], [41, 42]
                )
                self.assertEqual(replay.call_count, 1)
                self.assertEqual(replay.call_args.args[1], 41)
        self.assertEqual(error.exception.code, 1)

    def test_cpu_profile(self):
        with (
            tempfile.TemporaryDirectory() as tmp,
            patch.object(verify.os, 'nice', create=True),
            patch.dict(verify.os.environ),
        ):
            out = Path(tmp) / 'run'
            verify.main([str(out), '--plan', 'cycle.json', '--seconds', '0.1', '--profile-cpu'])
            profile = (out / 'cpu-7.txt').read_text()
            self.assertIn('physics_step', profile)
            self.assertNotIn('from_plan', profile)
            self.assertEqual(json.loads((out / 'results.jsonl').read_text())['sim_s'], 0.1)

    def test_sensor_parity(self):
        plan = json.loads((SCENARIO_DIR / 'cycle.json').read_text())
        commands = record.expand_commands(plan, 0.1, False)
        settings = SimpleNamespace(
            lidar_stride=1,
            min_litres=None,
            max_blocked=0,
            profile_cpu=False,
            scene_options={'battery': 0.75},
        )
        got = verify.run_trial(7, plan, commands, settings)
        self.assertEqual(got['lidar_sweeps'], 3)
        self.assertGreater(got['returns'], 0)
        json.dumps(got, allow_nan=False)
        a = record.Arena.from_plan(7, plan, battery=0.75)
        for command in commands:
            a.step(*command)
        np.testing.assert_array_equal(a.pose, got['pose'])
        self.assertEqual(verify.hashlib.sha256(a.z.tobytes()).hexdigest(), got['terrain_sha256'])


class TestPowerLog(unittest.TestCase):
    def test_energy_and_trip(self):
        from lunasim.output.energy import PowerLog
        from lunasim.sim.power import Power

        power = Power(battery=0.75)
        log = PowerLog(power)
        power.left.tripped = True
        power.voltage, power.supply_a = 20.0, 10.0
        power.battery.draw(10.0, 0.05)
        log.tick()
        result = log.result()
        self.assertEqual(result['start_percent'], 75.0)
        self.assertLess(result['end_percent'], 75.0)
        self.assertEqual(result['motors']['left']['tripped_s'], 0.05)
        self.assertEqual(result['minimum_v'], 20.0)
        self.assertAlmostEqual(result['energy_wh'], 10 / 3600)
        self.assertIsNone(PowerLog(Power()).result()['start_percent'])
