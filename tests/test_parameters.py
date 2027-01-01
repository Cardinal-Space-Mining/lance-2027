"""parameters.json and the robot profile: values documented, overrides applied (LS-22)."""

import json
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

from lunasim import parameters
from lunasim.sim import chassis, contacts, ground


def is_plain_value(value):
    """A number, a name (a file or a CAD part), or a list of plain values: the
    shapes a profile holds, such as a mount's xyz or a table of boxes."""
    if isinstance(value, bool):
        return False
    if isinstance(value, (int, float, str)):
        return True
    if isinstance(value, dict):
        return all(isinstance(key, str) and is_plain_value(item) for key, item in value.items())
    return isinstance(value, list) and all(is_plain_value(item) for item in value)


class ParameterFileTest(unittest.TestCase):
    def test_every_value_has_unit_source_and_reference(self):
        groups = parameters.read_defaults()
        parameters.check(groups)
        for group, entries in groups.items():
            for name, entry in entries.items():
                with self.subTest(parameter=f'{group}.{name}'):
                    self.assertNotEqual(entry['source'], 'override')
                    self.assertTrue(entry['reference'].strip())
                    self.assertTrue(entry['unit'].strip())
                    self.assertTrue(is_plain_value(entry['value']), entry['value'])

    def test_modules_use_the_file(self):
        self.assertEqual(contacts.WALL_FRICTION, parameters.value('walls', 'sliding_friction'))
        self.assertEqual(chassis.EMPTY_MASS_KG, parameters.value('vehicle', 'empty_mass_kg'))
        loose, compact = (
            parameters.value('soil', f'{name}_density_kg_per_m3') for name in ('loose', 'compact')
        )
        self.assertEqual(ground.RATIO, loose / compact)

    def test_bucket_capacity_is_loose_mass(self):
        from lunasim.sim.excavation import BUCKET_M3

        liters = parameters.value('excavation', 'bucket_volume_l')
        self.assertAlmostEqual(BUCKET_M3, liters / 1000)

    def test_unknown_override_is_an_error(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'override.json'
            path.write_text(json.dumps({'soil': {'loose_density': 1500}}))
            with self.assertRaises(KeyError):
                parameters.apply_overrides(parameters.read_defaults(), path)

    def test_override_reaches_the_simulation_and_run_json(self):
        """A one-file change moves the physics, and the run records it."""
        with tempfile.TemporaryDirectory() as folder:
            override = Path(folder) / 'override.json'
            override.write_text(json.dumps({'excavation': {'dump_rate_kg_per_s': 2.5}}))
            environment = {**os.environ, 'LUNASIM_PARAMETERS': str(override)}
            run = Path(folder) / 'run'
            subprocess.run(
                [sys.executable, '-m', 'lunasim', 'run', str(run), '--cpu', '--seconds', '0.2'],
                env=environment,
                check=True,
                capture_output=True,
            )
            info = json.loads((run / 'run.json').read_text())
        self.assertEqual(info['parameters']['excavation']['dump_rate_kg_per_s'], 2.5)
        self.assertEqual(info['parameters_overridden'], ['excavation.dump_rate_kg_per_s'])
        self.assertEqual(info['parameters']['soil'], parameters.resolved()['soil'])


if __name__ == '__main__':
    unittest.main()
