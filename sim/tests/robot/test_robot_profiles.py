"""Other robots run from their profiles alone, with no code changes (LS-39, #39).

tests/robots/compact.json is LANCE-2 scaled down: a narrower gauge, five
support stations instead of seven, a smaller hopper, another LiDAR mount and
no CAD. lunasim/robots/lance1.json is the team's 2024 robot, with a different
track loop, a trencher and its LiDAR on a frame link. Each test starts a fresh
process, because the modules copy profile values into constants when they are
imported.
"""

import json
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np

COMPACT = Path(__file__).parents[1] / 'robots' / 'compact.json'
LANCE1 = Path(__file__).parents[2] / 'lunasim' / 'robots' / 'lance1.json'
# How far below the CAD, or below the tracks where the CAD has nothing, the
# outline that meets the soil reaches at each place of the tool's stroke (m).
OUTLINE_BELOW_CAD = """
import numpy as np
from scipy.ndimage import minimum_filter
from lunasim.robot import envelope
from lunasim.sim import chassis, mechanism
u, v = np.meshgrid(np.arange(-0.9, 0.95, 0.01), np.arange(-0.36, 0.365, 0.01))
deepest = mechanism.pitch_for_depth(mechanism.MAX_DEPTH)
for angle in np.linspace(mechanism.RAISED, deepest, 12):
    outline = chassis.underside(u, v, 0, angle)
    cad = minimum_filter(envelope.envelope(u, v, angle), 5)  # within 2 cm
    print(max(0.0, (np.minimum(cad, 0) - outline).max()))
"""


def run_python(code, robot=COMPACT, **environment):
    result = subprocess.run(
        [sys.executable, '-c', code],
        env={**os.environ, 'LUNASIM_ROBOT': str(robot), 'OPENBLAS_NUM_THREADS': '1', **environment},
        capture_output=True,
        text=True,
    )
    return result


def record_cycle(robot, folder, seconds=3):
    """run.json, physics.csv and raw.npz of the start of a CPU dig cycle."""
    out = folder / 'run'
    result = subprocess.run(
        [sys.executable, '-m', 'lunasim', '--robot', str(robot), 'run', str(out)]
        + ['--cpu', '--plan', 'cycle.json', '--seconds', str(seconds), '--camera-stride', '20'],
        env={**os.environ, 'OPENBLAS_NUM_THREADS': '1'},
        capture_output=True,
        text=True,
    )
    if result.returncode:
        raise AssertionError(result.stderr[-2000:])
    info = json.loads((out / 'run.json').read_text())
    physics = np.loadtxt(out / 'physics.csv', delimiter=',')
    return info, physics, dict(np.load(out / 'raw.npz'))


def check_cycle(test, physics, raw):
    test.assertFalse(np.isnan(physics).any())
    test.assertLess(np.abs(physics[:, 7]).max(), 1e-6)  # mass error, kg
    test.assertGreater(physics[:, 4].max(), 0)  # the hopper filled
    test.assertGreater(len(raw['pts_mm']), 0)


class CompactRobotTest(unittest.TestCase):
    def test_every_value_is_documented(self):
        from lunasim import parameters

        parameters.check(parameters.read_defaults(robot=str(COMPACT)))

    def test_dimensions_come_from_the_profile(self):
        code = (
            'import json; from lunasim.sim import belts, chassis, contacts; '
            'from lunasim.sensors import scene; '
            'print(json.dumps([len(belts.AXLES), chassis.TRACK_GAUGE, '
            'scene.LIDAR.tolist(), contacts.COLLISION_SECTIONS[1]]))'
        )
        result = run_python(code)
        self.assertEqual(result.returncode, 0, result.stderr)
        stations, gauge, lidar, section = json.loads(result.stdout)
        profile = json.loads(COMPACT.read_text())
        self.assertEqual(stations, 5)
        self.assertEqual(gauge, 2 * profile['tracks']['half_gauge_m']['value'])
        self.assertEqual(lidar, profile['sensors']['lidar_xyz_m']['value'])
        self.assertEqual(section, profile['footprint']['collision_sections']['value'][1])

    def test_records_a_dig_cycle(self):
        with tempfile.TemporaryDirectory() as folder:
            info, physics, raw = record_cycle(COMPACT, Path(folder))
            self.assertEqual(info['robot'], 'compact')
            self.assertEqual(info['parameters']['tracks']['num_support_stations'], 5)
            check_cycle(self, physics, raw)
            np.testing.assert_allclose(raw['T_base_lidar'][:3, 3], [0.44, 0.0, 0.50])

    def test_bridge_model_steps(self):
        code = (
            'from lunasim.ros.session import SimSession\n'
            's = SimSession(seed=3, clean=True)\n'
            's.talons.enabled = True\n'
            's.talons.receive("track_left", 2, 30)\n'
            's.talons.receive("track_right", 2, 30)\n'
            'for i in range(10):\n'
            '    tick = s.step()\n'
            'print(tick.base_position_m[0] > s.arena.start[0], tick.scan.range_mm.any())\n'
        )
        result = run_python(code)
        self.assertEqual(result.returncode, 0, result.stderr[-2000:])
        self.assertEqual(result.stdout.split(), ['True', 'True'])

    def test_inconsistent_profile_is_rejected(self):
        profile = json.loads(COMPACT.read_text())
        profile['tracks']['contact_profile_half_length_m']['value'] = 0.2
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'broken.json'
            path.write_text(json.dumps(profile))
            result = run_python('import lunasim.sim.chassis', robot=path)
        self.assertNotEqual(result.returncode, 0)
        self.assertIn('contact_profile_half_length_m', result.stderr)


class OutlineTest(unittest.TestCase):
    def test_the_soil_meets_nothing_the_robot_does_not_have(self):
        # A plate left behind when an angle changed once lifted LANCE-1 off its
        # tracks as the tool came down.
        for robot in ('lance1', 'lance2'):
            with self.subTest(robot):
                result = run_python(OUTLINE_BELOW_CAD, robot)
                self.assertEqual(result.returncode, 0, result.stderr[-2000:])
                self.assertLess(max(map(float, result.stdout.split())), 0.02)


class Lance1Test(unittest.TestCase):
    def test_every_value_is_documented(self):
        from lunasim import parameters

        parameters.check(parameters.read_defaults(robot='lance1'))

    def test_records_a_dig_cycle(self):
        with tempfile.TemporaryDirectory() as folder:
            # Its cutter takes three seconds from where it travels to the ground.
            info, physics, raw = record_cycle('lance1', Path(folder), seconds=6)
        profile = json.loads(LANCE1.read_text())
        self.assertEqual(info['robot'], 'lance1')
        self.assertEqual(info['parameters']['tracks']['half_gauge_m'], 0.318)
        check_cycle(self, physics, raw)
        lidar = profile['sensors']['lidar_xyz_m']['value']
        np.testing.assert_allclose(raw['T_base_lidar'][:3, 3], lidar)
        # The hopper starts at the cutting angle, not at LANCE-2's.
        self.assertEqual(physics[0, 16], profile['hopper']['carry_angle_rad']['value'])
