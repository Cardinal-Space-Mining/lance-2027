"""The robot profile and lance's config agree, and tf.json drives the sim (LS-21, #21)."""

import json
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

from lunasim import parameters

# Every shipped profile that reads lance's config.
PROFILES = [
    path.stem
    for path in sorted(parameters.ROBOTS_DIR.glob('*.json'))
    if 'lance_config' in json.loads(path.read_text())
]


def vendored_groups(robot=parameters.DEFAULT_ROBOT):
    return parameters.read_defaults(robot=robot)


def lance_mapping(robot=parameters.DEFAULT_ROBOT):
    return json.loads(parameters.robot_path(robot).read_text())['lance_config']


def lance_tf_in_workspace():
    path = parameters.REPO_DIR.parent / 'lance' / parameters.LANCE_TF
    return path if path.is_file() else None


def sim_lidar_mount(environment):
    """The LiDAR mount a fresh LunaSIM process uses, given extra environment."""
    code = 'from lunasim.sensors.scene import LIDAR; print(LIDAR.tolist())'
    result = subprocess.run(
        [sys.executable, '-c', code],
        env={**os.environ, **environment},
        capture_output=True,
        text=True,
        check=True,
    )
    return json.loads(result.stdout)


class LanceConfigTest(unittest.TestCase):
    @unittest.skipUnless(lance_tf_in_workspace(), "lance's config is not next to LunaSIM")
    def test_vendored_copies_match_lance(self):
        """Fails when someone changes tf.json without updating a profile."""
        self.assertIn('lance1', PROFILES)
        for robot in PROFILES:
            groups = vendored_groups(robot)
            from_lance = parameters.apply_lance_config(
                vendored_groups(robot), lance_mapping(robot), lance_tf_in_workspace()
            )
            for joint, field, group, name in lance_mapping(robot)['joints']:
                with self.subTest(robot=robot, value=f'{group}.{name}', joint=f'{joint} {field}'):
                    self.assertEqual(groups[group][name]['value'], from_lance[group][name]['value'])

    def test_joint_chain_adds_parent_offsets(self):
        joints = {
            'frame_joint': {'origin': {'xyz': [0, 0, 0.13]}},
            'lidar_joint': {'origin': {'xyz': [0.65, 0, 0.42], 'rpy': [2.8, -0.17, -2.1]}},
        }
        origin = parameters.joint_origin(joints, ['frame_joint', 'lidar_joint'])
        self.assertEqual(origin['xyz'], [0.65, 0, 0.13 + 0.42])
        self.assertEqual(origin['rpy'], [2.8, -0.17, -2.1])
        self.assertEqual(
            parameters.joint_origin(joints, 'lidar_joint'), joints['lidar_joint']['origin']
        )

    def test_joint_chain_rejects_a_rotated_parent(self):
        joints = {
            'frame_joint': {'origin': {'xyz': [0, 0, 0.13], 'rpy': [0, 0.1, 0]}},
            'lidar_joint': {'origin': {'xyz': [0.65, 0, 0.42]}},
        }
        with self.assertRaises(ValueError):
            parameters.joint_origin(joints, ['frame_joint', 'lidar_joint'])

    def test_changing_a_mount_in_tf_json_changes_the_sim(self):
        tf = {
            'robot_tf': {
                'lance2': {
                    'robot_description': {
                        'structure': {
                            'joints': {
                                'lidar_joint': {
                                    'origin': {'xyz': [0.6, 0.01, 0.55], 'rpy': [3.0, 0.3, 0]}
                                },
                                'hopper_joint': {
                                    'origin': {'xyz': [-0.45, 0, 0.35], 'rpy': [0, 0.17, 0]}
                                },
                            }
                        }
                    }
                }
            }
        }
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'tf.json'
            path.write_text(json.dumps(tf))
            self.assertEqual(
                sim_lidar_mount({'LUNASIM_LANCE_CONFIG': str(path)}), [0.6, 0.01, 0.55]
            )
        vendored = vendored_groups()['sensors']['lidar_xyz_m']['value']
        self.assertEqual(sim_lidar_mount({'LUNASIM_LANCE_CONFIG': 'none'}), vendored)
