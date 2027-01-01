'''Launch-config resolution and overlays, against this workspace's real
lance config (skipped when Orca isn't inside a workspace).'''

import os
import types
import unittest

from backend.core import ORCA_ROOT
from backend.lance_config import ConfigError, LanceConfig


WORKSPACE = os.path.dirname(os.path.dirname(ORCA_ROOT))
HAS_CONFIG = os.path.isfile(os.path.join(
    WORKSPACE, 'src', 'lance', 'config', 'launch.json'))


@unittest.skipUnless(HAS_CONFIG, 'no lance workspace around Orca')
class LanceConfigTest(unittest.TestCase):

    def setUp(self):
        self.config = LanceConfig(WORKSPACE)

    def test_dev_preset_selects_others(self):
        selected = self.config.resolve({'dev': 'robot_motor_sim'})['selected']
        self.assertEqual(selected['dev'], 'robot_motor_sim')
        self.assertIn('redux', selected)

    def test_overlay_derives_from_selected_preset(self):
        arguments = {'dev': 'robot_motor_sim'}
        parent = self.config.resolve(arguments)['selected']['redux']
        overlay, extra, final, constants = self.config.overlayFor(
            arguments, {'redux': {'client_hostname': '10.1.2.3'}}, 'robot')
        self.assertEqual(constants, [])
        self.assertEqual(extra, {'redux': 'orca_robot'})
        self.assertEqual(overlay['pragma:import'], ['launch.json'])
        derived = overlay['redux']['orca_robot']
        self.assertEqual(derived['pragma:derived'], parent)
        self.assertEqual(final['selected']['redux'], 'orca_robot')
        self.assertEqual(final['config']['redux']['client_hostname'],
                         '10.1.2.3')

    def test_nothing_to_change_means_no_overlay(self):
        overlay, extra, final, constants = self.config.overlayFor(
            {'dev': 'robot_motor_sim'}, {}, 'robot', {})
        self.assertIsNone(overlay)
        self.assertEqual(extra, {})

    def test_constants_replace_addresses(self):
        name = 'ip.net1.mac_vm_eth'
        was = self.config.constant(name)
        self.assertIsNotNone(was)
        overlay, extra, final, constants = self.config.overlayFor(
            {'dev': 'robot_motor_sim'}, {}, 'robot', {
                name: '10.9.9.9',
                'ip.net1.mochapanda': self.config.constant(
                    'ip.net1.mochapanda'),           # unchanged: left out
                'ip.net1.no_such_machine': '1.1.1.1',  # unknown: left out
            })
        self.assertEqual(constants, [{'name': name, 'value': '10.9.9.9',
                                      'was': was}])
        self.assertEqual(overlay['pragma:constants'],
                         {'ip': {'net1': {'mac_vm_eth': '10.9.9.9'}}})
        self.assertEqual(extra, {})
        # Presets that use the constant see the new address.
        resolved = self.config.resolve(
            {'dev': 'robot_motor_sim'})['selected']
        self.assertEqual(final['selected'], resolved)

    def test_overlay_on_disabled_action(self):
        with self.assertRaises(ConfigError):
            self.config.overlayFor({'dev': 'robot_motor_sim'},
                                   {'no_such_action': {'x': 1}}, 'robot')


if __name__ == '__main__':
    unittest.main()


class ConfigFilesTest(unittest.TestCase):
    '''Loading the config files, whatever state an edit leaves them in: a
    problem is a ConfigError (shown where the config is used), never an
    exception that fails the page snapshot.'''

    def setUp(self):
        import json
        import tempfile
        from unittest import mock
        self.json = json
        self.root = tempfile.mkdtemp()
        self.directory = os.path.join(self.root, 'src', 'lance', 'config')
        os.makedirs(self.directory)
        self.write('launch.json', {'pragma:import': ['presets.json'],
                                   'pragma:constants': {'ip': {'a': '1.2.3.4'}}})
        self.write('presets.json', {'robot': {}})

        def resolve(data, path):  # launch-utils' merge, enough of it
            merged = dict(data)
            for name in merged.pop('pragma:import', []):
                with open(os.path.join(self.directory, name)) as file:
                    block = json.load(file)
                block.pop('pragma:import', None)
                merged.update(block)
            return merged

        def load(path):
            with open(path) as file:
                return json.load(file), path
        common = types.SimpleNamespace(try_load_json=load,
                                       resolve_json_imports=resolve)
        patcher = mock.patch('backend.lance_config.LaunchUtils',
                             lambda root: types.SimpleNamespace(common=common))
        patcher.start()
        self.addCleanup(patcher.stop)

    def write(self, name, data):
        with open(os.path.join(self.directory, name), 'w') as file:
            file.write(self.json.dumps(data))

    def test_an_editor_lock_file_is_ignored(self):
        os.symlink('someone@host.1234', os.path.join(self.directory,
                                                     '.#launch.json'))
        config = LanceConfig(self.root)
        self.assertEqual(config.addressConstants(), {'ip.a': '1.2.3.4'})

    def test_a_file_that_is_not_an_object_is_a_config_error(self):
        config = LanceConfig(self.root)
        config.load()
        with open(os.path.join(self.directory, 'presets.json'), 'w') as file:
            file.write('[1, 2]')
        os.utime(os.path.join(self.directory, 'presets.json'), (1, 1))
        with self.assertRaises(ConfigError):
            config.load()
