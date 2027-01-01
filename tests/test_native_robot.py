'''A native mac robot: its setup checklist items (Apple container, the CAN
kernel, the Phoenix image, the lidar's adapter), and keeping a native run and
the mac's VM from both taking the CANables.'''

import asyncio
import importlib.util
import subprocess
import types
import unittest
from unittest import mock

from backend.core import AGENT_SOURCE_PATH
from backend.runs import PlanError, Planner, canConflict, canHolder
from backend.setup import ADDRESS_FIXES, WORKSPACE_FIXES, Setup, scriptFor
from backend.vm import VmController


spec = importlib.util.spec_from_file_location('orca_agent', AGENT_SOURCE_PATH)
agent = importlib.util.module_from_spec(spec)
spec.loader.exec_module(agent)

READY = {'container_version': '1.7.1', 'container_pinned': '1.7.1',
         'rosetta_off': 'yes', 'kernel': '/k/vmlinux-6.18.56-can',
         'kernel_version': '6.18.56', 'kernel_base_version': '6.18.56',
         'image_recipe': 'abc', 'image_built_recipe': 'abc',
         'driver_built': 'yes'}


def states(status):
    return {item[0]: item[2] for item in agent.containerChecks(status)}


class ContainerChecksTest(unittest.TestCase):

    def test_ready_mac(self):
        self.assertEqual(set(states(READY).values()), {'ok'})

    def test_missing_or_other_container_version(self):
        self.assertEqual(states({**READY, 'container_version': ''})[
            'container-tool'], 'todo')
        self.assertEqual(states({**READY, 'container_version': '1.8.0'})[
            'container-tool'], 'todo')

    def test_rosetta(self):
        self.assertEqual(states({**READY, 'rosetta_off': 'no'})[
            'container-config'], 'todo')

    def test_kernel_missing_or_built_from_another_kernel(self):
        self.assertEqual(states({**READY, 'kernel': ''})['can-kernel'],
                         'todo')
        self.assertEqual(states({**READY, 'kernel_base_version': '6.19.2'})[
            'can-kernel'], 'todo')
        # container not installed yet: the kernel there is fine
        self.assertEqual(states({**READY, 'kernel_base_version': ''})[
            'can-kernel'], 'ok')

    def test_image_changed_unrecorded_or_driver_missing(self):
        for change in ({'image_built_recipe': 'old'},
                       {'image_built_recipe': ''}, {'driver_built': 'no'}):
            with self.subTest(change):
                self.assertEqual(states({**READY, **change})['phoenix-image'],
                                 'todo')

    def test_status_lines_are_parsed(self):
        output = ''.join('%s=%s\n' % item for item in READY.items())
        with mock.patch.object(agent.os.path, 'isfile', return_value=True), \
                mock.patch.object(agent, 'runCommand', return_value=output):
            self.assertEqual(agent.phoenixContainerStatus('/ws'), READY)


class LidarAdapterTest(unittest.TestCase):

    def test_found_or_missing(self):
        with mock.patch.object(agent, 'networkServicesWithAddress',
                               return_value={'USB 10/100/1000 LAN':
                                             '10.11.10.1'}):
            self.assertEqual(agent.lidarAdapterCheck('10.11.10.1')[2], 'ok')
            self.assertEqual(agent.lidarAdapterCheck('10.11.10.9')[2], 'todo')

    def test_manual_addresses_from_networksetup(self):
        outputs = {
            ('networksetup', '-listallnetworkservices'):
                'An asterisk (*) denotes that a network service is '
                'disabled.\nEthernet\n*USB 10/100/1000 LAN\nWi-Fi\n',
            ('networksetup', '-getinfo', 'Ethernet'):
                'DHCP Configuration\nIP address: 10.180.0.71\n',
            ('networksetup', '-getinfo', 'USB 10/100/1000 LAN'):
                'Manual Configuration\nIP address: 10.11.10.1\n'
                'Subnet mask: 255.255.255.0\n',
            ('networksetup', '-getinfo', 'Wi-Fi'): 'DHCP Configuration\n',
        }
        with mock.patch.object(agent, 'runCommand',
                               side_effect=lambda args: outputs[tuple(args)]):
            self.assertEqual(agent.networkServicesWithAddress(),
                             {'USB 10/100/1000 LAN': '10.11.10.1'})


class ContainerRunningTest(unittest.TestCase):

    def running(self, apiserver, listing):
        def run(args, timeout_s=None):
            if args[0] == 'pgrep':
                return '123\n' if apiserver else None
            return listing
        with mock.patch.object(agent, 'IS_MACOS', True), \
                mock.patch.object(agent.os.path, 'exists', return_value=True), \
                mock.patch.object(agent, 'runCommand', side_effect=run):
            return agent.phoenixContainerRunning()

    def test_services_stopped(self):
        self.assertFalse(self.running(False, None))

    def test_listed_or_not(self):
        phoenix = '[{"configuration": {"id": "phoenix"}, "status": "running"}]'
        other = '[{"configuration": {"id": "other"}, "status": "running"}]'
        self.assertTrue(self.running(True, phoenix))
        self.assertFalse(self.running(True, other))
        self.assertFalse(self.running(True, '[]'))
        self.assertFalse(self.running(True, 'not json'))


def macLink(vm_running, platform='macos', phoenix_container=False):
    machine = types.SimpleNamespace(
        id='robot-mac', label='Robot mac', workspace='~/ws', is_local=False,
        config_addresses={}, vm=types.SimpleNamespace(guest='robot-vm'))
    return types.SimpleNamespace(machine=machine, connection=object(), state={
        'connection': {'state': 'online'},
        'workspace': {'has_install': True, 'fingerprint': 'f'},
        'info': {'home': '/Users/lance', 'platform': platform},
        'stats': {'interfaces': []},
        'vm': {'is_running': vm_running,
               'phoenix_container': phoenix_container},
    })


class FakeConfig:

    def overlayFor(self, arguments, settings, key, constants):
        return None, {}, {'selected': {}}, []


class FakeOrca:

    def __init__(self, link, runs=()):
        self.links = [link]
        self.links_by_id = {link.machine.id: link}
        self.runs = {run.run_id: run for run in runs}

    def referenceFingerprint(self):
        return 'f'

    def lanceConfig(self):
        return FakeConfig()


SCENARIO = {
    'id': 'competition', 'label': 'Competition', 'options': {},
    'roles': {'robot': {'default': 'robot-mac'}},
    'processes': [{'key': 'robot', 'role': 'robot',
                   'lance': {'args': {}, 'flags': ['--canbus']}}],
}


def fakeRun(state, flags):
    return types.SimpleNamespace(
        run_id='r1', label='Competition', kind='launch',
        snapshot=lambda: {'state': state},
        plan={'processes': [{'machine_id': 'robot-mac', 'flags': flags}]})


class CanOwnerTest(unittest.TestCase):

    def test_native_launch_while_the_vm_runs(self):
        plan = Planner(FakeOrca(macLink(vm_running=True))).plan(SCENARIO, {})
        process = plan['processes'][0]
        self.assertIn('VM is running', process['error'])
        self.assertEqual(process['fix'], {
            'kind': 'vm-stop', 'machine_id': 'robot-mac',
            'label': 'Shut down the VM'})
        self.assertEqual(len(plan['errors']), 1)

    def test_no_conflict(self):
        for link in (macLink(vm_running=False),
                     macLink(vm_running=True, platform='linux')):
            with self.subTest(link.state['info']['platform']):
                self.assertIsNone(canConflict(link))
        plan = Planner(FakeOrca(macLink(vm_running=False))).plan(SCENARIO, {})
        self.assertEqual(plan['errors'], [])

    def test_vm_start_refused_while_a_native_run_holds_the_canables(self):
        link = macLink(vm_running=False)
        orca = FakeOrca(link, [fakeRun('running', ['--canbus'])])
        self.assertIn('Competition', canHolder(orca, link))
        with self.assertRaises(PlanError):
            VmController(orca).check(link, 'start', link.state['vm'])
        # other actions are unaffected
        VmController(orca).check(link, 'backup', link.state['vm'])

    def test_finished_or_canless_runs_hold_nothing(self):
        link = macLink(vm_running=False)
        for run in (fakeRun('finished', ['--canbus']), fakeRun('running', [])):
            with self.subTest(run.snapshot()['state']):
                self.assertIsNone(canHolder(FakeOrca(link, [run]), link))

    def test_container_started_outside_orca(self):
        link = macLink(vm_running=False, phoenix_container=True)
        self.assertIn('outside Orca', canHolder(FakeOrca(link), link))


class FixScriptsTest(unittest.TestCase):

    def test_fixes_are_valid_bash(self):
        fixes = {key: WORKSPACE_FIXES[key] for key in (
            'container-tool', 'container-config', 'can-kernel',
            'phoenix-image')}
        fixes.update(ADDRESS_FIXES)
        for check_id, (title, body) in fixes.items():
            with self.subTest(check_id):
                result = subprocess.run(
                    ['bash', '-n'], input=scriptFor(check_id, title, body),
                    capture_output=True, text=True)
                self.assertEqual(result.returncode, 0, result.stderr)
                self.assertEqual(Setup(None).fixFor(check_id),
                                 {'kind': 'terminal'})


class LidarFixTest(unittest.TestCase):

    def fixScript(self, address):
        written = {}

        async def call(method, params):
            written.update(params)
            return {'path': params['path']}

        link = types.SimpleNamespace(machine=types.SimpleNamespace(
            label='Robot mac', workspace='~/ws'), call=call)
        orca = types.SimpleNamespace(lanceConfig=lambda: types.SimpleNamespace(
            constant=lambda name: address))
        asyncio.run(Setup(orca).fixCommand(link, 'lidar-adapter'))
        return written['content']

    def test_script_gets_the_configured_address(self):
        self.assertIn('ADDRESS=10.11.10.1\n', self.fixScript('10.11.10.1'))

    def test_odd_or_missing_address_is_refused(self):
        for address in (None, '10.11.10.1; reboot', {'a': 1}):
            with self.subTest(address), self.assertRaises(PlanError):
                self.fixScript(address)


if __name__ == '__main__':
    unittest.main()
