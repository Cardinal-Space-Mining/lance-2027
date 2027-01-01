'''The setup checklist's fix scripts and inventory roles.'''

import asyncio
import os
import subprocess
import tempfile
import types
import unittest
from unittest import mock

from backend import setup
from backend.inventory import SETUP_TAGS, InventoryError, parseMachine
from backend.runs import PlanError
from backend.setup import FIXES, WORKSPACE_FIXES, Setup, scriptFor


class SetupTest(unittest.TestCase):

    def test_every_fix_script_is_valid_bash(self):
        for check_id, (title, body) in FIXES.items():
            with self.subTest(check_id):
                script = scriptFor(check_id, title, body)
                result = subprocess.run(['bash', '-n'], input=script,
                                        capture_output=True, text=True)
                self.assertEqual(result.returncode, 0, result.stderr)
                self.assertTrue(script.startswith('#!/bin/bash'))
                self.assertIn('set -e', script)

    def test_sudoers_rules_are_narrow_and_checked(self):
        for check_id in ('can-sudo', 'vm-sudo'):
            body = FIXES[check_id][1]
            with self.subTest(check_id):
                self.assertIn('visudo -cf', body)
                self.assertIn('NOPASSWD:', body)
                self.assertNotIn('NOPASSWD: ALL', body)
                self.assertIn('-m 0440', body)

    def test_workspace_fix_scripts_are_valid_bash(self):
        for check_id, (title, body) in WORKSPACE_FIXES.items():
            with self.subTest(check_id):
                script = scriptFor(check_id, title,
                                   'WORKSPACE="$HOME"/lance-ws\n' + body)
                result = subprocess.run(['bash', '-n'], input=script,
                                        capture_output=True, text=True)
                self.assertEqual(result.returncode, 0, result.stderr)

    def test_power_rule_is_narrow(self):
        body = FIXES['power-sudo'][1]
        self.assertIn('visudo -cf', body)
        self.assertIn('NOPASSWD: /usr/bin/powermetrics', body)
        # pmset only for switching low power mode, not any pmset setting
        self.assertIn('/usr/bin/pmset -a lowpowermode 0', body)
        self.assertIn('/usr/bin/pmset -a lowpowermode 1', body)
        self.assertNotIn('/usr/bin/pmset,', body)
        self.assertNotIn('/usr/bin/pmset "', body)
        self.assertIn('-m 0440', body)

    def test_firewall_rule_is_limited_to_the_workspace(self):
        body = WORKSPACE_FIXES['ros-firewall'][1]
        self.assertIn('visudo -cf', body)
        self.assertIn('-m 0440', body)
        self.assertIn('$FIREWALL --add $REAL_WORKSPACE/*', body)
        self.assertIn('$FIREWALL --unblockapp $REAL_WORKSPACE/*', body)
        self.assertNotIn('NOPASSWD: ALL', body)
        self.assertNotIn('$FIREWALL *', body)
        self.assertNotIn('--add *', body)
        self.assertNotIn('--unblockapp *', body)

    def test_workspace_fix_gets_the_machine_workspace(self):
        link = types.SimpleNamespace(machine=types.SimpleNamespace(
            workspace='~/lance-ws', label='mac'))
        written = {}

        async def call(method, params):
            written.update(params)
            return {'path': params['path']}
        link.call = call
        orca = types.SimpleNamespace()
        command = asyncio.run(Setup(orca).fixCommand(link, 'pixi'))
        self.assertEqual(command[0], '/bin/bash')
        self.assertIn('WORKSPACE="$HOME"/lance-ws\n', written['content'])
        self.assertIn('src/project/pixi/pixi.toml', written['content'])
        link.machine.workspace = '~/lance ws; rm -rf /'
        with self.assertRaises(PlanError):
            asyncio.run(Setup(orca).fixCommand(link, 'ros-firewall'))

    def test_inventory_roles(self):
        machine = parseMachine({'id': 'robot', 'setup': ['can']}, 'test')
        self.assertEqual(machine.setup, ['can'])
        self.assertEqual(set(SETUP_TAGS), {'can', 'sharing'})
        with self.assertRaises(InventoryError):
            parseMachine({'id': 'robot', 'setup': ['flying']}, 'test')


class PushRunVmTest(unittest.TestCase):
    '''"Update run-vm.sh" copies this laptop's run-vm.sh and its lib/ to a
    machine; the script it writes swaps them in.'''

    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        root = directory.name
        self.laptop = os.path.join(root, 'laptop', 'csm-vm')
        self.home = os.path.join(root, 'machine-home')
        self.machine = os.path.join(self.home, 'code', 'csm-vm')
        os.makedirs(os.path.join(self.laptop, 'lib'))
        os.makedirs(os.path.join(self.machine, 'lib'))
        self.write(self.laptop, 'run-vm.sh',
                   '#!/bin/bash\nsource "$SCRIPTPATH/lib/common.sh"\n'
                   'echo "--overlay new"\n')
        self.write(self.laptop, 'lib/common.sh', 'new common\n')
        self.write(self.machine, 'run-vm.sh', '#!/bin/bash\necho old\n')
        self.write(self.machine, 'lib/common.sh', 'old common\n')

    def write(self, folder, name, text):
        with open(os.path.join(folder, name), 'w') as file:
            file.write(text)

    def read(self, folder, name):
        with open(os.path.join(folder, name)) as file:
            return file.read()

    def push(self):
        home = self.home

        async def call(method, params):
            assert method == 'file.write'
            path = params['path'].replace('~', home, 1)
            with open(path, 'w') as file:
                file.write(params['content'])

        link = types.SimpleNamespace(
            call=call, machine=types.SimpleNamespace(
                vm=types.SimpleNamespace(csm_vm_path='~/code/csm-vm')))
        with mock.patch.object(setup, 'localRunVm', return_value=os.path.join(
                self.laptop, 'run-vm.sh')):
            return asyncio.run(Setup(None).pushRunVm(link))

    def test_swaps_in_the_script_and_its_libraries(self):
        title, body = self.push()
        result = subprocess.run(
            ['bash', '-c', scriptFor('csm-vm', title, body)],
            env=dict(os.environ, HOME=self.home), capture_output=True,
            text=True)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn('--overlay new', result.stdout)
        self.assertEqual(self.read(self.machine, 'lib/common.sh'),
                         'new common\n')
        self.assertEqual(self.read(self.machine, 'lib.bak/common.sh'),
                         'old common\n')
        self.assertIn('echo old', self.read(self.machine, 'run-vm.sh.bak'))
        self.assertEqual(sorted(os.listdir(self.machine)),
                         ['lib', 'lib.bak', 'run-vm.sh', 'run-vm.sh.bak'])

    def test_refuses_a_checkout_missing_a_library(self):
        os.remove(os.path.join(self.laptop, 'lib', 'common.sh'))
        with self.assertRaises(PlanError):
            self.push()


if __name__ == '__main__':
    unittest.main()


class SetupGroupsTest(unittest.TestCase):

    @staticmethod
    def check(check_id, state, fix='terminal'):
        return {'id': check_id, 'title': check_id, 'state': state,
                'detail': '', 'fix': {'kind': fix} if fix else None}

    def test_every_check_the_agent_reports_has_a_group(self):
        source = open(os.path.join(os.path.dirname(__file__), '..', 'agent',
                                   'orca_agent.py')).read()
        import re
        reported = set(re.findall(r"check\('([a-z-]+)'", source)) | set(
            re.findall(r"\(\('([a-z-]+)'", source)) | set(
            re.findall(r"return \('([a-z-]+)'", source))
        grouped = {check_id for *_, ids in setup.GROUPS for check_id in ids}
        self.assertTrue({'reboot-sudo', 'container-tool', 'lidar-adapter',
                         'ros-firewall', 'pixi'} <= reported)
        self.assertEqual(reported - grouped, set())

    def test_groups_take_the_worst_state_and_list_what_to_fix(self):
        checks = [self.check('workspace', 'todo', fix='link'),
                  self.check('rsync', 'ok'),
                  self.check('reboot-sudo', 'optional'),
                  self.check('container-tool', 'todo'),
                  self.check('can-kernel', 'ok'),
                  self.check('phoenix-image', 'todo'),
                  self.check('something-new', 'todo')]
        groups = {group['id']: group for group in setup.groupChecks(checks)}
        self.assertEqual(list(groups), ['manage', 'build', 'robot',
                                        'network'])
        self.assertEqual(groups['manage']['state'], 'optional')
        self.assertEqual(groups['manage']['fix']['check_ids'],
                         ['reboot-sudo'])
        # the workspace is fixed on the Deploy page, not in a script
        self.assertEqual(groups['build']['state'], 'todo')
        self.assertIsNone(groups['build']['fix'])
        # in GROUPS' order, not the agent's
        self.assertEqual(groups['robot']['check_ids'],
                         ['container-tool', 'can-kernel', 'phoenix-image'])
        self.assertEqual(groups['robot']['fix']['check_ids'],
                         ['container-tool', 'phoenix-image'])
        self.assertEqual(groups['network']['check_ids'], ['something-new'])

    def test_group_script_runs_each_step_in_a_subshell_and_stops(self):
        script = setup.groupScript('robot', 'Robot hardware', [
            ('First "step"', 'cd /\nexit 3\n'), ('Second', 'echo second\n')])
        with tempfile.NamedTemporaryFile('w', suffix='.sh') as file:
            file.write(script)
            file.flush()
            result = subprocess.run(['/bin/bash', file.name],
                                    capture_output=True, text=True)
        self.assertEqual(result.returncode, 3)
        self.assertIn("== First 'step' ==", result.stdout)
        self.assertNotIn('== Second ==', result.stdout)
        self.assertNotIn('Done.', result.stdout)

    def test_group_fix_writes_one_script_with_the_steps_in_order(self):
        link = types.SimpleNamespace(machine=types.SimpleNamespace(
            id='mac', workspace='~/lance-ws', label='mac'))
        link.state = {'setup': {'groups': setup.groupChecks([
            self.check('phoenix-image', 'todo'),
            self.check('container-tool', 'todo'),
            self.check('can-kernel', 'ok')])}}
        written = {}

        async def call(method, params):
            written.update(params)
            return {'path': '/home/me/.orca/setup.sh'}
        link.call = call
        command = asyncio.run(Setup(types.SimpleNamespace())
                              .groupFixCommand(link, 'robot'))
        self.assertEqual(command, ['/bin/bash', '/home/me/.orca/setup.sh'])
        self.assertEqual(written['path'], '~/.orca/setup-robot.sh')
        content = written['content']
        self.assertLess(content.index('container.sh" install'),
                        content.index('container.sh" image'))
        self.assertNotIn('container.sh" kernel', content)
        self.assertEqual(content.count('WORKSPACE="$HOME"/lance-ws\n'), 2)
        subprocess.run(['bash', '-n'], input=content, text=True, check=True)
        with self.assertRaises(PlanError):
            asyncio.run(Setup(types.SimpleNamespace())
                        .groupFixCommand(link, 'vm'))
