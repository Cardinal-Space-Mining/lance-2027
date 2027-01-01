'''Where a shell from a machine card starts.'''

import types
import unittest

from backend.core import shellDirectory


def link(workspace=None, exists=None, csm_vm_path=None):
    machine = types.SimpleNamespace(
        workspace=workspace,
        vm=types.SimpleNamespace(csm_vm_path=csm_vm_path)
        if csm_vm_path else None)
    state = {'workspace': None if exists is None else {'exists': exists}}
    return types.SimpleNamespace(machine=machine, state=state)


class ShellDirectoryTest(unittest.TestCase):

    def test_vm_host_with_its_workspace_set_up_starts_there(self):
        self.assertEqual(shellDirectory(link('~/code/lance-ws', True,
                                             '~/code/csm-vm')),
                         '~/code/lance-ws')

    def test_vm_host_without_a_workspace_there_starts_in_csm_vm(self):
        self.assertEqual(shellDirectory(link('~/code/lance-ws', False,
                                             '~/code/csm-vm')),
                         '~/code/csm-vm')
        self.assertEqual(shellDirectory(link(None, None, '~/code/csm-vm')),
                         '~/code/csm-vm')

    def test_other_machines(self):
        self.assertEqual(shellDirectory(link('~/lance-ws', True)),
                         '~/lance-ws')
        # not reported yet: the workspace anyway (as before)
        self.assertEqual(shellDirectory(link('~/lance-ws')), '~/lance-ws')
        self.assertEqual(shellDirectory(link()), '~')


if __name__ == '__main__':
    unittest.main()
