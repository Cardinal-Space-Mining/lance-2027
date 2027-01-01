'''Reading rsync's itemized output.'''

import asyncio
import types
import unittest

from backend.deploy import Deployer, summarizeItemized
from backend.runs import PlanError


class SummarizeItemizedTest(unittest.TestCase):

    def test_counts_code_and_git_separately(self):
        output = '\n'.join([
            '*deleting   src/old.py',
            '>f+++++++++ src/new.py',
            '>f.st...... src/changed.cpp',
            '>f.st...... src/.git/index',
            'cd+++++++++ src/newdir/',
        ])
        summary = summarizeItemized(output)
        self.assertEqual(summary['num_code_new'], 1)
        self.assertEqual(summary['num_code_updated'], 1)
        self.assertEqual(summary['num_code_deleted'], 1)
        self.assertEqual(summary['num_git'], 1)
        self.assertFalse(summary['is_up_to_date'])
        self.assertTrue(summary['changes'][-1]['is_git'])

    def test_only_git_files_is_up_to_date(self):
        summary = summarizeItemized('>f.st...... src/.git/index\n')
        self.assertTrue(summary['is_up_to_date'])


if __name__ == '__main__':
    unittest.main()


class DeleteBagTest(unittest.TestCase):
    '''Deleting a bag on a machine: freely once it's pulled here, otherwise
    only when the request says the user agreed to lose it.'''

    def deployer(self, pulled_size):
        link = types.SimpleNamespace(machine=types.SimpleNamespace(
            label='robot', workspace='~/lance-ws', is_local=False))
        link.calls = []

        async def call(method, params):
            link.calls.append((method, params))
            if method == 'bags.list':
                return {'bags': [{'name': 'run1', 'size_bytes': 100}]}
            return {'deleted': params['name']}
        link.call = call
        deployer = Deployer(types.SimpleNamespace(link=lambda _: link))
        deployer.localBags = lambda: ({} if pulled_size is None
                                      else {'run1': pulled_size})
        return deployer, link

    def test_pulled_bag_is_deleted(self):
        deployer, link = self.deployer(100)
        asyncio.run(deployer.deleteBag('robot', 'run1'))
        self.assertEqual(link.calls[-1][0], 'bags.delete')

    def test_unpulled_bag_needs_the_users_agreement(self):
        for pulled_size in (None, 40):
            deployer, link = self.deployer(pulled_size)
            with self.assertRaises(PlanError):
                asyncio.run(deployer.deleteBag('robot', 'run1'))
            self.assertNotIn('bags.delete', [call[0] for call in link.calls])
            asyncio.run(deployer.deleteBag('robot', 'run1', unpulled=True))
            self.assertEqual(link.calls[-1], ('bags.delete', {
                'workspace': '~/lance-ws', 'name': 'run1'}))

    def test_unknown_bag(self):
        deployer, _ = self.deployer(100)
        with self.assertRaises(PlanError):
            asyncio.run(deployer.deleteBag('robot', 'other', unpulled=True))
