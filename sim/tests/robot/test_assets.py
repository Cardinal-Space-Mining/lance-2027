"""Fetched assets are checked against their pinned hashes (LS-36, #35)."""

import hashlib
import tempfile
import unittest
from pathlib import Path

from lunasim import assets


def spec_for(folder, files):
    return {
        'version': 'test 1',
        'url': folder.as_uri() + '/',
        'files': {
            name: [hashlib.sha256(data).hexdigest(), len(data)] for name, data in files.items()
        },
    }


class FetchTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.root = Path(self.temp.name)
        self.source = self.root / 'source'
        (self.source / 'meshes').mkdir(parents=True)
        self.files = {'model.sdf': b'<sdf/>', 'meshes/part.dae': b'x' * 3000}
        for name, data in self.files.items():
            (self.source / name).write_bytes(data)

    def tearDown(self):
        self.temp.cleanup()

    def test_fetch_downloads_and_checks(self):
        folder = assets.fetch(spec_for(self.source, self.files), self.root / 'out')
        for name, data in self.files.items():
            self.assertEqual((folder / name).read_bytes(), data)

    def test_mismatch_is_an_error_and_leaves_nothing(self):
        spec = spec_for(self.source, self.files)
        spec['files']['meshes/part.dae'][0] = '0' * 64
        with self.assertRaises(ValueError):
            assets.fetch(spec, self.root / 'out')
        self.assertFalse((self.root / 'out' / 'meshes' / 'part.dae').exists())

    def test_sources_describe_themselves(self):
        spec = spec_for(self.source, self.files)
        self.assertEqual(assets.describe(assets.download_source(spec)), 'test 1')
        local = assets.local_source([self.source / 'model.sdf'])
        self.assertEqual(assets.describe(local), 'local files')
        (self.source / 'model.sdf').write_bytes(b'<sdf>changed</sdf>')
        self.assertNotEqual(local, assets.local_source([self.source / 'model.sdf']))
