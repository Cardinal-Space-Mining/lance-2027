"""Recordings carry a format version, and readers refuse newer ones (LS-33)."""

import json
import tempfile
import unittest
from pathlib import Path

import numpy as np

from lunasim.output import formats, record


class FormatsTest(unittest.TestCase):
    def test_recording_is_versioned_and_relative(self):
        with tempfile.TemporaryDirectory() as folder:
            out = Path(folder) / 'run'
            record.main([str(out), '--cpu', '--seconds', '0.1', '--camera-stride', '10'])
            info = json.loads((out / 'run.json').read_text())
            self.assertEqual(info['format'], formats.RUN_FORMAT)
            self.assertEqual(info['format_version'], formats.RUN_FORMAT_VERSION)
            self.assertTrue((out / info['env_dir'] / 'terrain.json').exists())
            truth = json.loads((out / 'truth.json').read_text())
            self.assertEqual((truth['format'], truth['time_s']), ('lunasim-truth', 0.1))
            with np.load(out / 'raw.npz') as raw:
                self.assertEqual(int(raw['format_version']), formats.RUN_FORMAT_VERSION)

    def test_unversioned_recordings_still_read(self):
        self.assertEqual(formats.check_run({'seed': 7}), 0)

    def test_newer_recordings_are_refused(self):
        with self.assertRaises(ValueError):
            formats.check_run({'format_version': formats.RUN_FORMAT_VERSION + 1})
        with self.assertRaises(ValueError):
            formats.check_run({'format': 'something-else'})
