"""The `lunasim` command's messages for new users (LS-37, #36)."""

import contextlib
import io
import sys
import unittest
from unittest import mock

from lunasim import cli
from lunasim.doctor import ROS_HINT, TK_HINT, install_hint
from lunasim.output.record import progress_line


class InstallHintTest(unittest.TestCase):
    def test_missing_modules_name_their_fix(self):
        self.assertEqual(install_hint(ModuleNotFoundError("No module named 'tkinter'")), TK_HINT)
        self.assertEqual(install_hint(ModuleNotFoundError('x', name='rclpy')), ROS_HINT)
        self.assertEqual(
            install_hint(ImportError("cannot import name 'ImageTk' from 'PIL'")), TK_HINT
        )
        self.assertIsNone(install_hint(ModuleNotFoundError("No module named 'nothing_known'")))

    def test_missing_tk_explains_instead_of_a_traceback(self):
        errors = io.StringIO()
        with (
            mock.patch.dict(sys.modules, {'tkinter': None, 'lunasim.viewer.live': None}),
            contextlib.redirect_stderr(errors),
        ):
            sys.modules.pop('lunasim.viewer.live')
            status = cli.main(['live'])
        self.assertEqual(status, 1)
        self.assertIn('python3-tk', errors.getvalue())
        self.assertIn('lunasim doctor', errors.getvalue())

    def test_unknown_import_errors_still_raise(self):
        error = ModuleNotFoundError("No module named 'nothing_known'")
        with self.assertRaises(ModuleNotFoundError):
            cli.explain_import_error('run', error)


class ProgressTest(unittest.TestCase):
    def test_progress_shows_total_and_time_left(self):
        line = progress_line(40, 100, 8.81, 3.2)
        self.assertIn('2.00 / 5.00 s', line)
        self.assertIn('40%', line)
        self.assertIn('about 5 s left', line)
        self.assertNotIn('left', progress_line(100, 100, 19.0, 7.8))


if __name__ == '__main__':
    unittest.main()
