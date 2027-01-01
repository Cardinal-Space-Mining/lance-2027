"""Native library build flags (LS-24, #24)."""

import unittest

from lunasim import native


class BuildFlagsTest(unittest.TestCase):
    def test_threads_need_no_openmp(self):
        # std::thread runs the ray loop on every platform: no libomp on macs.
        command = ' '.join(native.build_command())
        self.assertIn('-pthread', command)
        self.assertNotIn('openmp', command)
        self.assertNotIn('-lomp', command)


if __name__ == '__main__':
    unittest.main()
