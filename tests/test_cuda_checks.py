"""CUDA setup errors give a fix, without needing a GPU (LS-25)."""

import unittest

from lunasim.gpu import cuda_backend


class FakeDriver:
    def cuGetErrorName(self, status, out):  # noqa: N802 (CUDA's name)
        out._obj.value = b'CUDA_ERROR_INVALID_PTX'
        return 0


class CudaChecksTest(unittest.TestCase):
    def test_error_has_name_and_fix(self):
        with self.assertRaises(RuntimeError) as caught:
            cuda_backend.checked(218, 'cuModuleLoadData', FakeDriver())
        message = str(caught.exception)
        self.assertIn('CUDA_ERROR_INVALID_PTX', message)
        self.assertIn('nvidia-cuda-nvrtc', message)

    def test_success_is_silent(self):
        cuda_backend.checked(0, 'cuInit')

    def test_nvrtc_newer_than_driver_is_caught_before_compiling(self):
        cuda = cuda_backend.CUDA.__new__(cuda_backend.CUDA)
        cuda.driver_version, cuda.compiler_version = 12040, 13020
        cuda.compiler_path = 'libnvrtc.so.13'
        with self.assertRaises(RuntimeError) as caught:
            cuda.check_versions()
        self.assertIn('NVRTC 13.2', str(caught.exception))
        self.assertIn('CUDA 12.4', str(caught.exception))

    def test_matching_versions_pass(self):
        cuda = cuda_backend.CUDA.__new__(cuda_backend.CUDA)
        cuda.driver_version, cuda.compiler_version = 13020, 13020
        cuda.check_versions()

    def test_version_text(self):
        self.assertEqual(cuda_backend.version_text(12040), '12.4')
