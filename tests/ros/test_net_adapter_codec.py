"""Simulated sweeps through net_adapter's own MS136 codec, the C++ that packs scans for the
link to the operators (LS-05, #5). Needs net-adapter and multiscan-driver next to LunaSIM, as in
a LANCE workspace, and a C++20 compiler; skipped elsewhere."""

import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

import numpy as np

from lunasim.ros import lidar_layout
from lunasim.ros.session import SimSession

WORKSPACE = Path(__file__).resolve().parents[3]
CODEC = WORKSPACE / 'net-adapter/src/util/ms136_codec'
SPEC = WORKSPACE / 'multiscan-driver/include'
EIGEN = Path('/usr/include/eigen3')  # the driver's header names it
COMPILER = shutil.which('g++') or shutil.which('clang++')
LAYERS = 14
REFLECTOR = 1 << 15

# Reads dense scans, writes each one decoded; its size goes to the standard output.
PROGRAM = """
#include <cstdio>
#include <vector>
#include "ms136_codec.hpp"
int main()
{
    ms136::redux::DenseBuffer in, out;
    std::vector<uint8_t> bytes;
    while (std::fread(in.data(), sizeof(in), 1, stdin) == 1)
    {
        bytes.clear();
        util::ms136_codec::encodeScan(in, bytes);
        if (!util::ms136_codec::decodeScan(bytes.data(), bytes.size(), out)) return 1;
        std::fwrite(out.data(), sizeof(out), 1, stdout);
        std::fprintf(stderr, "%zu\\n", bytes.size());
    }
}
"""


def dense(points):
    """The codec's input as the driver fills it: 14 layers of 360 ranges in mm, 0 for no
    return, the reflector in the top bit."""
    layer = np.array(lidar_layout.DENSE_LAYER_IDX_LUT)[points['layer']]
    low = layer < LAYERS
    grid = np.zeros((LAYERS, lidar_layout.POINTS_PER_LR_LAYER), '<u2')
    mm = np.floor(points['range'] * 1000 + 0.5).astype(np.uint16)
    mm |= np.where(points['reflective'] > 0, REFLECTOR, 0).astype(np.uint16)
    grid[layer[low], points['index'][low]] = mm[low]
    return grid


@unittest.skipUnless(
    COMPILER and EIGEN.exists() and (CODEC / 'ms136_codec.cpp').exists() and SPEC.exists(),
    'needs net-adapter, multiscan-driver, Eigen and a C++ compiler',
)
class NetAdapterCodec(unittest.TestCase):
    def test_sweeps_survive_the_link(self):
        session = SimSession(
            seed=3, start=(1.0, 1.0, np.pi * 1.25), scene_options=dict(lidar_errors='ksc')
        )
        session.commands.linear_mps, session.commands.angular_radps = 0.2, 0.4
        scans = np.array([dense(session.step().lidar_points) for _ in range(20)])
        with tempfile.TemporaryDirectory() as folder:
            source, program = Path(folder, 'codec.cpp'), Path(folder, 'codec')
            source.write_text(PROGRAM)
            command = [COMPILER, '-std=c++20', '-O1', '-I', CODEC, '-I', SPEC, '-I', EIGEN, source]
            subprocess.run([*command, CODEC / 'ms136_codec.cpp', '-o', program], check=True)
            result = subprocess.run([program], input=scans.tobytes(), capture_output=True)
        self.assertEqual(result.returncode, 0)
        decoded = np.frombuffer(result.stdout, '<u2').reshape(scans.shape)
        np.testing.assert_array_equal(decoded == 0, scans == 0)
        np.testing.assert_array_equal(decoded & REFLECTOR, scans & REFLECTOR)
        ranges = [(x & (REFLECTOR - 1)).astype(int) for x in (scans, decoded)]
        self.assertLessEqual(np.abs(ranges[0] - ranges[1]).max(), 1)
        # Its tables were trained on real scans, which take 3.3 to 3.5 kB: simulated ones
        # cost much more only if they don't look like those.
        sizes = [int(line) for line in result.stderr.split()]
        self.assertGreater((scans > 0).sum(axis=(1, 2)).min(), 3000)
        self.assertLess(np.mean(sizes), 4200)


if __name__ == '__main__':
    unittest.main()
