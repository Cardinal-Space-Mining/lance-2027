"""Check the CUDA kernels against the CPU, and benchmark one full LANCE cycle.

Run with `make gpu-test`. Without a usable GPU it prints why and exits 0, so
it is safe to run anywhere; set LUNASIM_REQUIRE_GPU=1 to make that a failure
(LS-28, #28). It is a script, not part of `make test`, because enabling CUDA
switches every later simulation in the process to the GPU.
"""

import json
import os
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path

import numpy as np

from lunasim.environment import setting
from lunasim.gpu.cuda_backend import current, enable
from lunasim.sensors import arena_cameras
from lunasim.sensors.scene import Scene, camera, intrinsics, scan
from lunasim.sim import rocks
from lunasim.viewer.settings import load_scene
from tests.ros import test_ros_core
from tests.sim import test_competition, test_sim
from tests.viewer import test_navigation

# Two CUDA runs of the same seed and commands may differ by float rounding in
# the soil kernels' atomic sums; this bounds the drift over the 30-tick drive.
CAMERA_SIZE = 384, 216  # for the arena cameras' CPU reference
CUDA_REPEAT_TOLERANCE_M = 1e-6


def exposure(arena):
    return camera(Scene(arena), intrinsics(640, 360, 90), 640, 360, None, True)


def start_cuda():
    """Enable CUDA, or explain why not and exit (0 unless the GPU is required)."""
    try:
        return enable()
    except (RuntimeError, OSError) as exc:
        required = setting('REQUIRE_GPU', '0') == '1'
        print(f'GPU tests {"failed" if required else "skipped"}: CUDA did not start. {exc}')
        raise SystemExit(1 if required else 0) from None


def bucket_pass():
    """Compare the same compact and loose columns after a plunge and overflow."""
    from lunasim.sim.arena import Arena
    from lunasim.sim.hopper import BRIM, LOOSE, SETTLED

    arena = Arena(11, 0, [])
    arena.rig.bin.preload(BRIM * LOOSE)
    arena.rig.bin.kg[:] = arena.rig.bin.volume * SETTLED
    for _ in range(45):
        arena.step(0.07, 0.07, 0.07683)
    assert arena.ladder.overflow_kg > 0
    return (
        arena.z,
        arena.loose,
        arena.ladder.buckets,
        arena.ladder.load.current_a,
        arena.damage,
        arena.returned,
        arena.deposits['track'],
        arena.ladder.recut_kg,
    )


def check_camera_agreement(arena, reference):
    image = exposure(arena)
    mask = image['semantic'] == reference['semantic']
    depth_error_m = np.abs(image['depth'] - reference['depth'])[mask].mean()
    print('CPU/GPU class agreement', mask.mean(), 'depth MAE', depth_error_m)
    assert mask.mean() > 0.999
    assert depth_error_m < 0.0001


def check_arena_cameras(arena, reference):
    for eye, before in zip(arena_cameras.cameras(arena), reference, strict=True):
        after = eye.capture(arena, *CAMERA_SIZE)
        same = after['semantic'] == before['semantic']
        gap = np.abs(after['rgb'][same].astype(int) - before['rgb'][same]).mean()
        print('CPU/GPU arena camera', eye.name, 'class agreement', same.mean(), 'levels', gap)
        assert same.mean() > 0.99 and gap < 4
        # The live window rasterizes: edges move, the scene doesn't.
        live = eye.capture(arena, *CAMERA_SIZE, preview=True)
        assert (live['semantic'] == before['semantic']).mean() > 0.95


def benchmark_dig_cycle(arena, commands):
    rng = np.random.default_rng(0)
    times = []
    errors = []
    held = []
    for i, command in enumerate(commands):
        previous = arena.R, arena.base
        start = time.perf_counter()
        arena.step(*command)
        soil = time.perf_counter()
        scan(Scene(arena), previous, rng)
        lidar = time.perf_counter()
        if i % 5 == 0:
            exposure(arena)
            times.append([soil - start, lidar - soil, time.perf_counter() - lidar])
        errors.append(abs(arena.mass() - arena.original_mass))
        held.append(arena.hopper)
    print('Median milliseconds for soil, lidar and camera', np.median(times, axis=0) * 1000)
    print(
        'Max mass error kg',
        max(errors),
        'peak hopper kg',
        max(held),
        'final hopper kg',
        arena.hopper,
    )
    # The 8 s dig includes plunge and transport delay before the first release.
    # KSC digs brought up about 0.65 kg/s (docs/calibration.md, What the scoops lift).
    assert max(errors) < 1e-7 and 3.5 < max(held) < 7 and arena.hopper == 0


def check_cuda_repeats():
    """LS-03 (#4): the same seed and commands repeat on CUDA within tolerance."""
    poses_a, _ = test_ros_core.drive_fixed_commands()
    poses_b, _ = test_ros_core.drive_fixed_commands()
    drift_m = np.abs(poses_a[:, :3] - poses_b[:, :3]).max()
    print('CUDA repeat: max position difference m', drift_m)
    assert drift_m <= CUDA_REPEAT_TOLERANCE_M


def check_moved_rocks():
    """Of the rocks' geometry, CUDA is sent only what moved. Together that must
    be what the arena holds."""
    arena, _ = load_scene('Rocks')
    exposure(arena)
    for i, body in enumerate(arena.bodies[:3]):
        rocks.apply_push(arena, {i: (body.x + 0.01, body.y, body.yaw + 0.05)})
        assert arena.moved_tris.any()
        exposure(arena)
    for key, array in (('nodes', arena.nodes), ('tris', arena.tris)):
        held = current().read(key, np.empty_like(array))
        np.testing.assert_array_equal(held, array)


def check_second_robot():
    """LS-39 (#39): the compact test robot and LANCE-1 run on CUDA, so the
    kernels take the support-station count and track geometry from the profile."""
    for robot in (Path(__file__).with_name('robots') / 'compact.json', 'lance1'):
        with tempfile.TemporaryDirectory() as folder:
            out = Path(folder) / 'run'
            command = [sys.executable, '-m', 'lunasim', '--robot', str(robot), 'run', str(out)]
            command += ['--plan', 'cycle.json', '--seconds', '6', '--camera-stride', '40']
            subprocess.run(command, check=True, capture_output=True, env=os.environ)
            physics = np.loadtxt(out / 'physics.csv', delimiter=',')
            info = json.loads((out / 'run.json').read_text())
        print(f'{info["robot"]} on {info["device"]}: peak hopper kg {physics[:, 4].max():.2f}')
        assert info['device'] != 'CPU' and not np.isnan(physics).any()
        assert np.abs(physics[:, 7]).max() < 1e-6


def run_unit_tests():
    tests = unittest.TestSuite(
        unittest.defaultTestLoader.loadTestsFromModule(module)
        for module in (test_sim, test_navigation, test_competition)
    )
    return unittest.TextTestRunner(verbosity=2).run(tests).wasSuccessful()


if __name__ == '__main__':
    arena, commands = load_scene('Dig')
    reference = exposure(arena)
    views = [eye.capture(arena, *CAMERA_SIZE) for eye in arena_cameras.cameras(arena)]
    cpu = bucket_pass()
    start_cuda()
    # Track pressure and scatter use different reductions. Bound the
    # resulting drift to 1 mm in either field, 1 g per bucket and 50 mA.
    tolerances = (0.001, 0.001, 0.001, 0.05, 1e-6, 1e-6, 1e-6, 1e-6)
    for expected, actual, tolerance in zip(cpu, bucket_pass(), tolerances, strict=True):
        print('Dig CPU/GPU maximum difference', np.max(np.abs(actual - expected)), flush=True)
        np.testing.assert_allclose(actual, expected, atol=tolerance, rtol=0)
    check_camera_agreement(arena, reference)
    check_arena_cameras(arena, views)
    benchmark_dig_cycle(arena, commands)
    check_cuda_repeats()
    check_moved_rocks()
    check_second_robot()
    raise SystemExit(not run_unit_tests())
