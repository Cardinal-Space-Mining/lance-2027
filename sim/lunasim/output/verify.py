"""Run full-physics command plans with no camera, recording only verification metrics."""

import argparse
import cProfile
import hashlib
import json
import math
import multiprocessing
import os
import pstats
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from .. import SCENARIO_DIR, parameters
from ..gpu import cuda_backend
from ..terrain import layout
from . import record
from .energy import PowerLog


def parse_seeds(text):
    result = []
    for part in text.split(','):
        first, sep, last = part.partition('-')
        start = int(first)
        stop = int(last) if sep else start
        if start < 0 or stop < start or stop - start > 100000:
            raise ValueError('invalid seed range')
        result.extend(range(start, stop + 1))
    if len(set(result)) != len(result):
        raise ValueError('duplicate seeds')
    return result


class Trial:
    def __init__(self, seed, plan, options, lidar):
        self.seed = seed
        self.arena = record.Arena.from_plan(
            seed, plan, **options, ray_geometry=lidar, camera_marks=False
        )
        self.power = PowerLog(self.arena.power)
        self.rng = np.random.default_rng([seed, 1])
        self.scans = self.returns = self.blocked = self.stalls = 0
        self.first_block = None
        self.digest = hashlib.sha256()

    def after(self, tick, blocked):
        self.power.tick()
        self.stalls += int(self.arena.ladder.load.stalled)
        if blocked:
            self.blocked += 1
            self.first_block = self.first_block or tick / 20

    def scan(self, previous):
        data = record.scan(record.Scene(self.arena), previous, self.rng)
        self.scans += 1
        self.returns += len(data['beam'])
        for key in ('beam', 'pts_mm', 'reflective', 'intensity'):
            self.digest.update(data[key].tobytes())

    def result(self, ticks, args):
        a = self.arena
        score = a.match.report(a) if a.match else None
        errors = ['battery depleted'] if a.power.battery.flat else []
        if self.blocked > args.max_blocked:
            errors.append('blocked ticks')
        if args.min_litres is not None and score['scored_l'] < args.min_litres:
            errors.append('scored litres')
        mass = float(a.mass() - a.original_mass)
        if not np.isfinite(a.z).all() or not np.isfinite(a.pose).all() or not math.isfinite(mass):
            raise ValueError(f'non-finite simulation state for seed {self.seed}')
        return dict(
            seed=self.seed,
            sim_s=ticks / 20,
            failed=errors,
            pose=a.pose.tolist(),
            ray_geometry=a.ray_geometry,
            blocked_ticks=self.blocked,
            first_block_s=self.first_block,
            stalled_ticks=self.stalls,
            mass_error_kg=mass,
            dug_kg=float(a.ladder.dug_kg),
            delivered_l=float(a.rig.delivered_l),
            score=score,
            power=self.power.result(),
            lidar_sweeps=self.scans,
            returns=self.returns,
            lidar_sha256=self.digest.hexdigest() if self.scans else None,
            terrain_sha256=hashlib.sha256(a.z.tobytes()).hexdigest(),
        )


def run_trial(seed, plan, commands, args):
    start = time.perf_counter()
    trial = Trial(seed, plan, args.scene_options, bool(args.lidar_stride))
    setup = time.perf_counter() - start
    if args.profile_cpu:
        profile = cProfile.Profile(time.process_time)
        physics, sensing = profile.runcall(advance, trial, commands, args)
        with (args.out / f'cpu-{seed}.txt').open('w') as report:
            stats = pstats.Stats(profile, stream=report).strip_dirs()
            stats.sort_stats('cumulative').print_stats(40)
            stats.sort_stats('time').print_stats(40)
    else:
        physics, sensing = advance(trial, commands, args)
    return dict(
        **trial.result(len(commands), args),
        setup_s=setup,
        physics_s=physics,
        lidar_s=sensing,
        elapsed_s=time.perf_counter() - start,
    )


def advance(trial, commands, args):
    """Time the tick loop separately from loading and scoring."""
    arena = trial.arena
    sensing = physics = 0.0
    for tick in range(len(commands) + 1):
        pose = arena.R, arena.base
        if tick:
            then = time.perf_counter()
            blocked = arena.step(*commands[tick - 1])
            physics += time.perf_counter() - then
            trial.after(tick, blocked)
        if args.lidar_stride and tick % args.lidar_stride == 0:
            then = time.perf_counter()
            trial.scan(pose)
            sensing += time.perf_counter() - then
    return physics, sensing


def cpu_trial(job):
    cuda_backend.disable()
    return run_trial(*job)


def replay(args, seed):
    from ..viewer.replay import build

    path = args.out / f'replay-{seed}'
    record.simulate(
        argparse.Namespace(
            out=path,
            seed=seed,
            plan=args.out / 'plan.json',
            seconds=args.seconds,
            scene_options=args.scene_options,
            clean=False,
            nominal=False,
            observers=False,
            width=640,
            height=360,
            fov=90,
            camera_stride=10,
        )
    )
    build(path)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('out', type=Path)
    parser.add_argument('--seeds', type=parse_seeds, default='7')
    parser.add_argument('--plan', type=Path, default=SCENARIO_DIR / 'ksc27.json')
    parser.add_argument('--seconds', type=float, help='truncate the plan at this time')
    parser.add_argument('--gpu', action='store_true', help='explicitly enable CUDA')
    parser.add_argument(
        '--profile-cpu', action='store_true', help='write a CPU tick profile per seed'
    )
    parser.add_argument('--workers', type=int, default=1, help='independent CPU processes')
    parser.add_argument(
        '--lidar-stride', type=int, default=0, help='0 off, 1 every tick, 5 at 4 Hz'
    )
    parser.add_argument('--max-blocked', type=int, default=0, help='allowed blocked ticks')
    parser.add_argument('--min-litres', type=float, help='required KSC scored volume')
    parser.add_argument('--replay-failures', type=int, default=0, help='render at most N failures')
    layout.add_arguments(parser)
    args = parser.parse_args(argv)
    args.scene_options = layout.start_options(args, parser)
    if args.seconds is not None and not (math.isfinite(args.seconds) and args.seconds >= 0.05):
        parser.error('minimum duration is 0.05 seconds')
    if args.workers < 1 or min(args.lidar_stride, args.max_blocked, args.replay_failures) < 0:
        parser.error('invalid worker, sensor, replay or threshold value')
    if args.gpu and args.workers != 1:
        parser.error('--workers runs on the CPU only')
    if args.profile_cpu and args.gpu:
        parser.error('--profile-cpu measures CPU runs only')
    if not args.plan.exists():
        args.plan = SCENARIO_DIR / args.plan
    plan = json.loads(args.plan.read_text())
    if args.battery is None and 'battery' not in plan:
        args.scene_options['battery'] = 1.0
    competition = plan.get('competition') == 'ksc27'
    if args.min_litres is not None and (
        not competition or not math.isfinite(args.min_litres) or args.min_litres < 0
    ):
        parser.error('--min-litres requires a KSC competition plan and nonnegative volume')
    commands = record.expand_commands(plan, args.seconds, competition)
    if args.out.exists():
        parser.error('choose a fresh output directory')
    if hasattr(os, 'nice'):
        os.nice(19)
    for name in ('OMP_NUM_THREADS', 'OPENBLAS_NUM_THREADS', 'MKL_NUM_THREADS', 'LUNASIM_THREADS'):
        os.environ[name] = '1'
    start = time.perf_counter()
    if args.gpu:
        engine = cuda_backend.enable()
    else:
        cuda_backend.disable()
    args.out.mkdir(parents=True)
    record.write(args.out / 'plan.json', plan)
    record.write(
        args.out / 'manifest.json',
        dict(
            backend=engine.summary() if args.gpu else 'CPU',
            robot=parameters.ROBOT,
            parameters=parameters.resolved(),
            settings={k: str(v) if isinstance(v, Path) else v for k, v in vars(args).items()},
        ),
    )
    jobs = [(seed, plan, commands, args) for seed in args.seeds]
    pool = None
    if args.workers > 1:
        pool = ProcessPoolExecutor(
            max_workers=min(len(jobs), args.workers),
            mp_context=multiprocessing.get_context('spawn'),
        )
    failures = []
    try:
        results = pool.map(cpu_trial, jobs) if pool else (run_trial(*job) for job in jobs)
        with (args.out / 'results.jsonl').open('w') as stream:
            for result in results:
                stream.write(json.dumps(result, allow_nan=False) + '\n')
                stream.flush()
                if result['failed']:
                    failures.append(result['seed'])
    finally:
        if pool:
            pool.shutdown(cancel_futures=True)
    elapsed = time.perf_counter() - start
    total = len(commands) * len(args.seeds) / 20
    summary = dict(
        seeds=len(args.seeds),
        failed=failures,
        elapsed_s=elapsed,
        aggregate_sim_s=total,
        aggregate_realtime=total / elapsed,
    )
    record.write(args.out / 'summary.json', summary)
    print(json.dumps(summary))
    for seed in failures[: args.replay_failures]:
        replay(args, seed)
    if failures:
        raise SystemExit(1)
