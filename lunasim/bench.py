"""`lunasim bench`: how fast this machine simulates one match cycle, headless.

Runs the session behind the ROS bridge (ros/session.py) with the bridge's
defaults, without ROS: the robot drives, digs, backs out, turns in the loose soil
and dumps, commanded through its motor controllers. LiDAR, IMU and motor feedback
are simulated every tick, and the front camera too with --camera. Prints the time
each part takes and the real-time factor: above 1, the machine keeps up with a
robot. --case runs the slowest things a robot does instead: dumping a full
hopper, or pushing a rock.

--digest prints a hash of everything the run left behind. On the CPU the same
seed and code always give the same one, so a change that should only make
LunaSIM faster can be checked against the version before.
"""

import argparse
import hashlib
import os
import time
from dataclasses import dataclass

import numpy as np

# Seconds, belt speeds (m/s), trencher and belt (motor turns/s), actuators (-1 to 1).
CYCLE = (
    (3.0, 0.45, 0.45, 0, 0, 0.0),
    (2.5, -0.35, 0.35, 0, 0, 0.0),
    (2.0, 0.0, 0.0, 175, 0, -1.0),
    (7.0, 0.08, 0.08, 175, 0, 0.0),
    (2.5, -0.1, -0.1, 0, 0, 1.0),
    (3.0, -0.40, -0.40, 0, 0, 0.0),
    (3.0, 0.40, -0.40, 0, 0, 0.0),
    (5.0, 0.0, 0.0, 0, 60, 0.0),
    (2.0, 0.45, 0.45, 0, 0, 0.0),
)
FULL_KG = 45


@dataclass(frozen=True)
class Case:
    """What a run does: where it starts, with how much soil, and its commands."""

    commands: tuple
    scenario: str
    start: tuple | None = None
    load_kg: float = 0.0


CASES = {
    'cycle': Case(CYCLE, 'crossing.json'),
    'dump': Case(((6.0, 0, 0, 0, 60, 0.0),), 'ksc27.json', (5.0, 3.4, 0.0), FULL_KG),
    'rock': Case(((7.0, 0.25, 0.25, 0, 0, 0.0),), 'ksc27.json', (4.55, 2.6, 0.0)),
}
CAMERA_HZ = 10
PARTS = ('physics', 'lidar', 'imu, motors', 'camera')


def parse_arguments(argv):
    parser = argparse.ArgumentParser(
        prog='lunasim bench', description=__doc__, formatter_class=argparse.RawTextHelpFormatter
    )
    parser.add_argument('--cpu', action='store_true', help='without CUDA')
    parser.add_argument('--seed', type=int, default=7)
    parser.add_argument('--case', choices=CASES, default='cycle')
    parser.add_argument('--scenario', help="instead of the case's")
    parser.add_argument('--seconds', type=float, default=0.0, help='stop early (simulated)')
    parser.add_argument(
        '--cycles', type=int, default=1, help='repeat the commands: 30 cycles are a 15-minute match'
    )
    parser.add_argument('--no-lidar', dest='lidar', action='store_false')
    parser.add_argument(
        '--lidar-errors', help='none (the default), ksc or heavy: what false points and dust cost'
    )
    parser.add_argument('--camera', action='store_true', help='640 x 360 front camera at 10 Hz')
    parser.add_argument('--digest', action='store_true', help='print a hash of the results')
    parser.add_argument('--profile', metavar='FILE', help='write a cProfile of the run')
    return parser.parse_args(argv)


class Bench:
    def __init__(self, options):
        from .ros import session
        from .sim import battery, clogging, stones

        self.options = options
        self.case = CASES[options.case]
        robot = dict(
            tracks=clogging.KSC,
            stones=stones.KSC,
            battery=battery.FULL,
            lidar_errors=options.lidar_errors,
        )
        self.session = session.SimSession(
            options.seed,
            options.scenario or self.case.scenario,
            start=self.case.start,
            scene_options=robot,
            lidar=options.lidar,
            talons=True,
            camera_hz=CAMERA_HZ if options.camera else 0,
        )
        self.session.talons.enabled = True
        if self.case.load_kg:
            self.session.arena.rig.bin.preload(self.case.load_kg)
        self.milliseconds = {part: [] for part in PARTS}
        self.ticks = []  # all parts together, ms
        self.hash = hashlib.sha256()
        self.time_part(self.session.arena, 'step', 'physics')
        self.time_part(self.session, 'sweep', 'lidar')
        self.time_part(self.session, 'take_picture', 'camera')

    def time_part(self, owner, name, part):
        inner = getattr(owner, name)

        def timed(*arguments, **options):
            start = time.perf_counter()
            result = inner(*arguments, **options)
            self.milliseconds[part].append(1000 * (time.perf_counter() - start))
            return result

        setattr(owner, name, timed)

    def command(self, left, right, trencher, belt, lift):
        from .ros import talon
        from .sim.chassis import METRES_PER_MOTOR_REV

        receive = self.session.talons.receive
        receive(talon.TRACK_LEFT, talon.VELOCITY, left / METRES_PER_MOTOR_REV)
        receive(talon.TRACK_RIGHT, talon.VELOCITY, right / METRES_PER_MOTOR_REV)
        receive(talon.TRENCHER, talon.VELOCITY, trencher)
        receive(talon.HOPPER_BELT, talon.VELOCITY, belt)
        receive(talon.HOPPER_ACT, talon.PERCENT_OUTPUT, lift)

    def tick(self):
        parts = [self.milliseconds[part] for part in ('physics', 'lidar', 'camera')]
        before = [len(times) for times in parts]
        start = time.perf_counter()
        tick = self.session.step()
        total = 1000 * (time.perf_counter() - start)
        self.ticks.append(total)
        timed = sum(sum(times[count:]) for times, count in zip(parts, before, strict=True))
        self.milliseconds['imu, motors'].append(total - timed)
        if self.options.digest:
            self.record(tick)

    def record(self, tick):
        arena = self.session.arena
        self.hash.update(np.r_[arena.pose, arena.base, arena.hopper, tick.bus_voltage_v].tobytes())
        if tick.lidar_points is not None:
            self.hash.update(tick.lidar_points.tobytes())
        if tick.picture is not None:
            self.hash.update(tick.picture['rgb'].tobytes() + tick.picture['depth'].tobytes())

    def run(self):
        for seconds, *command in self.case.commands * self.options.cycles:
            self.command(*command)
            for _ in range(round(seconds * 20)):
                if self.options.seconds and self.session.time_s >= self.options.seconds:
                    return
                self.tick()

    def digest(self):
        arena = self.session.arena
        for name in ('z', 'loose', 'damage', 'returned', 'repose', 'tracks', 'peak'):
            self.hash.update(getattr(arena, name).tobytes())
        self.hash.update(arena.finish.cells.tobytes())
        return self.hash.hexdigest()[:16]

    def slowest_second(self):
        """Its real-time factor."""
        seconds = np.convolve(self.ticks, np.ones(min(20, len(self.ticks))), 'valid')
        return 50 * min(20, len(self.ticks)) / seconds.max()

    def report(self, device):
        arena, simulated = self.session.arena, self.session.time_s
        total = sum(sum(times) for times in self.milliseconds.values()) / 1000
        print(f'{device}, {simulated:.0f} s simulated in {total:.1f} s')
        print(f'{"":14s} {"median":>8s} {"95%":>8s} {"share":>7s}   (ms per call)')
        for part, times in self.milliseconds.items():
            if times:
                share = sum(times) / 10 / total
                print(
                    f'{part:14s} {np.median(times):8.2f} {np.percentile(times, 95):8.2f} '
                    f'{share:6.0f}%'
                )
        print(
            f'real-time factor {simulated / total:.2f}, {self.slowest_second():.2f} in the '
            f'slowest second | dug {arena.ladder.dug_kg:.1f} kg, '
            f'hopper {arena.hopper:.1f} kg, pose {np.round(arena.pose, 3).tolist()}'
        )
        if self.options.digest:
            print('digest', self.digest())


def main(argv=None):
    options = parse_arguments(argv)
    from .gpu import cuda_backend
    from .native import THREADS

    device = f'CPU, {THREADS} of {os.cpu_count()} threads'
    if not options.cpu and cuda_backend.enable():
        device = cuda_backend.current().name
    bench = Bench(options)
    if options.profile:
        import cProfile

        profile = cProfile.Profile()
        profile.runcall(bench.run)
        profile.dump_stats(options.profile)
    else:
        bench.run()
    bench.report(device)


if __name__ == '__main__':
    main()
