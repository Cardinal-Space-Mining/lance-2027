"""LunaSIM in the place of the robot's LiDAR and motors: `pixi run launch source:=sim`.

    publishes   /sim/scan: what the LiDAR sees, before lidar_node marks ghosts and dust in it
                /lidar/imu, /motors/states, /status
                /control/clock, /autonomy/clock, /clock: the time, to one after the other
                /sim/truth/pose, /sim/truth/report: what really happened, for judging a run
    subscribes  /motors/commands

A tick is 50 ms: a step of the physics and a turn of the LiDAR. Simulated time goes on once the
programs have answered the last tick (--wait-for), and not faster than --rate. So a slow
computer makes a slower run, not another one. Control and autonomy get the time in turn, each
once the one before has answered: with one clock for all it would be chance who hears whom in a
tick, and the same seed would give another run each time.

Options go through the launch: `set:=simulator.seed=12,simulator.layout=ksc26_run1`.
"""

import argparse
import json
import resource
import signal
import sys
import time
from pathlib import Path

import rclpy
from lance_msgs.msg import AutonomyState, MotorCommands, NodeStatus, PoseEstimate
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu
from std_msgs.msg import String

from ..gpu import cuda_backend
from ..output.run_folder import SNAPSHOT_S, RunFolder
from ..sensors import lidar_errors
from ..sim import battery, boards, clogging, stones
from ..terrain import layout
from . import messages
from .messages import LidarScan, MotorStates
from .session import TICK_S, SimSession

# The programs that can answer a tick, and with what. Perception does to a scan, with its stamp,
# the others to the time.
ANSWERS = {
    'perception': ('/perception/pose', PoseEstimate),
    'control': ('/motors/commands', MotorCommands),
    'autonomy': ('/autonomy/state', AutonomyState),
}
IN_TURN = ('control', 'autonomy')

PATIENCE_S = 2.0  # on the wall clock, with a program that doesn't answer
CATCH_UP_S = 0.1  # the most that simulated time hurries after a hold-up
TRUTH_TICKS = round(1 / TICK_S)  # between reports of what the run scored and hit

# As src/common/ros/topics.hpp has them
NEWEST = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
EVERY = QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT)


class Answers:
    """The newest message of each program, and the patience to wait for it."""

    def __init__(self, node, programs):
        self.node = node
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(node)
        self.programs = programs
        self.silent = set()  # those that were waited for in vain
        self.newest = {}
        for program in {*programs, 'control'}:
            topic, kind = ANSWERS[program]
            node.create_subscription(kind, topic, self.keeper(program), NEWEST)

    def keeper(self, program):
        def keep(message):
            self.newest[program] = message
            self.silent.discard(program)

        return keep

    def listen(self, seconds):
        self.executor.spin_once(timeout_sec=max(0.0, seconds))

    def wait_for_programs(self):
        """Until all of them are there: the first tick is for everybody."""
        said_at = time.monotonic()
        while rclpy.ok():
            missing = [p for p in self.programs if not self.node.count_publishers(ANSWERS[p][0])]
            if not missing:
                return
            if time.monotonic() - said_at > 5:
                said_at = time.monotonic()
                self.node.get_logger().warning(f'waiting for {", ".join(missing)}')
            self.listen(0.05)

    def has_come(self, program, time_s):
        """Whether its newest message belongs to time_s, or a later moment."""
        message = self.newest.get(program)
        return message and messages.seconds(message.header.stamp) > time_s - TICK_S / 2

    def wait_for(self, program, time_s):
        if program not in self.programs or program in self.silent:
            return
        gives_up_at = time.monotonic() + PATIENCE_S
        while rclpy.ok() and not self.has_come(program, time_s):
            if time.monotonic() > gives_up_at:
                self.silent.add(program)
                self.node.get_logger().warning(f'{program} is silent: going on without it')
                return
            self.listen(0.01)


class Pace:
    """Keeps simulated time from running ahead of the wall clock."""

    def __init__(self, rate):
        self.tick_s = TICK_S / rate if rate else 0.0
        self.due = self.second_began = time.monotonic()
        self.num_ticks = 0
        self.reached = 1.0  # simulated seconds per second, lately

    def wait(self, answers):
        self.due = max(self.due + self.tick_s, time.monotonic() - CATCH_UP_S)
        answers.listen(0)
        while rclpy.ok() and (left_s := self.due - time.monotonic()) > 0:
            answers.listen(left_s)
        self.measure()

    def measure(self):
        self.num_ticks += 1
        took_s = time.monotonic() - self.second_began
        if took_s >= 1:
            self.reached = self.num_ticks * TICK_S / took_s
            self.num_ticks, self.second_began = 0, time.monotonic()


class Simulator(Node):
    def __init__(self, session, options):
        super().__init__('simulator')
        self.session = session
        self.answers = Answers(self, options.wait_for)
        self.pace = Pace(options.rate)
        self.duration_s = options.duration
        self.rate = options.rate
        self.used_cpu_s = 0.0
        self.folder = open_folder(session, options) if options.record else None

        self.clock_pub = self.create_publisher(Clock, '/clock', 1)
        self.clocks_in_turn = {
            program: self.create_publisher(Clock, f'/{program}/clock', 1) for program in IN_TURN
        }
        self.scan_pub = self.create_publisher(LidarScan, '/sim/scan', NEWEST)
        self.imu_pub = self.create_publisher(Imu, '/lidar/imu', EVERY)
        self.states_pub = self.create_publisher(MotorStates, '/motors/states', NEWEST)
        self.pose_pub = self.create_publisher(PoseEstimate, '/sim/truth/pose', NEWEST)
        self.report_pub = self.create_publisher(String, '/sim/truth/report', NEWEST)
        self.status_pub = self.create_publisher(NodeStatus, '/status', EVERY)
        self.create_timer(1.0, self.publish_status)

    def run(self):
        self.answers.wait_for_programs()
        tick = self.session.step()

        while rclpy.ok() and not self.is_over():
            self.publish(tick)
            self.follow_truth()

            # While the others work on this tick
            after = self.session.step()

            if self.can_send_scan(tick):
                self.answers.wait_for('perception', tick.sweep_start_s)
            self.pace.wait(self.answers)
            self.tell_time(tick.time_s)
            self.obey(after.time_s)
            tick = after

    def tell_time(self, time_s):
        now = Clock(clock=messages.stamp(time_s))
        for program, clock_pub in self.clocks_in_turn.items():
            clock_pub.publish(now)
            self.answers.wait_for(program, time_s)
        self.clock_pub.publish(now)

    def is_over(self):
        return self.duration_s and self.session.time_s > self.duration_s

    def publish(self, tick):
        self.states_pub.publish(messages.motor_states(tick))
        for reading in tick.imu:
            self.imu_pub.publish(messages.imu(reading))
        if self.can_send_scan(tick):
            self.scan_pub.publish(messages.lidar_scan(tick.scan, tick.sweep_start_s))
        self.pose_pub.publish(messages.true_pose(tick))

    @staticmethod
    def can_send_scan(tick):
        """Not the first one: its stamp would be 0, which is no time at all in ROS."""
        return tick.scan is not None and tick.sweep_start_s > 0

    def obey(self, time_s):
        """The newest command, if it still holds at time_s. Like the motor driver, the motors
        stop when no fresh one comes."""
        commands = self.answers.newest.get('control')
        if not commands:
            return
        messages.obey(self.session.talons, commands)
        valid_until_s = messages.seconds(commands.header.stamp) + commands.valid_for_ms / 1000
        self.session.talons.enabled = time_s < valid_until_s

    def follow_truth(self):
        """Once a second, what the run has scored and hit so far."""
        if self.folder:
            self.folder.update()
        if self.session.num_ticks % TRUTH_TICKS == 0:
            self.report_pub.publish(String(data=json.dumps(self.session.truth.report())))

    def publish_status(self):
        usage = resource.getrusage(resource.RUSAGE_SELF)
        cpu_s = usage.ru_utime + usage.ru_stime
        kilobytes = 1024 if sys.platform == 'darwin' else 1
        message = NodeStatus(
            node='simulator',
            reason=self.problem(),
            cpu_percent=100 * (cpu_s - self.used_cpu_s),
            memory_mb=usage.ru_maxrss / kilobytes / 1000,
        )
        message.level = NodeStatus.LEVEL_WARNING if message.reason else NodeStatus.LEVEL_OK
        message.header.stamp = messages.stamp(self.session.time_s)
        self.status_pub.publish(message)
        self.used_cpu_s = cpu_s

    def problem(self):
        if self.answers.silent:
            return f'no answer from {", ".join(sorted(self.answers.silent))}'
        if self.pace.reached < 0.9 * self.rate:
            return f'slow: {self.pace.reached:.1f} s of simulation in a second'
        return ''


def open_folder(session, options):
    chosen = {name: str(value) for name, value in vars(options).items()}
    return RunFolder(
        options.record,
        session.arena,
        session.truth,
        options.seed,
        options.snapshot_every,
        chosen,
    )


def parse_arguments(argv):
    parser = argparse.ArgumentParser(
        prog='lunasim bridge',
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    parser.add_argument('--seed', type=int, default=7)
    parser.add_argument(
        '--scenario',
        default='crossing.json',
        help='plan whose ground and start are used, without a --layout',
    )
    parser.add_argument(
        '--start',
        type=float,
        nargs=3,
        metavar=('X', 'Y', 'YAW'),
        help='start pose in the arena frame (m, m, rad)',
    )
    parser.add_argument(
        '--rate',
        type=float,
        default=1.0,
        help='simulated seconds in a second, at most; 0: as fast as it goes',
    )
    parser.add_argument(
        '--wait-for',
        nargs='*',
        choices=ANSWERS,
        default=[],
        metavar='PROGRAM',
        help=f'go on once these have answered a tick: {", ".join(ANSWERS)}',
    )
    parser.add_argument('--duration', type=float, default=0.0, help='sim seconds, 0 to run forever')
    parser.add_argument('--no-lidar', dest='lidar', action='store_false')
    parser.add_argument('--clean', action='store_true', help='no sensor noise or dropout')
    parser.add_argument(
        '--record',
        type=Path,
        metavar='DIR',
        help='write the arena, the bed every few seconds and what the run scored, hit and dug '
        '(truth.json) to a new folder',
    )
    parser.add_argument(
        '--snapshot-every',
        type=float,
        default=SNAPSHOT_S,
        metavar='S',
        help='how often --record keeps the bed, in simulated seconds',
    )
    parser.add_argument('--cpu', action='store_true')
    layout.add_arguments(parser, start=False)
    layout.add_lidar_errors(parser)
    # A robot, a bed, a crew and a LiDAR as they were at KSC, unless asked otherwise.
    parser.set_defaults(tracks=clogging.KSC, stones=stones.KSC, battery=battery.FULL,
                        boards=boards.KSC, lidar_errors=lidar_errors.KSC)  # fmt: skip
    options = parser.parse_args(argv)
    options.scene_options = layout.start_options(options, parser)
    if options.rate < 0:
        parser.error('--rate must be 0 or more')
    if options.record and options.record.exists():
        parser.error('--record needs a new folder')
    if options.snapshot_every <= 0:
        parser.error('--snapshot-every must be positive')
    return options


def main(argv=None):
    options = parse_arguments(sys.argv[1:] if argv is None else argv)
    cuda_backend.configure(options.cpu)
    session = SimSession(
        seed=options.seed,
        scenario=options.scenario,
        start=options.start,
        scene_options=options.scene_options,
        lidar=options.lidar,
        clean=options.clean,
    )
    rclpy.init(args=[])
    simulator = Simulator(session, options)
    try:
        simulator.run()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass  # Ctrl-C, or the launch it belongs to stops
    except RuntimeError:
        if rclpy.ok():
            raise
        # It stopped while a message was going out (rclpy's RCLError).
    finally:
        # Ctrl-C reaches it twice, from the terminal and from the launch
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        if simulator.folder:
            simulator.folder.close()
        simulator.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
