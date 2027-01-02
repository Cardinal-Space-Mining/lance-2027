"""Whole runs, started the way people start them. Slow, so there are few. They
find what unit tests can't: names, types and order that don't fit together."""
import contextlib
import os
import signal
import subprocess
import time
from pathlib import Path

import pytest
import rclpy
from lance_msgs.msg import (
    ControlState,
    LidarScan,
    LinkStats,
    MotorCommands,
    PoseEstimate
)
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Joy

ROOT = Path(__file__).resolve().parents[1]
pytestmark = pytest.mark.slow
GUIDE, B, Y = 5, 1, 3
QUIET = 'without:=bridge,dashboard,controller,recorder'


class Computer:
    """One computer of the team: its own ROS network, and eyes on it."""

    def __init__(self, domain, *arguments):
        self.context = rclpy.Context()
        rclpy.init(context=self.context, domain_id=domain)
        self.node = rclpy.create_node('test', context=self.context)
        self.executor = rclpy.executors.SingleThreadedExecutor(
            context=self.context)
        self.executor.add_node(self.node)
        self.newest = {}
        environment = {
            **os.environ,
            'ROS_DOMAIN_ID': str(domain),
            'ROS_AUTOMATIC_DISCOVERY_RANGE': 'LOCALHOST'
        }
        self.process = subprocess.Popen(
            ['ros2', 'launch', 'launch/lance.launch.py', QUIET, *arguments],
            cwd=ROOT,
            env=environment,
            start_new_session=True,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL
        )

    def watch(self, kind, topic):
        quality = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.node.create_subscription(
            kind,
            topic,
            lambda message: self.newest.__setitem__(topic, message),
            quality
        )

    def wait(self, condition, seconds=10.0, meanwhile=lambda: None):
        """Until the condition holds. Returns whether it did."""
        end = time.time() + seconds
        while time.time() < end:
            meanwhile()
            self.executor.spin_once(timeout_sec=0.02)

            if condition(self.newest):
                return True

        return False

    def stop(self):
        with contextlib.suppress(ProcessLookupError, PermissionError):
            os.killpg(self.process.pid, signal.SIGINT)

        self.process.wait(10)
        self.node.destroy_node()
        rclpy.shutdown(context=self.context)


@pytest.fixture
def start():
    running = []

    def begin(*arguments):
        running.append(Computer(*arguments))
        return running[-1]

    yield begin

    for computer in running:
        computer.stop()


def test_a_driver_can_drive_and_stop(start):
    laptop = start(81, 'source:=bench')
    laptop.watch(ControlState, '/control/state')
    laptop.watch(PoseEstimate, '/perception/pose')
    laptop.watch(MotorCommands, '/motors/commands')
    controller = laptop.node.create_publisher(Joy, '/joy', 10)

    def hold(*buttons, forward=0.0):
        joy = Joy(
            axes=[0.0, forward, 0.0, 0.0, 0.0, 0.0],
            buttons=[int(i in buttons) for i in range(21)]
        )
        return lambda: controller.publish(joy)

    def mode(newest):
        state = newest.get('/control/state')
        return state.mode if state else None

    assert laptop.wait(lambda n: '/perception/pose' in n, 15), 'nothing started'
    assert laptop.wait(
        lambda n: mode(n) == ControlState.MODE_TELEOP, 5, hold(GUIDE, Y))
    assert laptop.wait(
        lambda n: n['/perception/pose'].odom_from_base.position.x > 0.3,
        8,
        hold(forward=1.0)
    )

    assert laptop.wait(
        lambda n: mode(n) == ControlState.MODE_STOPPED, 2, hold(B, forward=1.0))
    assert laptop.wait(
        lambda n: not any(n['/motors/commands'].mode), 1, hold(forward=1.0)
    ), 'motors on after a stop'
    assert not laptop.wait(
        lambda n: mode(n) != ControlState.MODE_STOPPED, 1, hold(GUIDE, Y)
    ), 'left the stop by itself'

def test_a_second_launch_is_refused(start):
    """With real launches: a lock that ROS dropped after loading the file looked
    fine in a unit test."""
    first = start(84, 'source:=bench')
    first.watch(ControlState, '/control/state')
    assert first.wait(lambda n: '/control/state' in n, 15)
    second = subprocess.run(
        ['ros2', 'launch', 'launch/lance.launch.py', QUIET, 'source:=bench'],
        cwd=ROOT,
        env={**os.environ, 'ROS_DOMAIN_ID': '84'},
        capture_output=True,
        text=True,
        timeout=10
    )
    assert 'another launch is running' in second.stdout + second.stderr
    assert first.process.poll() is None

def test_programs_end_with_their_launch(start):
    """A killed launch left its programs running for an hour, unseen."""
    launch = start(85, 'source:=bench')
    launch.watch(ControlState, '/control/state')
    assert launch.wait(lambda n: '/control/state' in n, 15)
    launch.process.kill()
    launch.process.wait()
    launch.wait(lambda n: False, 2.5)
    launch.newest.clear()
    assert not launch.wait(lambda n: '/control/state' in n, 1)

def test_mission_control_gets_it_all_by_radio(start):
    station = start(
        83,
        'role:=station',
        'source:=bench',
        'robot_address:=127.0.0.1',
        'set:=link.port=7600'
    )
    robot = start(82, 'role:=robot', 'source:=bench', 'set:=link.port=7600')
    station.watch(LidarScan, '/lidar/scan')
    station.watch(ControlState, '/control/state')
    station.watch(PoseEstimate, '/station/perception/pose')
    station.watch(LinkStats, '/station/link')

    expected = {
        '/lidar/scan',
        '/control/state',
        '/station/perception/pose',
        '/station/link'
    }
    assert station.wait(lambda n: expected <= set(n), 20), (
        f'never came: {expected - set(station.newest)}')
    station.wait(lambda n: False, 3)
    link = station.newest['/station/link']
    assert link.is_connected and link.round_trip_ms < 200
    over = [
        f'{c.name}: {c.kbps:.0f} of {c.budget_kbps:.0f} kbps'
        for c in link.channels
        if c.kbps > c.budget_kbps
    ]
    assert not over
    assert robot.process.poll() is None
