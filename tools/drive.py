"""Drives the robot of a running launch by script, and says what happened. For
agents, and for anybody without a controller. Presses the same buttons as a
driver would.

    pixi run launch source:=bench                       in one terminal
    pixi run drive teleop forward:3 left:2 stop         in another
    pixi run drive --slot 1 --json autonomy wait:20

Steps, each with seconds (1 if left out):
    teleop, autonomy, disable     choose a mode
    forward, back, left, right    drive at --speed (0 to 1)
    dig, dump                     start an assist
    scoops, unload, raise, lower  run a tool by hand
    stop, clear                   e-stop, and its end
    wait                          hands off

Ends with 1 if nothing answers, or a mode isn't reached. Refuses a real robot
(source:=live) unless given --live, which takes a person at the robot.
"""
import argparse
import json
import math
import os
import sys
import time

import rclpy
from lance_msgs.msg import (
    AutonomyState, ControlState, NodeStatus, PoseEstimate)
from rcl_interfaces.srv import GetParameters
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Joy

QUALITY = QoSProfile(depth=20, reliability=ReliabilityPolicy.BEST_EFFORT)

BUTTONS = {'A': 0, 'B': 1, 'X': 2, 'Y': 3, 'BACK': 4, 'GUIDE': 5, 'START': 6}
MODES = ['disabled', 'teleop', 'autonomy', 'stopped']
# step: (buttons, {axis: value}, mode that has to follow). Axes as
# game_controller_node gives them: left, up positive; a pressed trigger is -1
STEPS = {
    'teleop': (['GUIDE', 'Y'], {}, 'teleop'),
    'autonomy': (['GUIDE', 'X'], {}, 'autonomy'),
    'disable': (['GUIDE', 'A'], {}, 'disabled'),
    'stop': (['B'], {}, 'stopped'),
    'clear': (['GUIDE', 'START'], {}, 'disabled'),
    'forward': ([], {1: 1}, None),
    'back': ([], {1: -1}, None),
    'left': ([], {0: 1}, None),
    'right': ([], {0: -1}, None),
    'dig': (['BACK'], {}, None),
    'dump': (['START'], {}, None),
    'scoops': ([], {5: -1}, None),
    'unload': ([], {4: -1}, None),
    'raise': ([], {3: 1}, None),
    'lower': ([], {3: -1}, None),
    'wait': ([], {}, None)
}


def parse_step(text):
    name, _, seconds = text.partition(':')
    if name not in STEPS:
        sys.exit(f"drive: no step '{name}'. There are {', '.join(STEPS)}")

    return name, float(seconds or 1)

def parse_arguments():
    parser = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument(
        'steps', nargs='+', type=parse_step, metavar='STEP[:SECONDS]')
    parser.add_argument(
        '--slot', default=os.environ.get('ROS_DOMAIN_ID', '0'),
        help='the slot:= of the launch')
    parser.add_argument(
        '--speed', type=float, default=1., help='share of the stick, 0 to 1')
    parser.add_argument(
        '--json', action='store_true', help='one line of JSON per step')
    parser.add_argument(
        '--live', action='store_true', help='allow a real robot')
    return parser.parse_args()


class Driver:
    """Presses buttons and hears what the robot says."""

    def __init__(self):
        self.node = rclpy.create_node('scripted_driver')
        self.newest = {}
        self.health = {}
        self.joy = self.node.create_publisher(Joy, '/joy', 10)

        self.hear('control', ControlState, '/control/state')
        self.hear('autonomy', AutonomyState, '/autonomy/state')
        self.hear('pose', PoseEstimate, '/perception/pose')
        self.node.create_subscription(
            NodeStatus, '/status', self.hear_status, QUALITY)

    def hear(self, name, kind, topic):
        def keep(message):
            self.newest[name] = message

        self.node.create_subscription(kind, topic, keep, QUALITY)

    def hear_status(self, status):
        self.health[status.node] = status

    def listen(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.01)

    def hold(self, seconds, buttons=(), axes=None):
        """Keeps buttons and sticks where they are, 20 times a second."""
        pressed = [BUTTONS[name] for name in buttons]
        joy = Joy()
        joy.buttons = [int(number in pressed) for number in range(21)]
        joy.axes = [float((axes or {}).get(axis, 0.)) for axis in range(6)]

        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.joy.publish(joy)
            self.listen(0.05)

    def wait_for_robot(self, seconds=10.):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.listen(0.2)

            if 'control' in self.newest and 'pose' in self.newest:
                self.listen(1.2)  # now every program has said how it is
                return True

        return False

    def has_real_motors(self):
        """Motors that weren't started with source bench. Without the program
        there are none: a simulator or a recording is in its place."""
        client = self.node.create_client(
            GetParameters, '/motors/get_parameters')
        if not client.wait_for_service(timeout_sec=2.):
            return False

        request = GetParameters.Request(names=['source'])
        answer = client.call_async(request)
        rclpy.spin_until_future_complete(self.node, answer, timeout_sec=3.)
        if not answer.done():
            return True  # no answer is no permission

        return answer.result().values[0].string_value != 'bench'

    def place(self):
        """x, y and heading in odom."""
        pose = self.newest['pose'].odom_from_base
        turn = pose.orientation
        heading = math.atan2(
            2 * (turn.w * turn.z + turn.x * turn.y),
            1 - 2 * (turn.y ** 2 + turn.z ** 2))
        return pose.position.x, pose.position.y, heading

    def run(self, name, seconds, speed):
        """Does one step, and says what came of it."""
        buttons, axes, expected_mode = STEPS[name]
        axes = {axis: value * speed for axis, value in axes.items()}

        x_before, y_before, heading_before = self.place()
        self.hold(seconds, buttons, axes)
        self.hold(0.3)  # let go, and let it answer
        x, y, heading = self.place()

        control = self.newest['control']
        mode = MODES[control.mode]
        turned = math.remainder(heading - heading_before, math.tau)
        moved_m = math.hypot(x - x_before, y - y_before)

        return {
            'step': name,
            'seconds': seconds,
            'ok': expected_mode in (None, mode),
            'mode': mode,
            'reason': control.reason,
            'moved_m': round(moved_m, 3),
            'turned_deg': round(math.degrees(turned), 1),
            'hopper_deg': round(math.degrees(control.hopper_angle_rad), 1),
            'autonomy': self.what_autonomy_says(),
            'unwell': self.who_is_unwell()
        }

    def what_autonomy_says(self):
        state = self.newest.get('autonomy')
        if not state or not state.stage:
            return ''

        return f'{state.stage}: {state.reason}'

    def who_is_unwell(self):
        return {
            name: status.reason
            for name, status in sorted(self.health.items())
            if status.level != NodeStatus.LEVEL_OK}


def print_result(result):
    verdict = 'ok' if result['ok'] else 'FAILED'
    said = result['reason'] or result['autonomy']
    print(
        f"{verdict:6} {result['step']:9} {result['seconds']:g} s  "
        f"{result['mode']:9} moved {result['moved_m']:.2f} m, "
        f"turned {result['turned_deg']:.0f}°  {said}",
        flush=True)

def main():
    options = parse_arguments()
    os.environ['ROS_DOMAIN_ID'] = options.slot
    rclpy.init()
    driver = Driver()

    if not driver.wait_for_robot():
        sys.exit(
            f'drive: nobody answers in slot {options.slot}. '
            'Is a launch running?')

    if not options.live and driver.has_real_motors():
        sys.exit(
            'drive: these are real motors. A person at the robot has to '
            'agree, then add --live')

    has_failed = False

    for name, seconds in options.steps:
        result = driver.run(name, seconds, options.speed)
        has_failed |= not result['ok']

        if options.json:
            print(json.dumps(result), flush=True)
        else:
            print_result(result)

    sys.exit(has_failed)


if __name__ == '__main__':
    main()
