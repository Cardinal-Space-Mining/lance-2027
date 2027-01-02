"""The operator of a simulated mission (eval/simulate.py): lets autonomy drive
from the second second on, and writes down what it says.

On simulated time, so that it presses at the same moment in every run.
"""
import json
import os
from pathlib import Path

import rclpy
from lance_msgs.msg import AutonomyState, OperatorInput
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock

QUALITY = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
STARTS_AT_S = 2
TASKS = [
    'idle', 'localize', 'drive to dig', 'dig', 'drive to dump', 'dump',
    'recover']


class Driver:
    def __init__(self, file):
        self.file = file
        self.node = rclpy.create_node('operator')
        self.inputs = self.node.create_publisher(
            OperatorInput, '/operator/input', QUALITY)
        self.node.create_subscription(
            Clock, '/clock', self.press, QUALITY)
        self.node.create_subscription(
            AutonomyState, '/autonomy/state', self.write_down, QUALITY)

        self.steps = []
        self.sequence = 0

    def press(self, clock):
        self.sequence += 1
        message = OperatorInput(sequence=self.sequence)
        message.header.stamp = clock.clock
        message.requested_mode = (
            OperatorInput.MODE_AUTONOMY if clock.clock.sec >= STARTS_AT_S
            else OperatorInput.MODE_DISABLED)
        self.inputs.publish(message)

    def write_down(self, state):
        """A step for every task: why it began, and the last reason it gave."""
        time_s = state.header.stamp.sec + state.header.stamp.nanosec * 1e-9
        task = TASKS[state.task]

        if not self.steps or self.steps[-1]['task'] != task:
            self.save()
            self.steps.append({
                'task': task, 'why': state.reason, 'from_s': round(time_s, 2)})

        self.steps[-1]['to_s'] = round(time_s, 2)
        self.steps[-1]['reason'] = state.reason

    def save(self):
        self.file.write_text(json.dumps(self.steps, indent=1))


def main():
    rclpy.init()
    driver = Driver(Path(os.environ['LANCE_MISSION']))

    try:
        rclpy.spin(driver.node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        driver.save()


if __name__ == '__main__':
    main()
