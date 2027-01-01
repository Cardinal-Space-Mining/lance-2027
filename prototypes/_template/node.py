"""Takes the place of a real program:

    pixi run launch source:=bench \\
        replace:=autonomy=prototypes/YYYY-MM-NAME/node.py

This one drives in a slow circle whenever autonomy is switched on. Change
`decide`.
"""
import rclpy
from lance_msgs.msg import (
    AutonomyState, MotorStates, PoseEstimate, RobotCommand, TerrainGrid)
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

NEWEST = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)


class Prototype(Node):
    def __init__(self):
        super().__init__('autonomy')
        self.pose = None
        self.terrain = None
        self.motors = None

        self.create_subscription(
            PoseEstimate, '/perception/pose', self.take_pose, NEWEST)
        self.create_subscription(
            TerrainGrid, '/perception/terrain', self.take_terrain, NEWEST)
        self.create_subscription(
            MotorStates, '/motors/states', self.take_motors, NEWEST)

        self.publisher = self.create_publisher(
            AutonomyState, '/autonomy/state', NEWEST)
        self.create_timer(0.05, self.step)

    def take_pose(self, message):
        self.pose = message

    def take_terrain(self, message):
        self.terrain = message

    def take_motors(self, message):
        self.motors = message

    def decide(self):
        """What the robot should do now, in metres and radians a second, and
        why."""
        command = RobotCommand(drive_speed_mps=0.1, turn_rate_radps=0.2)
        return command, 'a slow circle'

    def step(self):
        if self.pose is None or self.terrain is None:
            return

        command, reason = self.decide()

        state = AutonomyState()
        state.header.stamp = self.get_clock().now().to_msg()
        state.task = AutonomyState.TASK_DRIVE_TO_DIG
        state.stage = 'prototype'
        state.reason = reason
        state.command = command
        self.publisher.publish(state)


if __name__ == '__main__':
    rclpy.init()
    rclpy.spin(Prototype())
