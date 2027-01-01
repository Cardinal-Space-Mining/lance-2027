"""What the bridge stamps its messages with. Needs ROS 2 sourced; skipped elsewhere."""

import importlib.util
import unittest
from types import SimpleNamespace

import numpy as np

from lunasim.ros import lidar_layout
from lunasim.ros.session import TICK_S, SimSession

ROS = all(importlib.util.find_spec(name) for name in ('rclpy', 'sensor_msgs', 'tf2_msgs'))


def seconds(header):
    return header.stamp.sec + header.stamp.nanosec * 1e-9


@unittest.skipUnless(ROS, 'needs ROS 2 sourced')
class BridgeStampsTest(unittest.TestCase):
    def publish(self, num_ticks):
        """The messages of a few ticks by publisher, without a node."""
        from lunasim.ros.bridge import LunaSimBridge

        class Unconnected(LunaSimBridge):
            def __init__(self):  # no node: publish_tick only needs these
                self.options = SimpleNamespace(ground_truth_tf=True)
                self.talons, self.power_pubs = None, {}
                self.sent = {}

            def __getattr__(self, name):
                if not name.endswith('_pub'):
                    raise AttributeError(name)
                messages = self.sent.setdefault(name, [])
                return SimpleNamespace(publish=messages.append)

        bridge = Unconnected()
        session = SimSession(seed=7, camera_hz=20, camera_size=(32, 18))
        for _ in range(num_ticks):
            bridge.publish_tick(session.step())
        return bridge.sent

    def test_only_the_scan_goes_by_the_start_of_the_tick(self):
        sent = self.publish(3)
        ends = TICK_S * np.arange(1, 4)
        # The first would be stamped 0, which means no time in ROS.
        for scan, end in zip(sent['scan_pub'], ends[1:], strict=True):
            points = np.frombuffer(scan.data, lidar_layout.POINT_DTYPE)
            first_s = lidar_layout.point_times_us(points).min() * 1e-6
            self.assertAlmostEqual(seconds(scan.header), end - TICK_S)
            self.assertLessEqual(seconds(scan.header), first_s + 1e-9)
            self.assertLess(first_s - seconds(scan.header), 0.001)
        for name in ('image_pub', 'left_odom_pub', 'joint_pub'):
            np.testing.assert_allclose([seconds(m.header) for m in sent[name]], ends)
        truth = [seconds(message.transforms[0].header) for message in sent['tf_pub']]
        np.testing.assert_allclose(truth, ends)
        imu = [seconds(message.header) for message in sent['imu_pub']]
        np.testing.assert_allclose(imu, 0.01 * np.arange(1, 16))


if __name__ == '__main__':
    unittest.main()
