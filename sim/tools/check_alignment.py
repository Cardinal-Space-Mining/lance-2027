"""Run A3.11 against LANCE's autonomous localization controller (requires ROS 2)."""

import argparse
import json
import math
import os
import signal
import subprocess
import sys
import time
from contextlib import ExitStack, contextmanager
from pathlib import Path

import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from scipy.spatial.transform import Rotation
from std_msgs.msg import String
from std_srvs.srv import SetBool
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException

ROOT = Path(__file__).resolve().parents[1]
STARTS = [(x, y, heading) for x, y in [(0.75, 0.75), (1.1, 1.0)] for heading in range(0, 360, 90)]


@contextmanager
def launch(command, cwd, log):
    with log.open('w') as output:
        process = subprocess.Popen(
            command, cwd=cwd, stdout=output, stderr=subprocess.STDOUT, start_new_session=True
        )
        try:
            yield process
        finally:
            try:
                # run.sh waits for ros2 launch, which forwards SIGINT to every
                # node. Signalling the whole group would interrupt cleanup twice.
                if command[0] == './src/run.sh':
                    subprocess.run(['pkill', '-INT', '-P', str(process.pid)], check=False)
                else:
                    process.send_signal(signal.SIGINT)
                process.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()
            except ProcessLookupError:
                pass


class Alignment:
    def __init__(self, node):
        self.buffer = Buffer()
        self.seconds = 0.0
        self.status = ''
        self.started = False
        self.aligned_s = None
        self.auto = node.create_client(SetBool, '/lance/set_auto_mode')
        self.alignment = node.create_client(SetBool, '/cardinal_perception/set_global_alignment')
        node.create_subscription(Clock, '/clock', self.clock, qos_profile_sensor_data)
        node.create_subscription(TFMessage, '/tf', self.transforms, qos_profile_sensor_data)
        node.create_subscription(
            String, '/lance/op_status', self.operation, qos_profile_sensor_data
        )

    def clock(self, message):
        self.seconds = message.clock.sec + message.clock.nanosec * 1e-9

    def operation(self, message):
        if self.status != message.data:
            self.status = message.data
            print(round(self.seconds, 2), self.status, flush=True)

    def transforms(self, message):
        for transform in message.transforms:
            self.buffer.set_transform(transform, 'alignment_check')
            if (
                self.started
                and self.aligned_s is None
                and (transform.header.frame_id, transform.child_frame_id) == ('map', 'odom')
            ):
                self.aligned_s = self.seconds

    def pose_error(self):
        # Compare at the last common perception stamp, even while turning.
        try:
            pose = self.buffer.lookup_transform('map', 'base_link', Time())
            truth = self.buffer.lookup_transform(
                'gz_map', 'gz_base_link', Time.from_msg(pose.header.stamp)
            )
        except TransformException:
            return None
        estimate, actual = pose.transform, truth.transform
        distance_m = math.hypot(
            estimate.translation.x - actual.translation.x,
            estimate.translation.y - actual.translation.y,
        )

        def yaw(transform):
            q = transform.rotation
            return Rotation.from_quat([q.x, q.y, q.z, q.w]).as_euler('ZYX')[0]

        yaw_error = math.remainder(yaw(estimate) - yaw(actual), math.tau)
        return dict(position_m=distance_m, yaw_deg=math.degrees(yaw_error))

    def monitor(self, node, processes):
        deadline = time.monotonic() + 180
        request = None
        while time.monotonic() < deadline:
            if any(process.poll() is not None for process in processes):
                return 'process exited'
            rclpy.spin_once(node, timeout_sec=0.1)
            if self.seconds >= 90 and self.aligned_s is None:
                return 'timeout'
            if (
                request is None
                and self.seconds >= 1
                and self.alignment.service_is_ready()
                and self.auto.service_is_ready()
            ):
                request = self.auto.call_async(SetBool.Request(data=True))
                self.started = True
            if request is not None and request.done():
                if not request.result().success:
                    return 'autonomy rejected'
                if self.aligned_s is not None:
                    if self.pose_error() is None:
                        if self.seconds - self.aligned_s > 2:
                            return 'missing pose'
                        continue
                    return 'pass'
        return 'wall timeout'


def run_case(workspace, directory, index, domain, motors):
    x, y, heading = STARTS[index]
    os.environ['ROS_DOMAIN_ID'] = str(domain)
    directory.mkdir(parents=True)
    with ExitStack() as stack:
        rclpy.init(args=[])
        stack.callback(rclpy.try_shutdown)
        node = rclpy.create_node('check_alignment')
        stack.callback(node.destroy_node)
        check = Alignment(node)
        lance = stack.enter_context(
            launch(
                [
                    './src/run.sh',
                    '--local',
                    'luna_full:=lance2_ksc',
                    'luna_sim:=null',
                    'joy_node:=null',
                    'foxglove_bridge:=null',
                ],
                workspace,
                directory / 'lance.log',
            )
        )
        bridge = stack.enter_context(
            launch(
                [
                    sys.executable,
                    '-m',
                    'lunasim',
                    'bridge',
                    '--start',
                    str(x),
                    str(y),
                    str(math.radians(heading)),
                    '--motors',
                    motors,
                ],
                ROOT,
                directory / 'bridge.log',
            )
        )
        result = check.monitor(node, (lance, bridge))
        return dict(
            start_m=[x, y],
            heading_deg=heading,
            result=result,
            aligned_s=check.aligned_s,
            last_clock_s=check.seconds,
            status=check.status,
            error=check.pose_error(),
        )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('workspace', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--domain', type=int, required=True)
    parser.add_argument('--case', type=int, choices=range(len(STARTS)))
    parser.add_argument(
        '--motors',
        choices=('gazebo', 'talon'),
        default='gazebo',
        help="as in the workspace's luna_sim preset: without a motor_sim in lance only talon moves",
    )
    args = parser.parse_args()
    workspace = args.workspace.resolve()
    os.environ['RMW_IMPLEMENTATION'] = 'rmw_cyclonedds_cpp'
    os.environ['CYCLONEDDS_URI'] = (workspace / 'src/project/cyclonedds.xml').as_uri()
    if (
        not (workspace / 'src/run.sh').is_file()
        or not (workspace / 'src/project/cyclonedds.xml').is_file()
    ):
        parser.error('expected a LANCE workspace with src/run.sh and src/project/cyclonedds.xml')
    if args.output.exists():
        parser.error('choose a new output directory to preserve previous results')
    results = []
    cases = range(len(STARTS)) if args.case is None else [args.case]
    for index in cases:
        result = run_case(
            workspace, args.output / str(index), index, args.domain + index, args.motors
        )
        results.append(result)
        print(json.dumps(result), flush=True)
        (args.output / 'results.json').write_text(json.dumps(results, indent=2) + '\n')
    return int(any(result['result'] != 'pass' for result in results))


if __name__ == '__main__':
    sys.exit(main())
