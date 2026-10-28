#!/usr/bin/env python3
# Copyright 2026 Héctor Azpúrua
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""Send the Go2 a NavigateToPose goal once it walks, and report how it went.

    ros2 run go2_vf_bringup send_goal.py X Y [YAW] [--frame map] [--timeout 180]
    ros2 run go2_vf_bringup send_goal.py --world cave          # the scenario's goal (worlds/scenarios.json)

Waits for gait_manager's ~/ready (the robot stands and walks), then for Nav2's navigate_to_pose
action, sends the goal and prints the result, the time it took and the final distance to the goal
from /odom (ground truth in MuJoCo when the goal frame is odom; with map == odom at the start, a
few centimetres off otherwise). Exit status 0 on success, 1 otherwise.
"""

import argparse
import json
import math
import os
import sys
import time

import rclpy
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def scenario_goal(world):
    """(x, y) of the scenario's last waypoint: this package's worlds/scenarios.json, then fw_bringup's."""
    scenarios = {}
    for package in ('fw_bringup', 'go2_vf_bringup'):  # ours last, so ours win
        path = os.path.join(get_package_share_directory(package), 'worlds', 'scenarios.json')
        with open(path, encoding='utf-8') as stream:
            scenarios.update(json.load(stream))
    if world not in scenarios:
        raise SystemExit(f'unknown world {world!r}; one of: {", ".join(sorted(scenarios))}')
    x, y = scenarios[world]['waypoints'][-1][:2]
    return float(x), float(y)


class GoalClient(Node):
    """One goal, with the robot's readiness and odometry alongside."""

    def __init__(self, ready_topic):
        super().__init__('send_goal')
        self.ready = False
        self.odom = None
        self.create_subscription(Bool, ready_topic, self._on_ready, LATCHED)
        self.create_subscription(Odometry, '/odom', self._on_odom, 10)
        self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.lifecycle = self.create_client(GetState, '/bt_navigator/get_state')
        self.distance_remaining = None

    def _on_ready(self, msg):
        self.ready = msg.data

    def _on_odom(self, msg):
        self.odom = msg.pose.pose.position

    def wait(self, predicate, timeout, what):
        """Spin until the predicate holds; log (when `what` is given) and return False after timeout seconds."""
        end = time.monotonic() + timeout
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.1)
            if predicate():
                return True
        if what:
            self.get_logger().error(f'timed out after {timeout:.0f} s waiting for {what}')
        return False

    def navigator_active(self):
        """Whether bt_navigator's lifecycle state is active (its action server rejects goals before)."""
        if not self.lifecycle.service_is_ready():
            return False
        future = self.lifecycle.call_async(GetState.Request())
        rclpy.spin_until_future_complete(self, future, timeout_sec=1.0)
        return future.done() and future.result() is not None and future.result().current_state.label == 'active'

    def navigate(self, x, y, yaw, frame, timeout):
        """Send one NavigateToPose goal and report; return True on success."""
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = frame
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = x, y
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.get_logger().info(f'goal ({x:.2f}, {y:.2f}, {math.degrees(yaw):.0f}°) in {frame}')
        start = time.monotonic()
        handle = None
        for attempt in range(5):  # a navigator still activating rejects goals
            future = self.client.send_goal_async(goal, feedback_callback=self._on_feedback)
            if not self.wait(future.done, 10.0, 'the goal to be accepted'):
                return False
            handle = future.result()
            if handle.accepted:
                break
            self.get_logger().warning(f'goal rejected (attempt {attempt + 1}), retrying in 2 s')
            self.wait(lambda: False, 2.0, '')
        if handle is None or not handle.accepted:
            self.get_logger().error('goal rejected')
            return False
        result = handle.get_result_async()
        if not self.wait(result.done, timeout, 'the navigation to finish'):
            handle.cancel_goal_async()
            return False
        status = result.result().status
        elapsed = time.monotonic() - start
        name = {
            GoalStatus.STATUS_SUCCEEDED: 'succeeded',
            GoalStatus.STATUS_ABORTED: 'aborted',
            GoalStatus.STATUS_CANCELED: 'canceled',
        }.get(status, f'status {status}')
        self.wait(lambda: self.odom is not None, 2.0, 'odometry')
        final = math.hypot(self.odom.x - x, self.odom.y - y) if self.odom is not None else float('nan')
        self.get_logger().info(f'{name} in {elapsed:.1f} s; {final:.2f} m from the goal by /odom')
        return status == GoalStatus.STATUS_SUCCEEDED

    def _on_feedback(self, msg):
        remaining = msg.feedback.distance_remaining
        if self.distance_remaining is None or abs(remaining - self.distance_remaining) > 0.5:
            self.get_logger().info(f'{remaining:.1f} m to go')
            self.distance_remaining = remaining


def main():
    """Parse the arguments, wait for the robot, send the goal; exit 0 on success."""
    ap = argparse.ArgumentParser(description=__doc__.split('\n', 1)[0])
    ap.add_argument('x', nargs='?', type=float)
    ap.add_argument('y', nargs='?', type=float)
    ap.add_argument(
        'yaw', nargs='?', type=float, default=0.0, help='goal yaw in degrees (the goal yaw is free by default)'
    )
    ap.add_argument('--world', help='a fw_bringup scenario: its goal instead of X Y')
    ap.add_argument('--frame', default='map')
    ap.add_argument('--timeout', type=float, default=180.0, help='seconds for the navigation')
    ap.add_argument('--ready-timeout', type=float, default=300.0, help='seconds for the robot to walk')
    ap.add_argument('--ready-topic', default='/gait_manager/ready')
    args, _ = ap.parse_known_args()
    if args.world:
        args.x, args.y = scenario_goal(args.world)
    elif args.x is None or args.y is None:
        ap.error('give X Y or --world')

    rclpy.init()
    node = GoalClient(args.ready_topic)
    ok = False
    try:
        node.get_logger().info('waiting for the robot to walk (gait_manager ready)')
        if (
            node.wait(lambda: node.ready, args.ready_timeout, 'the robot to walk')
            and node.wait(lambda: node.client.server_is_ready(), 60.0, 'navigate_to_pose')
            and node.wait(node.navigator_active, 120.0, 'bt_navigator to be active')
        ):
            ok = node.navigate(args.x, args.y, math.radians(args.yaw), args.frame, args.timeout)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
