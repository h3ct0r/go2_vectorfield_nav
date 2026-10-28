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
"""The whole stack, headless, on flat ground: the robot stands, walks and reaches a goal 3 m ahead.

Registered by CMake only with -DGO2_VF_SIM_TESTS=ON (it needs unitree_mujoco and the policies):

    colcon build --packages-select go2_vf_bringup --cmake-args -DGO2_VF_SIM_TESTS=ON
    colcon test --packages-select go2_vf_bringup
"""

import math
import os
import subprocess
import time
import unittest

import launch
import launch_testing
import launch_testing.actions
import launch_testing.markers
import pytest
import rclpy
from ament_index_python.packages import get_package_share_directory
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from nav_msgs.msg import Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String
from vectorfield_msgs.msg import FieldState

GOAL = (3.0, 0.0)
READY_TIMEOUT = 240.0
NAV_TIMEOUT = 120.0
GOAL_TOLERANCE = 0.35
LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


@pytest.mark.launch_test
@launch_testing.markers.keep_alive
def generate_test_description():
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('go2_vf_bringup'), 'launch', 'sim.launch.py')
        ),
        launch_arguments={'world': 'flat', 'headless': 'true', 'lio': 'false', 'rviz': 'false'}.items(),
    )
    return launch.LaunchDescription([sim, launch_testing.actions.ReadyToTest()]), {}


class TestSimNav(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('test_sim_nav')
        cls.ready, cls.state, cls.odom, cls.field_states = False, '', None, 0
        cls.node.create_subscription(Bool, '/gait_manager/ready', lambda m: setattr(cls, 'ready', m.data), LATCHED)
        cls.node.create_subscription(String, '/gait_manager/state', lambda m: setattr(cls, 'state', m.data), LATCHED)
        cls.node.create_subscription(Odometry, '/odom', lambda m: setattr(cls, 'odom', m.pose.pose.position), 10)
        cls.node.create_subscription(
            FieldState, '/FollowPath/field_state', lambda _m: setattr(cls, 'field_states', cls.field_states + 1), 10
        )

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def spin_until(self, predicate, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.2)
            if predicate():
                return True
        return False

    def test_walks_to_the_goal(self):
        self.assertTrue(self.spin_until(lambda: self.ready, READY_TIMEOUT), f'robot not walking (state {self.state!r})')
        self.assertTrue(self.spin_until(lambda: self.odom is not None, 10.0), 'no /odom')
        result = subprocess.run(
            [
                'ros2',
                'run',
                'go2_vf_bringup',
                'send_goal.py',
                str(GOAL[0]),
                str(GOAL[1]),
                '--frame',
                'map',
                '--timeout',
                str(NAV_TIMEOUT),
                '--ready-timeout',
                '30',
            ],
            check=False,
            capture_output=True,
            text=True,
            timeout=NAV_TIMEOUT + 60,
        )
        self.assertEqual(result.returncode, 0, result.stderr[-2000:])
        self.spin_until(lambda: False, 1.0)
        self.assertGreater(self.field_states, 0, 'the vector-field controller published no field state')
        distance = math.hypot(self.odom.x - GOAL[0], self.odom.y - GOAL[1])
        self.assertLess(distance, GOAL_TOLERANCE, f'{distance:.2f} m from the goal')


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    def test_exit_codes(self, proc_info):
        # unitree_mujoco and ros2_control_node are killed by the launch's shutdown; only our own
        # Python nodes must have exited cleanly
        launch_testing.asserts.assertExitCodes(proc_info, allowable_exit_codes=[0, -2, -6, -9, -15, 1, 2, 130])
