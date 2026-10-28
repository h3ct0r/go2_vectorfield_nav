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
"""The whole stack in MuJoCo: the Go2 (fw_rl.launch.py), its gait manager, BIEVR-LIO, Nav2 with the
vector-field controller, and RViz.

    ros2 launch go2_vf_bringup sim.launch.py [world:=blocks] [headless:=false] [lio:=true] [nav:=true]
        [rviz:=true] [gait:=free_walk] [terrain:=false]
    ros2 run go2_vf_bringup send_goal.py 3 0            # or --world blocks for the scenario's goal

Start-up order (go2_nav_adapter's gait_manager): the controller stands the robot up, holds it still,
the LIO starts on that still stand (lio.launch.py controller:=fw_rl) and publishes map -> odom, then the
walking policy is switched on and ~/ready goes true. Nav2 starts at once and waits for the frames.
Without the LIO (lio:=false) map is odom (a static identity transform).

The simulated sensors are the L1 (/lidar/points) and a Mid-360 (/mid360/points, the LIO's lidar).
Everything runs on wall time: unitree_mujoco publishes no /clock.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _default_policies_dir():
    """unitree_firmware_rl/policies in this workspace, or the firmware's own default."""
    workspace = os.environ.get('ROS_WORKSPACE', os.path.expanduser('~/ros2_ws'))
    candidate = os.path.join(workspace, 'src', 'unitree_firmware_rl', 'policies')
    return candidate if os.path.isdir(candidate) else os.path.expanduser('~/unitree_firmware_rl/policies')


ARGS = (
    (
        'world',
        'blocks',
        "this package's worlds (cave, office, warehouse), fw_bringup's (flat, blocks, hall, curbs, stairs_low, ...) "
        'or a MuJoCo scene file',
    ),
    ('headless', 'false', 'run unitree_mujoco without a display (its viewer renders into Xvfb)'),
    ('gait', 'free_walk', 'the walking policy: free_walk | classic_walk'),
    ('lio', 'true', 'BIEVR-LIO on the Mid-360: map -> odom; false: map is odom'),
    ('nav', 'true', 'start Nav2 (launch/nav2.launch.py)'),
    ('rviz', 'true', 'start RViz with rviz/go2_vf.rviz'),
    ('terrain', 'false', "fw_bringup's terrain map in the costmaps instead of the voxel layers"),
    ('policies_dir', _default_policies_dir(), "fw_rl_controller's policies (unitree_firmware_rl/policies)"),
    ('mid360_pose', '-0.14 0 0.11 0 0 0', 'x y z roll pitch yaw of the Mid-360 in the trunk frame'),
    ('domain', '1', "unitree_sdk2's DDS domain (apart from ROS_DOMAIN_ID)"),
    ('extra_params', '', 'more Nav2 overlay files, space separated (nav2.launch.py)'),
)


def _world(name):
    """This package's worlds/mujoco/<name>.xml when it exists, else the name (fw_bringup's worlds) or a path."""
    ours = os.path.join(get_package_share_directory('go2_vf_bringup'), 'worlds', 'mujoco', f'{name}.xml')
    return ours if os.path.isfile(ours) else name


def _include(package, launch_file, arguments):
    path = os.path.join(get_package_share_directory(package), 'launch', launch_file)
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(path), launch_arguments=arguments.items())


def setup(context):
    cfg = {name: LaunchConfiguration(name).perform(context) for name, _, _ in ARGS}
    lio = cfg['lio'] == 'true'
    share = get_package_share_directory('go2_vf_bringup')
    actions = [
        _include(
            'fw_bringup',
            'fw_rl.launch.py',
            {
                'sim': 'mujoco',
                'controller': 'fw_rl',
                'start_sim': 'true',
                'world': _world(cfg['world']),
                'headless': cfg['headless'],
                'policies_dir': cfg['policies_dir'],
                'domain': cfg['domain'],
                'sensors': 'true',
                'mid360': 'true',
                'mid360_pose': cfg['mid360_pose'],
                'odom_tf': 'true',
                'sport_api': 'false',
                'keyboard': 'false',
            },
        ),
        Node(
            package='go2_nav_adapter',
            executable='gait_manager',
            output='screen',
            parameters=[{'gait': cfg['gait'], 'wait_for_frame': 'map' if lio else ''}],
        ),
    ]
    if lio:
        actions.append(
            _include(
                'fw_bringup',
                'lio.launch.py',
                {'sim': 'mujoco', 'controller': 'fw_rl', 'lidar': 'mid360', 'mid360_pose': cfg['mid360_pose']},
            )
        )
    else:
        actions.append(
            Node(
                package='tf2_ros',
                executable='static_transform_publisher',
                name='map_to_odom',
                output='screen',
                arguments=['--frame-id', 'map', '--child-frame-id', 'odom'],
            )
        )
    if cfg['nav'] == 'true':
        actions.append(
            _include(
                'go2_vf_bringup',
                'nav2.launch.py',
                {
                    'global_frame': 'map',
                    'clouds': '/lidar/points /mid360/points',
                    'terrain': cfg['terrain'],
                    'extra_params': cfg['extra_params'],
                },
            )
        )
    if cfg['rviz'] == 'true':
        actions.append(
            Node(
                package='rviz2',
                executable='rviz2',
                name='rviz2',
                output='log',
                arguments=['-d', os.path.join(share, 'rviz', 'go2_vf.rviz')],
            )
        )
    return actions


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(name, default_value=default, description=description)
            for name, default, description in ARGS
        ]
        + [OpaqueFunction(function=setup)]
    )
