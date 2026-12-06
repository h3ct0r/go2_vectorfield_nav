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
        [rviz:=true] [gait:=free_walk] [terrain:=false] [rear_lidar:=false]
    ros2 run go2_vf_bringup send_goal.py 3 0            # or --world blocks for the scenario's goal

Start-up order (go2_nav_adapter's gait_manager): the controller stands the robot up, holds it still,
the LIO starts on that still stand (lio.launch.py controller:=fw_rl) and publishes map -> odom, then the
walking policy is switched on and ~/ready goes true. Nav2 starts at once and waits for the frames.
Without the LIO (lio:=false) map is odom (a static identity transform).

The simulated sensors are the L1 (/lidar/points) and a Mid-360 (/mid360/points, the LIO's lidar).
rear_lidar:=true adds a second L1 on the back (/lidar_rear/points, frame lidar_rear), the head L1 mirrored: its
hemisphere looks down and behind the robot, where the head L1 and the level Mid-360 see little (the steps below a
robot that walks down stairs backwards). It feeds the costmaps (or the terrain map) with the other two.
Everything runs on wall time: unitree_mujoco publishes no /clock.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from go2_vf_bringup import default_policies_dir, world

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
    ('policies_dir', default_policies_dir(), "fw_rl_controller's policies (unitree_firmware_rl/policies)"),
    ('mid360_pose', '-0.14 0 0.11 0 0 0', 'x y z roll pitch yaw of the Mid-360 in the trunk frame'),
    ('rear_lidar', 'false', 'a second L1 on the back, looking down behind the robot: /lidar_rear/points'),
    (
        'rear_lidar_pose',
        '-0.25 0 -0.03 0 2.8782 3.14159',
        'x y z roll pitch yaw of the rear L1 in the trunk frame (the head L1 mirrored, tilted 15 degrees back)',
    ),
    ('domain', '1', "unitree_sdk2's DDS domain (apart from ROS_DOMAIN_ID)"),
    ('extra_params', '', 'more Nav2 overlay files, space separated (nav2.launch.py)'),
)


def _include(package, launch_file, arguments):
    path = os.path.join(get_package_share_directory(package), 'launch', launch_file)
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(path), launch_arguments=arguments.items())


def _rear_lidar(scene_or_name, pose_text):
    """A second L1 on the back: its frame (trunk -> lidar_rear) and its own instance of fw_bringup's MuJoCo
    sensors node, which mirrors the robot into the same scene and ray-casts /lidar_rear/points."""
    pose = [float(v) for v in pose_text.replace(',', ' ').split()]
    if len(pose) != 6:
        raise RuntimeError("rear_lidar_pose: 'x y z roll pitch yaw' in the trunk frame")
    scene = os.path.expanduser(scene_or_name)
    if not os.path.isfile(scene):  # one of fw_bringup's worlds by name, as fw_rl.launch.py finds it
        scene = os.path.join(get_package_share_directory('fw_bringup'), 'worlds', 'mujoco', f'{scene_or_name}.xml')
    robot_dir = os.path.normpath(
        os.path.join(os.environ.get('UNITREE_MUJOCO_DIR', ''), '..', '..', 'unitree_robots', 'go2')
    )
    x, y, z, roll, pitch, yaw = (str(v) for v in pose)
    return [
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='lidar_rear_frame',
            output='screen',
            arguments=['--x', x, '--y', y, '--z', z, '--roll', roll, '--pitch', pitch, '--yaw', yaw]
            + ['--frame-id', 'trunk', '--child-frame-id', 'lidar_rear'],
        ),
        Node(
            package='fw_bringup',
            executable='mujoco_sensors_node.py',
            name='mujoco_lidar_rear',
            output='screen',
            parameters=[
                {
                    'scene': scene,
                    'robot_dir': robot_dir,
                    'lidars': ['lidar_rear'],
                    'lidar_rear.model': 'l1',
                    'lidar_rear.pose': pose,
                }
            ],
            additional_env={'MUJOCO_GL': 'egl'},
        ),
    ]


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
                'world': world(cfg['world']),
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
            # in simulation a fall that ends in damping stands up again; on the robot it stays down
            parameters=[{'gait': cfg['gait'], 'wait_for_frame': 'map' if lio else '', 'stand_after_damping': True}],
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
    clouds = ['/lidar/points', '/mid360/points']
    if cfg['rear_lidar'] == 'true':
        actions += _rear_lidar(world(cfg['world']), cfg['rear_lidar_pose'])
        clouds.append('/lidar_rear/points')
    if cfg['nav'] == 'true':
        actions.append(
            _include(
                'go2_vf_bringup',
                'nav2.launch.py',
                {
                    'global_frame': 'map',
                    'clouds': ' '.join(clouds),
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
