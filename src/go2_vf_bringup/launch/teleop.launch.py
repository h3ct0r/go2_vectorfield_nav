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
"""The Go2 driven from the keyboard, in MuJoCo or on the robot: a controller and keyboard_teleop.

    ros2 launch go2_vf_bringup teleop.launch.py                                 # fw_rl in MuJoCo
    ros2 launch go2_vf_bringup teleop.launch.py controller:=fw_sport world:=office   # with body height
    ros2 launch go2_vf_bringup teleop.launch.py sim:=real network_interface:=eth0    # the robot

controller:=fw_rl runs the RL walking policies (as sim.launch.py does), at a fixed body height;
controller:=fw_sport runs the port of the normal mode's trot, which takes body height commands.
The keys are read in an xterm (terminal:=xterm, the default) or, with terminal:=none, from
`ros2 run go2_nav_adapter keyboard_teleop --ros-args -p controller:=<controller>` in a shell.
On the robot, release its sport mode first (README, Running on the real Go2).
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
    ('controller', 'fw_rl', 'fw_rl (RL walking policies, fixed height) | fw_sport (normal-mode trot, body height)'),
    ('sim', 'mujoco', 'mujoco | real'),
    ('world', 'flat', "MuJoCo: this package's worlds (cave, office, warehouse), fw_bringup's, or a scene file"),
    ('headless', 'false', 'MuJoCo: run unitree_mujoco without a window'),
    ('network_interface', 'eth0', "real: the computer's interface on the robot's network"),
    ('terminal', 'xterm', 'xterm: read the keys in a new xterm | none: run keyboard_teleop yourself'),
    ('rviz', 'false', 'start RViz with rviz/go2_vf.rviz'),
    ('policies_dir', default_policies_dir(), 'fw_rl: the policies (unitree_firmware_rl/policies)'),
)
CONTROLLERS = ('fw_rl', 'fw_sport')


def setup(context):
    cfg = {name: LaunchConfiguration(name).perform(context) for name, _, _ in ARGS}
    if cfg['controller'] not in CONTROLLERS:
        raise RuntimeError(f'controller must be one of {CONTROLLERS}, not {cfg["controller"]!r}')
    if cfg['sim'] not in ('mujoco', 'real'):
        raise RuntimeError(f'sim must be mujoco or real, not {cfg["sim"]!r}')
    if cfg['terminal'] not in ('xterm', 'none'):
        raise RuntimeError(f'terminal must be xterm or none, not {cfg["terminal"]!r}')
    robot = {
        'sim': cfg['sim'],
        'controller': cfg['controller'],
        'policies_dir': cfg['policies_dir'],
        'odom_tf': 'true',
        'sport_api': 'false',
        'keyboard': 'false',
    }
    if cfg['sim'] == 'mujoco':
        robot.update(start_sim='true', world=world(cfg['world']), headless=cfg['headless'])
    else:
        robot['network_interface'] = cfg['network_interface']
    fw_rl_launch = os.path.join(get_package_share_directory('fw_bringup'), 'launch', 'fw_rl.launch.py')
    actions = [IncludeLaunchDescription(PythonLaunchDescriptionSource(fw_rl_launch), launch_arguments=robot.items())]
    if cfg['terminal'] == 'xterm':
        actions.append(
            Node(
                package='go2_nav_adapter',
                executable='keyboard_teleop',
                output='screen',
                prefix='xterm -title "Go2 keyboard teleop" -geometry 100x14 -e',
                parameters=[{'controller': cfg['controller']}],
            )
        )
    if cfg['rviz'] == 'true':
        rviz_config = os.path.join(get_package_share_directory('go2_vf_bringup'), 'rviz', 'go2_vf.rviz')
        actions.append(Node(package='rviz2', executable='rviz2', output='log', arguments=['-d', rviz_config]))
    return actions


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(name, default_value=default, description=description)
            for name, default, description in ARGS
        ]
        + [OpaqueFunction(function=setup)]
    )
