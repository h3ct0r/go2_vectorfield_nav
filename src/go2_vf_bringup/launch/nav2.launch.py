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
"""Nav2 for the Go2 with the vector-field controller as the local planner.

Merges config/vectorfield_overlay.yaml (and any extra_params) onto fw_bringup's nav2_go2.yaml,
validates the result with the controller's own validator (what vf-tune runs) and starts
fw_bringup's nav2.launch.py on it with controller:=file: its costmaps fed by the lidar clouds,
the global planner, the behaviour tree without the back-up recovery, and the velocity smoother
publishing straight to fw_rl_controller's Move input (cmd_vel_out).

    ros2 launch go2_vf_bringup nav2.launch.py [global_frame:=map] [clouds:="/lidar/points /mid360/points"]
        [terrain:=false] [extra_params:=my_overrides.yaml] [validate:=true]
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

ARGS = (
    ('base_params', '', "the Nav2 parameter file the overlay goes onto (default: fw_bringup's nav2_go2.yaml)"),
    ('overlay', '', "the controller overlay (default: this package's config/vectorfield_overlay.yaml)"),
    ('extra_params', '', 'more overlay files, space separated, applied after the overlay (e.g. tuning)'),
    ('validate', 'true', "run the controller's validator on the merged file; false: only print its findings"),
    ('global_frame', 'map', 'the global costmap and the goals: map (lio.launch.py) or odom'),
    ('clouds', '/lidar/points /mid360/points', 'point cloud topics for the costmaps, space separated'),
    ('terrain', 'false', "fw_bringup's terrain map in the costmaps (steps, holes, slopes) instead of the voxel layers"),
    ('recoveries', 'no_backup', 'no_backup | wait_only | all (fw_bringup/config)'),
    ('cmd_vel_out', '/fw_rl_controller/move', "the velocity smoother's output: the controller's Move input (Twist)"),
    ('yaw_rate_loop', 'false', "fw_bringup's yaw-rate integral between the smoother and the controller"),
    ('use_sim_time', 'false', 'true with Gazebo (unitree_mujoco publishes no /clock)'),
)


def _merged_params(cfg):
    """Write the merged parameter file; return its path."""
    from vectorfield_bringup.params import merge, write_params  # from the workspace, at launch time

    share = get_package_share_directory('go2_vf_bringup')
    base = cfg['base_params'] or os.path.join(get_package_share_directory('fw_bringup'), 'config', 'nav2_go2.yaml')
    overlays = [cfg['overlay'] or os.path.join(share, 'config', 'vectorfield_overlay.yaml')]
    overlays += [os.path.expanduser(p) for p in cfg['extra_params'].split()]
    return write_params(merge(overlays, base=os.path.expanduser(base)))


def _validate(path, strict):
    """The controller's validator (vf-tune) on the merged file; errors abort the launch when strict."""
    try:
        from vectorfield_tools import vf_tune
    except ImportError as error:  # vectorfield_py not built: the controller validates at configure anyway
        print(f'nav2.launch.py: validator unavailable ({error}); controller_server validates at configure')
        return
    status = vf_tune.main([path])
    if status != 0 and strict:
        raise RuntimeError(
            f'the merged Nav2 parameters failed the controller validator (vf-tune exit {status}); '
            f'see the findings above, or launch with validate:=false to try anyway'
        )


def setup(context):
    cfg = {name: LaunchConfiguration(name).perform(context) for name, _, _ in ARGS}
    params = _merged_params(cfg)
    print(f'nav2.launch.py: merged parameters in {params}')
    _validate(params, cfg['validate'] == 'true')
    fw_launch = os.path.join(get_package_share_directory('fw_bringup'), 'launch', 'nav2.launch.py')
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(fw_launch),
            launch_arguments={
                'params': params,
                'controller': 'file',
                'clouds': cfg['clouds'],
                'terrain': cfg['terrain'],
                'global_frame': cfg['global_frame'],
                'recoveries': cfg['recoveries'],
                'cmd_vel_out': cfg['cmd_vel_out'],
                'yaw_rate_loop': cfg['yaw_rate_loop'],
                'use_sim_time': cfg['use_sim_time'],
            }.items(),
        )
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(name, default_value=default, description=description)
            for name, default, description in ARGS
        ]
        + [OpaqueFunction(function=setup)]
    )
