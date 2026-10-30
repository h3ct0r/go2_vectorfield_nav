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
"""Helpers shared by this package's launch files."""

import os

from ament_index_python.packages import get_package_share_directory


def default_policies_dir():
    """Return unitree_firmware_rl/policies in this workspace, or the firmware's own default."""
    workspace = os.environ.get('ROS_WORKSPACE', os.path.expanduser('~/ros2_ws'))
    candidate = os.path.join(workspace, 'src', 'unitree_firmware_rl', 'policies')
    return candidate if os.path.isdir(candidate) else os.path.expanduser('~/unitree_firmware_rl/policies')


def world(name):
    """Return this package's worlds/mujoco/<name>.xml when it exists, else the name (fw_bringup's worlds) or a path."""
    ours = os.path.join(get_package_share_directory('go2_vf_bringup'), 'worlds', 'mujoco', f'{name}.xml')
    return ours if os.path.isfile(ours) else name
