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
"""The controller overlay, merged onto fw_bringup's Nav2 file, is what the controller accepts.

Mirrors vectorfield_bringup's overlay tests: the overlay only names real controller parameters,
the velocity smoother covers the controller's limits, and the merged file passes the validator
controller_server runs at configure (vf-tune).
"""

import os
from pathlib import Path

import pytest
import yaml

PACKAGE = Path(__file__).resolve().parents[1]
OVERLAY = PACKAGE / 'config' / 'vectorfield_overlay.yaml'
PLUGIN = 'vectorfield_nav2_controller::VectorFieldController'
ALLOWED_TOP_LEVEL = {'controller_server', 'velocity_smoother'}


@pytest.fixture(scope='module')
def overlay():
    return yaml.safe_load(OVERLAY.read_text(encoding='utf-8'))


@pytest.fixture(scope='module')
def merged():
    params = pytest.importorskip('vectorfield_bringup.params')
    ament = pytest.importorskip('ament_index_python.packages')
    try:
        base = os.path.join(ament.get_package_share_directory('fw_bringup'), 'config', 'nav2_go2.yaml')
    except ament.PackageNotFoundError:
        pytest.skip('fw_bringup is not in the environment')
    return params.merge([str(OVERLAY)], base=base)


def test_overlay_touches_only_the_controller_and_the_smoother(overlay):
    """fw_bringup's nav2.launch.py treats every other top-level key as a costmap."""
    assert set(overlay) <= ALLOWED_TOP_LEVEL
    assert overlay['controller_server']['ros__parameters']['FollowPath']['plugin'] == PLUGIN


def test_follow_path_is_replaced_wholesale(merged):
    """No key of the firmware's Regulated Pure Pursuit leaks into ours."""
    follow_path = merged['controller_server']['ros__parameters']['FollowPath']
    assert follow_path['plugin'] == PLUGIN
    assert 'lookahead_dist' not in follow_path
    assert merged['controller_server']['ros__parameters']['min_y_velocity_threshold'] == 0.001
    # The firmware's costmaps and footprint are kept
    assert merged['local_costmap']['local_costmap']['ros__parameters']['footprint'].startswith('[[0.36')


def test_smoother_covers_the_controller_limits(merged):
    follow_path = merged['controller_server']['ros__parameters']['FollowPath']
    smoother = merged['velocity_smoother']['ros__parameters']
    vx, vy, wz = smoother['max_velocity']
    assert vx >= follow_path['max_linear_vel']
    assert vy >= follow_path['max_lateral_vel']
    assert wz >= follow_path['max_angular_vel']
    assert smoother['min_velocity'][1] <= -follow_path['max_lateral_vel']
    assert smoother['max_accel'][0] >= follow_path['max_linear_accel']
    assert -smoother['max_decel'][0] >= follow_path['max_linear_decel']
    assert follow_path['desired_speed'] <= follow_path['max_linear_vel']


def test_merged_file_passes_the_controller_validator(merged):
    vf = pytest.importorskip('vectorfield')
    config = pytest.importorskip('vectorfield_tools.config')
    loaded = config.config_from_mapping(merged)
    assert loaded.unknown == [], f'not controller parameters: {loaded.unknown}'
    assert loaded.costmap is not None, 'the local costmap size is what the costmap rules check'
    report = vf.validate_config(loaded.config, loaded.costmap)
    assert report.ok, [f'{issue.code}: {issue.message}' for issue in report.errors]
    assert loaded.applied['motion_model'] == 'omnidirectional'
