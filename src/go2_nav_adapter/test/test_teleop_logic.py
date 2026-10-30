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
"""The keyboard teleop's bindings for both controllers."""

import pytest
from go2_nav_adapter.teleop_logic import KeyboardTeleop, help_text


def test_held_key_moves_then_stops_once():
    t = KeyboardTeleop(scale=0.5, key_timeout=0.7)
    assert t.velocity(0.0) is None
    assert t.key('w', 0.0) == []
    assert t.velocity(0.1) == pytest.approx((0.3, 0.0, 0.0))
    t.key('w', 0.5)  # key repeat
    assert t.velocity(1.1) == pytest.approx((0.3, 0.0, 0.0))
    # released: one zero command, then idle
    assert t.velocity(1.3) == (0.0, 0.0, 0.0)
    assert t.velocity(1.4) is None


@pytest.mark.parametrize(
    'key, expected',
    [('s', (-0.6, 0, 0)), ('a', (0, 0.3, 0)), ('d', (0, -0.3, 0)), ('q', (0, 0, 1.0)), ('E', (0, 0, -1.0))],
)
def test_motion_keys_at_full_scale(key, expected):
    t = KeyboardTeleop(scale=1.0)
    t.key(key, 0.0)
    assert t.velocity(0.0) == pytest.approx(expected)


def test_space_and_command_keys_stop_at_once():
    t = KeyboardTeleop()
    t.key('w', 0.0)
    t.key(' ', 0.1)
    assert t.velocity(0.2) == (0.0, 0.0, 0.0)
    t.key('w', 1.0)
    assert t.key('x', 1.1) == ['damping']
    assert t.velocity(1.2) == (0.0, 0.0, 0.0)


def test_speed_scale_is_bounded():
    t = KeyboardTeleop(scale=0.9)
    t.key('+', 0.0)
    t.key('+', 0.0)
    assert t.scale == 1.0
    for _ in range(20):
        t.key('-', 0.0)
    assert t.scale == 0.1


def test_rl_stand_keys_follow_the_mode():
    t = KeyboardTeleop(controller='fw_rl')
    t.mode = 'damping'
    assert t.key('u', 0.0) == ['stand_up_down']
    assert t.key('j', 0.0) == []
    t.mode = 'free_walk'
    assert t.key('u', 0.0) == []
    assert t.key('j', 0.0) == ['stand_up_down']
    assert t.key('1', 0.0) == ['free_walk']
    assert t.key('2', 0.0) == ['classic_walk']
    assert t.key('r', 0.0) == ['recovery']


def test_rl_has_no_body_height():
    t = KeyboardTeleop(controller='fw_rl')
    assert t.key('i', 0.0) == []
    assert 'not available' in t.message


def test_sport_body_height_steps_and_clamps():
    t = KeyboardTeleop(controller='fw_sport', height_step=0.02)
    assert t.key('k', 0.0) == ['BodyHeight -0.020']
    assert t.height == pytest.approx(0.30)
    for _ in range(10):
        events = t.key('k', 0.0)
    assert events == ['BodyHeight -0.120']  # 0.20 m, the controller's minimum
    for _ in range(10):
        events = t.key('i', 0.0)
    assert events == ['BodyHeight 0.040']  # 0.36 m, the maximum
    assert t.key('o', 0.0) == ['BodyHeight 0.000']


def test_sport_stand_resets_the_height_and_names_the_calls():
    t = KeyboardTeleop(controller='fw_sport')
    t.key('k', 0.0)
    assert t.key('j', 0.0) == ['StandDown']
    assert t.height_offset == 0.0
    assert t.key('u', 0.0) == ['StandUp']
    assert t.key('3', 0.0) == ['SwitchGait 3']
    assert t.key('b', 0.0) == ['BalanceStand']
    assert t.key('r', 0.0) == ['RecoveryStand']
    assert t.key('x', 0.0) == ['Damp']


def test_unknown_and_multi_character_keys_do_nothing():
    t = KeyboardTeleop()
    assert t.key('z', 0.0) == []
    assert t.key('', 0.0) == []
    assert t.key('[A', 0.0) == []
    assert t.velocity(0.0) is None


def test_help_lists_each_controller():
    assert 'not available' in help_text('fw_rl')
    assert 'SwitchGait' in help_text('fw_sport')
    with pytest.raises(ValueError):
        KeyboardTeleop(controller='fw_advanced')
