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
"""The gait manager's state machine against fw_rl_controller's mode sequence."""

import pytest
from go2_nav_adapter.gait_logic import GaitStateMachine


def run(machine, steps):
    """Feed (mode, now, localized) steps; return the events sent, in order."""
    sent = []
    for mode, now, localized in steps:
        sent += machine.step(mode, now, localized)
    return sent


def test_nominal_sequence_waits_for_the_frame_and_the_still_stand():
    m = GaitStateMachine(gait='free_walk', stand_hold=2.0)
    assert run(m, [(None, 0.0, False)]) == []
    assert m.state == 'init'
    assert run(m, [('damping', 1.0, False)]) == ['stand_up_down']
    assert m.state == 'standing_up'
    assert run(m, [('stand_up', 2.0, False), ('standing', 3.0, False), ('standing', 4.0, False)]) == []
    assert m.state == 'standing'
    # held still 2 s, but the map frame is not there yet
    assert run(m, [('standing', 5.5, False), ('standing', 7.0, False)]) == []
    assert m.state == 'waiting_localization'
    assert run(m, [('standing', 8.0, True)]) == ['free_walk']
    assert m.state == 'switching'
    assert not m.ready
    assert run(m, [('free_walk', 8.1, True)]) == []
    assert m.state == 'walking'
    assert m.ready


def test_no_localizer_switches_right_after_the_hold():
    m = GaitStateMachine(gait='classic_walk', stand_hold=1.0)
    assert run(m, [('damping', 0.0, True), ('standing', 1.0, True)]) == ['stand_up_down']
    assert run(m, [('standing', 2.0, True)]) == ['classic_walk']


def test_already_walking_at_start_is_ready_at_once():
    m = GaitStateMachine()
    assert run(m, [('free_walk', 0.0, False)]) == []
    assert m.ready


def test_unanswered_events_are_resent_then_time_out():
    m = GaitStateMachine(stand_timeout=12.0, resend_period=5.0)
    assert run(m, [('damping', 0.0, True)]) == ['stand_up_down']
    assert run(m, [('damping', 3.0, True)]) == []
    assert run(m, [('damping', 5.0, True)]) == ['stand_up_down']
    assert run(m, [('damping', 10.0, True)]) == ['stand_up_down']
    assert run(m, [('damping', 13.0, True)]) == []
    assert m.state == 'timed_out'
    # stays there until told to stand again
    assert run(m, [('damping', 20.0, True)]) == []
    m.stand(21.0)
    assert run(m, [('damping', 22.0, True)]) == ['stand_up_down']


def test_fall_recovery_back_to_the_gait_needs_no_event():
    m = GaitStateMachine(stand_hold=0.0)
    run(m, [('free_walk', 0.0, True)])
    assert run(m, [('auto_recovery', 1.0, True)]) == []
    assert m.state == 'recovering'
    assert not m.ready
    assert run(m, [('free_walk', 3.0, True)]) == []
    assert m.ready


def test_drop_into_damping_stops_until_stand():
    m = GaitStateMachine(stand_hold=0.0)
    run(m, [('free_walk', 0.0, True)])
    # an operator's emergency stop (or a safety trip) while walking: stay down
    assert run(m, [('damping', 1.0, True), ('damping', 10.0, True), ('damping', 60.0, True)]) == []
    assert m.state == 'stopped'
    assert not m.ready
    m.stand(61.0)
    assert run(m, [('damping', 62.0, True)]) == ['stand_up_down']
    assert run(m, [('standing', 63.0, True), ('standing', 63.1, True)]) == ['free_walk']


@pytest.mark.parametrize('before', ['standing', 'stand_up', 'auto_recovery', 'stand_down'])
def test_any_drop_into_damping_stops(before):
    m = GaitStateMachine(stand_hold=10.0)
    assert run(m, [('damping', 0.0, False), (before, 1.0, False), ('damping', 2.0, False)]) == ['stand_up_down']
    assert m.state == 'stopped'
    assert run(m, [('damping', 30.0, False)]) == []


def test_stand_after_damping_stands_up_again():
    m = GaitStateMachine(stand_hold=0.0, stand_after_damping=True)
    run(m, [('free_walk', 0.0, True)])
    assert run(m, [('auto_recovery', 1.0, True), ('damping', 2.0, True)]) == ['stand_up_down']
    assert m.state == 'standing_up'
    assert run(m, [('standing', 3.0, True)]) == []
    assert run(m, [('standing', 3.1, True)]) == ['free_walk']


def test_sit_holds_until_stand():
    m = GaitStateMachine(stand_hold=0.0)
    run(m, [('free_walk', 0.0, True)])
    assert m.sit(1.0) == ['stand_up_down']
    assert m.state == 'held'
    assert run(m, [('stand_down', 2.0, True), ('damping', 3.0, True), ('damping', 9.0, True)]) == []
    assert not m.ready
    m.stand(10.0)
    assert run(m, [('damping', 11.0, True)]) == ['stand_up_down']


def test_switch_resent_while_the_controller_stays_standing():
    m = GaitStateMachine(stand_hold=0.0, resend_period=2.0)
    assert run(m, [('standing', 0.0, True), ('standing', 0.1, True)]) == ['free_walk']
    assert run(m, [('standing', 1.0, True)]) == []
    assert run(m, [('standing', 2.2, True)]) == ['free_walk']


def test_unknown_gait_is_rejected():
    with pytest.raises(ValueError):
        GaitStateMachine(gait='hand_stand')
