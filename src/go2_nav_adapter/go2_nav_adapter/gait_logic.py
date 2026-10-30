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
"""The gait manager's state machine, free of ROS so it can be tested on its own.

fw_rl_controller reports its mode on ``~/mode`` (``damping``, ``stand_up``, ``standing``,
``stand_down``, ``recovery``, ``free_walk``, ``classic_walk``, ``auto_recovery``, ``hand_stand``,
the flips) and takes events on ``~/event`` (``stand_up_down`` toggles between lying down and
standing; ``free_walk`` / ``classic_walk`` switch to a walking policy from ``standing``;
``damping`` drops to damping). It starts in ``damping`` after launch.

:meth:`GaitStateMachine.step` takes the latest mode, the time and whether the navigation
frame is available, and returns the events to send. The sequence it drives:

``damping`` --stand_up_down--> ``standing`` --(held still for ``stand_hold``)--> wait for the
frame --gait--> walking. The still stand before the gait switch is for a lidar-inertial
odometry, which takes its IMU biases from a motionless robot; the walking policy may step in
place at zero command.

The gait manager never sends ``damping`` itself, so a drop into ``damping`` from any other mode
came from elsewhere: an operator's emergency stop, a safety trip of the controller, or a fall
that ``auto_recovery`` could not recover. It is latched as ``stopped``, and the robot stays down
until :meth:`GaitStateMachine.stand`; with ``stand_after_damping`` it stands up again instead
(simulation). Readiness (``ready``) holds only while the robot walks.
"""

from __future__ import annotations

from dataclasses import dataclass, field

WALKING = frozenset({'free_walk', 'classic_walk'})
RECOVERING = frozenset({'recovery', 'auto_recovery'})
GAITS = ('free_walk', 'classic_walk')

STAND_EVENT = 'stand_up_down'


@dataclass
class GaitStateMachine:
    """Decides the events to send from the controller's mode (see the module docstring).

    Args:
        gait: The walking policy to switch to, one of :data:`GAITS`.
        stand_hold: Seconds the robot must have stood still before the gait switch.
        stand_timeout: Seconds without reaching ``standing`` before giving up (``timed_out``).
        resend_period: Seconds before an unanswered event is sent again.
        stand_after_damping: Stand up again after a drop into ``damping`` instead of stopping.

    """

    gait: str = 'free_walk'
    stand_hold: float = 2.0
    stand_timeout: float = 900.0
    resend_period: float = 5.0
    stand_after_damping: bool = False

    state: str = field(default='init', init=False)
    mode: str | None = field(default=None, init=False)
    _since: float = field(default=0.0, init=False)
    _sent_at: float = field(default=-1e9, init=False)
    _started: float | None = field(default=None, init=False)

    def __post_init__(self):
        if self.gait not in GAITS:
            raise ValueError(f'gait must be one of {GAITS}, not {self.gait!r}')

    @property
    def ready(self) -> bool:
        """Whether the robot walks and may take velocity commands."""
        return self.state == 'walking'

    def _enter(self, state: str, now: float):
        self.state = state
        self._since = now

    def _send(self, event: str, now: float) -> list[str]:
        self._sent_at = now
        return [event]

    def _stand_up(self, now: float) -> list[str]:
        self._enter('standing_up', now)
        if self._started is None:
            self._started = now
        return self._send(STAND_EVENT, now)

    def step(self, mode: str | None, now: float, localized: bool) -> list[str]:
        """Advance with the controller's latest mode; return the events to send (often none).

        Args:
            mode: The controller's current mode, or ``None`` before the first report.
            now: Monotonic time in seconds.
            localized: Whether the navigation frame can be resolved (``True`` when not needed).

        """
        previous, self.mode = self.mode, mode
        if mode is None or self.state in ('held', 'timed_out', 'stopped'):
            return []
        if self.state == 'init':
            if mode in WALKING:
                self._enter('walking', now)
            elif mode == 'standing':
                self._enter('standing', now)
            elif mode == 'damping':
                return self._stand_up(now)
            else:  # stand_up, stand_down, recovery...: let it finish
                self._enter('standing_up', now)
                self._started = now
            return []

        # Modes that end any state the same way
        if mode in WALKING:
            if self.state != 'walking':
                self._enter('walking', now)
            return []
        if mode in RECOVERING:
            if self.state != 'recovering':
                self._enter('recovering', now)
            return []
        if mode == 'damping':
            if previous not in (None, 'damping'):  # dropped by someone else
                if self.stand_after_damping:
                    return self._stand_up(now)
                self._enter('stopped', now)
                return []
            if self.state == 'standing_up':
                if self._started is not None and now - self._started > self.stand_timeout:
                    self._enter('timed_out', now)
                    return []
                if now - self._sent_at >= self.resend_period:
                    return self._send(STAND_EVENT, now)
                return []
            return self._stand_up(now)
        if mode in ('stand_up', 'stand_down', 'hand_stand') or mode.endswith('_flip'):
            if self.state not in ('standing_up',):
                self._enter('standing_up', now)
                self._started = now
            return []

        # mode == 'standing'
        if self.state in ('standing_up', 'walking', 'recovering'):
            self._enter('standing', now)
            return []
        if self.state == 'standing':
            if now - self._since >= self.stand_hold:
                self._enter('waiting_localization', now)
                return self._switch_if_localized(now, localized)
            return []
        if self.state == 'waiting_localization':
            return self._switch_if_localized(now, localized)
        if self.state == 'switching':
            if now - self._sent_at >= self.resend_period:
                return self._send(self.gait, now)
            return []
        return []

    def _switch_if_localized(self, now: float, localized: bool) -> list[str]:
        if not localized:
            return []
        self._enter('switching', now)
        return self._send(self.gait, now)

    def sit(self, now: float) -> list[str]:
        """Lie down and stay down until :meth:`stand`; return the events to send."""
        self._enter('held', now)
        if self.mode in WALKING or self.mode in ('standing', 'stand_up'):
            return self._send(STAND_EVENT, now)
        return []

    def stand(self, now: float) -> list[str]:
        """Resume after :meth:`sit`, a stop or a timeout; the next :meth:`step` starts over."""
        self._enter('init', now)
        self._started = None
        return []
