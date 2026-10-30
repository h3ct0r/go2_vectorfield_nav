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
"""Keyboard teleoperation of the Go2's controllers, free of ROS so it can be tested on its own.

Two controllers, both from unitree_firmware_rl:

- ``fw_rl`` (``fw_rl_controller``, the RL walking policies): events on ``~/event``
  (``stand_up_down`` toggles lying and standing, ``free_walk`` / ``classic_walk`` switch the
  policy, ``recovery``, ``damping``), velocity on ``~/move``. Its policies walk at a fixed body
  height, so the height keys only explain that.
- ``fw_sport`` (``fw_sport_controller``, the normal mode's trot): Sport API calls by name on
  ``~/event`` (``StandUp``, ``StandDown``, ``SwitchGait <n>``, ``BodyHeight <dh>``, ...),
  velocity on ``~/move``. ``BodyHeight`` sets the offset from the nominal 0.32 m, which the
  controller keeps between 0.20 and 0.36 m.

Motion keys are held: each press, and the terminal's key repeat, keeps that velocity for
``key_timeout`` seconds, so the robot stops shortly after the key is released.
"""

from __future__ import annotations

from dataclasses import dataclass, field

CONTROLLERS = ('fw_rl', 'fw_sport')

# key: (vx, vy, wz) direction, scaled by the limits and the speed scale
MOTION = {
    'w': (1.0, 0.0, 0.0),
    's': (-1.0, 0.0, 0.0),
    'a': (0.0, 1.0, 0.0),
    'd': (0.0, -1.0, 0.0),
    'q': (0.0, 0.0, 1.0),
    'e': (0.0, 0.0, -1.0),
}
STOP_KEYS = frozenset(' ')
SPEED_UP, SPEED_DOWN = frozenset('+='), frozenset('-_')
HEIGHT_KEYS = frozenset('iko')

# fw_sport_controller's body height: the nominal and its limits (fsm_data.hpp)
NOMINAL_HEIGHT, MIN_HEIGHT, MAX_HEIGHT = 0.32, 0.20, 0.36

LYING = frozenset({'damping', 'stand_down'})
UP = frozenset({'standing', 'free_walk', 'classic_walk'})


def help_text(controller: str) -> str:
    """Return the key bindings of ``controller``, for the terminal."""
    common = [
        'Hold to move:  w/s forward/back   a/d left/right   q/e turn left/right',
        'space  stop      + / -  speed scale',
        'u  stand up      j  lie down        x  damping (motors soft)',
    ]
    if controller == 'fw_rl':
        specific = [
            '1  free_walk     2  classic_walk    r  recovery',
            'i / k / o  body height: not available (the RL policies walk at a fixed height)',
        ]
    else:
        specific = [
            '1-4  gait (SwitchGait)   b  balance stand   r  recovery stand',
            'i / k  body height up / down     o  nominal height',
        ]
    return '\n'.join(common + specific + ['Ctrl-C  quit (the robot keeps its state)'])


@dataclass
class KeyboardTeleop:
    """Turns key presses into velocity commands and controller events.

    Args:
        controller: ``fw_rl`` or ``fw_sport``.
        max_linear: Forward and backward speed at scale 1 [m/s].
        max_lateral: Sideways speed at scale 1 [m/s].
        max_angular: Turn rate at scale 1 [rad/s].
        scale: Initial speed scale, 0.1 to 1.
        key_timeout: Seconds a motion key keeps its velocity after the last press or repeat.
        height_step: Body height change per key press [m] (``fw_sport``).

    """

    controller: str = 'fw_rl'
    max_linear: float = 0.6
    max_lateral: float = 0.3
    max_angular: float = 1.0
    scale: float = 0.5
    key_timeout: float = 0.7
    height_step: float = 0.02

    mode: str | None = field(default=None, init=False)
    height_offset: float = field(default=0.0, init=False)
    message: str = field(default='', init=False)
    _direction: tuple = field(default=(0.0, 0.0, 0.0), init=False)
    _until: float = field(default=-1.0, init=False)
    _moving: bool = field(default=False, init=False)

    def __post_init__(self):
        if self.controller not in CONTROLLERS:
            raise ValueError(f'controller must be one of {CONTROLLERS}, not {self.controller!r}')
        self.scale = min(max(self.scale, 0.1), 1.0)

    @property
    def height(self) -> float:
        """The commanded body height [m] (``fw_sport``)."""
        return NOMINAL_HEIGHT + self.height_offset

    def key(self, ch: str, now: float) -> list[str]:
        """Handle one key press at time ``now``; return the controller events to send."""
        if len(ch) != 1:
            return []
        ch = ch.lower()
        if ch in MOTION:
            self._direction, self._until = MOTION[ch], now + self.key_timeout
            return []
        if ch in STOP_KEYS:
            self._stop(now)
            self.message = 'stop'
            return []
        if ch in SPEED_UP or ch in SPEED_DOWN:
            step = 0.1 if ch in SPEED_UP else -0.1
            self.scale = round(min(max(self.scale + step, 0.1), 1.0), 2)
            self.message = f'speed scale {self.scale:.1f}'
            return []
        self._stop(now)  # any command key stops the motion first
        events = (self._rl_key if self.controller == 'fw_rl' else self._sport_key)(ch)
        if events:
            self.message = ', '.join(events)
        return events

    def velocity(self, now: float) -> tuple[float, float, float] | None:
        """Return the velocity to publish now, or ``None`` while idle.

        A zero velocity is returned once when the motion ends, so the robot stops at once
        instead of at the controller's command timeout.
        """
        if now < self._until:
            self._moving = True
            dx, dy, dz = self._direction
            s = self.scale
            return (dx * self.max_linear * s, dy * self.max_lateral * s, dz * self.max_angular * s)
        if self._moving:
            self._moving = False
            return (0.0, 0.0, 0.0)
        return None

    def _stop(self, now: float):
        """End the motion; :meth:`velocity` then sends one zero command if it was moving."""
        self._moving = self._moving or now < self._until
        self._until = -1.0

    def _rl_key(self, ch: str) -> list[str]:
        if ch == 'u':
            if self.mode in UP:
                self.message = 'already standing'
                return []
            return ['stand_up_down']
        if ch == 'j':
            if self.mode in LYING:
                self.message = 'already down'
                return []
            return ['stand_up_down']
        if ch in HEIGHT_KEYS:
            self.message = 'body height: not available with fw_rl (fixed-height policies); use controller:=fw_sport'
            return []
        return {'1': ['free_walk'], '2': ['classic_walk'], 'r': ['recovery'], 'x': ['damping']}.get(ch, [])

    def _sport_key(self, ch: str) -> list[str]:
        if ch in ('u', 'j'):
            self.height_offset = 0.0  # the controller resets it on StandUp and StandDown
            return ['StandUp' if ch == 'u' else 'StandDown']
        if ch in HEIGHT_KEYS:
            if ch == 'o':
                self.height_offset = 0.0
            else:
                step = self.height_step if ch == 'i' else -self.height_step
                self.height_offset = min(
                    max(self.height_offset + step, MIN_HEIGHT - NOMINAL_HEIGHT), MAX_HEIGHT - NOMINAL_HEIGHT
                )
            self.height_offset = round(self.height_offset, 3)
            return [f'BodyHeight {self.height_offset:.3f}']
        if ch in ('1', '2', '3', '4'):
            return [f'SwitchGait {ch}']
        return {'b': ['BalanceStand'], 'r': ['RecoveryStand'], 'x': ['Damp']}.get(ch, [])
