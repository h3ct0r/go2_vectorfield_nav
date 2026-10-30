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
"""keyboard_teleop: drive the Go2 from a terminal, and change its body height (fw_sport).

Reads keys from the terminal it runs in (:mod:`teleop_logic` has the bindings) and publishes
to the controller's own topics:

- ``<ns>/move`` (geometry_msgs/Twist): while a motion key is held, at 20 Hz; one zero command
  when it is released, then nothing, so Nav2 can use the same topic when the keys are idle;
- ``<ns>/event`` (std_msgs/String): stand up, lie down, gait, recovery, damping, body height.

It shows the controller's mode from ``<ns>/mode`` (fw_rl) or ``<ns>/status`` (fw_sport).

    ros2 run go2_nav_adapter keyboard_teleop --ros-args -p controller:=fw_rl
    ros2 run go2_nav_adapter keyboard_teleop --ros-args -p controller:=fw_sport
"""

import json
import os
import re
import select
import signal
import sys
import termios
import time
import tty

import rclpy
from geometry_msgs.msg import Twist
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String

from .teleop_logic import CONTROLLERS, KeyboardTeleop, help_text

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
PERIOD = 0.05  # s: key polling and velocity publishing
ESCAPE = re.compile(r'\x1b(\[[0-9;]*[A-Za-z~]?|O[A-Za-z]|.)?')  # arrows, function keys, Alt+key


class KeyboardTeleopNode(Node):
    """The node; see the module docstring."""

    def __init__(self, stdin):
        super().__init__('keyboard_teleop')
        p = self._param
        controller = p('controller', 'fw_rl', f'the controller to drive: {" | ".join(CONTROLLERS)}')
        if controller not in CONTROLLERS:
            raise ValueError(f'controller must be one of {CONTROLLERS}, not {controller!r}')
        ns = p('namespace', f'/{controller}_controller', "the controller's topics (default /<controller>_controller)")
        self._teleop = KeyboardTeleop(
            controller=controller,
            max_linear=p('max_linear', 0.6, 'forward speed at scale 1 [m/s]'),
            max_lateral=p('max_lateral', 0.3, 'sideways speed at scale 1 [m/s]'),
            max_angular=p('max_angular', 1.0, 'turn rate at scale 1 [rad/s]'),
            scale=p('scale', 0.5, 'initial speed scale, 0.1 to 1'),
            key_timeout=p('key_timeout', 0.7, 'seconds a motion key holds its velocity (above the key repeat delay)'),
            height_step=p('height_step', 0.02, 'body height change per key press [m] (fw_sport)'),
        )
        self._stdin = stdin
        self._status = None
        self._move_pub = self.create_publisher(Twist, f'{ns}/move', 10)
        self._event_pub = self.create_publisher(String, f'{ns}/event', 10)
        if controller == 'fw_rl':
            self.create_subscription(String, f'{ns}/mode', self._on_mode, LATCHED)
        else:
            self.create_subscription(String, f'{ns}/status', self._on_sport_status, LATCHED)
        print(help_text(controller), flush=True)
        self.create_timer(PERIOD, self._step)

    def _param(self, name, default, description):
        return self.declare_parameter(name, default, ParameterDescriptor(description=description)).value

    def _on_mode(self, msg):
        self._teleop.mode = msg.data

    def _on_sport_status(self, msg):
        try:
            status = json.loads(msg.data)
        except ValueError:
            return
        self._teleop.mode = str(status.get('state', status.get('mode', '?')))

    def _step(self):
        now = time.monotonic()
        fd = self._stdin.fileno()
        keys = ''
        while select.select([fd], [], [], 0)[0]:
            chunk = os.read(fd, 1024)
            if not chunk:
                break
            keys += chunk.decode(errors='ignore')
        for ch in ESCAPE.sub('', keys):
            for event in self._teleop.key(ch, now):
                self._event_pub.publish(String(data=event))
        velocity = self._teleop.velocity(now)
        if velocity is not None:
            self._publish(*velocity)
        self._show_status()

    def _publish(self, vx, vy, wz):
        msg = Twist()
        msg.linear.x, msg.linear.y, msg.angular.z = vx, vy, wz
        self._move_pub.publish(msg)

    def _show_status(self):
        t = self._teleop
        height = f'   height {t.height:.2f} m' if t.controller == 'fw_sport' else ''
        status = f'[{t.mode or "no controller yet"}]   speed {t.scale:.1f}{height}   {t.message}'
        if status != self._status:
            self._status = status
            print('\r\033[K' + status, end='', flush=True)

    def stop(self):
        """Send a last zero velocity if the robot was being driven."""
        if self._teleop.velocity(float('inf')) is not None:
            self._publish(0.0, 0.0, 0.0)
            time.sleep(0.2)


def _interrupt(_signum, _frame):
    raise KeyboardInterrupt


def main(args=None):
    """Run in the current terminal until Ctrl-C, restoring the terminal at the end."""
    if not sys.stdin.isatty():
        sys.exit(
            'keyboard_teleop reads keys from a terminal: run it with ros2 run in a shell, or '
            'teleop.launch.py with terminal:=xterm'
        )
    settings = termios.tcgetattr(sys.stdin)
    # Ctrl-C ends the spin with the context still valid, so the last zero velocity goes out
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    for signum in (signal.SIGINT, signal.SIGTERM):
        signal.signal(signum, _interrupt)
    node = None
    try:
        tty.setcbreak(sys.stdin)
        node = KeyboardTeleopNode(sys.stdin)
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        sys.stdout.write('\n')
        if node is not None:
            node.stop()
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
