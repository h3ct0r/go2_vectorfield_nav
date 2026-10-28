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
"""gait_manager: stands the Go2 up, waits for localization, switches to the walking policy.

Drives fw_rl_controller through its ``<controller>/event`` topic from what it reports on
``<controller>/mode`` (:mod:`gait_logic` has the state machine), and publishes:

- ``~/state`` (std_msgs/String, latched): init, standing_up, standing, waiting_localization,
  switching, walking, recovering, held, timed_out;
- ``~/ready`` (std_msgs/Bool, latched): true while the robot walks and may take velocity
  commands. Goal clients wait for it (go2_vf_bringup's send_goal.py does).

Services ``~/sit`` (lie down and stay down) and ``~/stand`` (resume), both std_srvs/Trigger.

    ros2 run go2_nav_adapter gait_manager --ros-args -p gait:=free_walk -p wait_for_frame:=map
"""

import threading

import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener

from .gait_logic import GAITS, GaitStateMachine

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class GaitManager(Node):
    """The node; see the module docstring."""

    def __init__(self):
        super().__init__('gait_manager')
        p = self._param
        controller = p('controller', '/fw_rl_controller', 'namespace of the controller (its event and mode topics)')
        gait = p('gait', 'free_walk', f'the walking policy to switch to: {" | ".join(GAITS)}')
        self._base_frame = p('base_frame', 'base', 'the robot frame wait_for_frame must resolve to')
        self._wait_for_frame = p(
            'wait_for_frame',
            'map',
            'switch to the gait only once this frame -> base_frame resolves (the localizer runs); empty: at once',
        )
        self._sit_on_shutdown = p('sit_on_shutdown', True, 'lie down when this node stops')
        self._machine = GaitStateMachine(
            gait=gait,
            stand_hold=p('stand_hold', 2.0, 'seconds standing still before the gait switch (a LIO initialises then)'),
            stand_timeout=p('stand_timeout', 900.0, 'seconds to reach standing before giving up'),
            resend_period=p('resend_period', 5.0, 'seconds before an unanswered event is sent again'),
        )
        self._mode = None
        self._lock = threading.Lock()
        self._last_state = None
        self._last_ready = None

        self._event_pub = self.create_publisher(String, f'{controller}/event', 10)
        self._state_pub = self.create_publisher(String, '~/state', LATCHED)
        self._ready_pub = self.create_publisher(Bool, '~/ready', LATCHED)
        self.create_subscription(String, f'{controller}/mode', self._on_mode, LATCHED)
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self) if self._wait_for_frame else None
        self.create_service(Trigger, '~/sit', self._on_sit)
        self.create_service(Trigger, '~/stand', self._on_stand)
        self.create_timer(0.1, self._step)
        self._publish_status()

    def _param(self, name, default, description):
        return self.declare_parameter(name, default, ParameterDescriptor(description=description)).value

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_mode(self, msg):
        with self._lock:
            if msg.data != self._mode:
                self.get_logger().info(f'controller mode: {msg.data}')
            self._mode = msg.data

    def _localized(self):
        if not self._wait_for_frame:
            return True
        return self._tf_buffer.can_transform(self._wait_for_frame, self._base_frame, Time())

    def _step(self):
        with self._lock:
            events = self._machine.step(self._mode, self._now(), self._localized())
        self._send(events)
        self._publish_status()

    def _send(self, events):
        for event in events:
            self.get_logger().info(f'event: {event}')
            self._event_pub.publish(String(data=event))

    def _publish_status(self):
        state, ready = self._machine.state, self._machine.ready
        if state != self._last_state:
            self._state_pub.publish(String(data=state))
            log = self.get_logger().error if state == 'timed_out' else self.get_logger().info
            log(f'state: {state}')
            self._last_state = state
        if ready != self._last_ready:
            self._ready_pub.publish(Bool(data=ready))
            self._last_ready = ready

    def _on_sit(self, _request, response):
        with self._lock:
            events = self._machine.sit(self._now())
        self._send(events)
        self._publish_status()
        response.success, response.message = True, 'held down until ~/stand'
        return response

    def _on_stand(self, _request, response):
        with self._lock:
            self._machine.stand(self._now())
        self._publish_status()
        response.success, response.message = True, 'standing up'
        return response

    def sit_down(self):
        """Lie down (used at shutdown); a best effort, the publisher may not flush."""
        if self._sit_on_shutdown:
            with self._lock:
                events = self._machine.sit(self._now())
            self._send(events)


def main(args=None):
    """Run the node until shutdown, lying the robot down at the end."""
    rclpy.init(args=args)
    node = GaitManager()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.sit_down()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
