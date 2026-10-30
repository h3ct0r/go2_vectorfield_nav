# go2_nav_adapter

What a navigation stack needs from the Go2's RL controller
([`fw_rl_controller`](https://github.com/h3ct0r/unitree_firmware_rl)), and a keyboard teleop for
both of the firmware's walking controllers.

## gait_manager

Stands the robot up, waits for localization, switches to the walking policy and reports
readiness, on the controller's own `/fw_rl_controller/event` and `/fw_rl_controller/mode` topics:

```text
damping -> (stand_up_down) -> standing -> (still for stand_hold) -> map -> base resolves -> (free_walk) -> walking
```

| Topic / service | Type | Meaning |
|---|---|---|
| `~/state` | `std_msgs/String`, latched | `init`, `standing_up`, `standing`, `waiting_localization`, `switching`, `walking`, `recovering`, `held`, `stopped`, `timed_out` |
| `~/ready` | `std_msgs/Bool`, latched | true while the robot walks and may take velocity commands |
| `~/sit` | `std_srvs/Trigger` | lie down and stay down |
| `~/stand` | `std_srvs/Trigger` | resume (after `~/sit`, `stopped` or a timeout) |

| Parameter | Default | Meaning |
|---|---|---|
| `controller` | `/fw_rl_controller` | the controller's namespace |
| `gait` | `free_walk` | `free_walk` or `classic_walk` |
| `wait_for_frame` | `map` | switch to the gait only once this frame resolves to `base_frame`; empty: at once |
| `base_frame` | `base` | |
| `stand_hold` | 2.0 s | still stand before the switch, for a lidar-inertial odometry's initialisation |
| `stand_timeout` | 900 s | give up (`timed_out`) if the robot never stands |
| `resend_period` | 5 s | repeat an unanswered event |
| `stand_after_damping` | false | stand up again after a drop into damping; false: stay `stopped` until `~/stand` |
| `sit_on_shutdown` | true | |

The gait manager never sends `damping` itself. When the controller drops into damping from any
other mode (an operator's emergency stop, a safety trip, a fall it could not recover from), the
gait manager goes to `stopped` and leaves the robot down until `~/stand` is called.
`sim.launch.py` sets `stand_after_damping` so that simulated falls recover on their own.

Velocity commands do not pass through here: Nav2 publishes to `/fw_rl_controller/move`
directly, which the controller consumes only while a walking policy runs and drops after 1 s.
A client that must not send goals before the robot walks waits on `~/ready`.

## keyboard_teleop

Drives `fw_rl_controller` or `fw_sport_controller` from the terminal it runs in, on the controller's
own `~/move` (Twist, 20 Hz while a motion key is held, one zero command at release) and `~/event`
topics. With `fw_sport` it also sets the body height (`BodyHeight <offset>`, 0.20 to 0.36 m).
The key bindings are in the [repository README](../../README.md#keyboard-teleoperation).

```bash
ros2 run go2_nav_adapter keyboard_teleop --ros-args -p controller:=fw_sport
```

| Parameter | Default | Meaning |
|---|---|---|
| `controller` | `fw_rl` | `fw_rl` or `fw_sport` |
| `namespace` | `/<controller>_controller` | the controller's topics |
| `max_linear`, `max_lateral`, `max_angular` | 0.6 m/s, 0.3 m/s, 1.0 rad/s | speeds at scale 1 |
| `scale` | 0.5 | initial speed scale, 0.1 to 1 |
| `key_timeout` | 0.7 s | how long a key press holds its velocity; above the terminal's key repeat delay |
| `height_step` | 0.02 m | body height change per key press |

## Tests

The state machine and the key bindings live in `gait_logic.py` and `teleop_logic.py` without ROS
dependencies, so their tests run with plain `pytest`.

See [docs/architecture.md](../../docs/architecture.md#start-up-sequence) for how the gait manager fits into the start-up.
