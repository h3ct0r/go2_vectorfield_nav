# go2_nav_adapter

What a navigation stack needs from the Go2's RL controller
([`fw_rl_controller`](https://github.com/h3ct0r/unitree_firmware_rl)) and nothing else.

## gait_manager

Stands the robot up, waits for localization, switches to the walking policy and reports
readiness, on the controller's own `/fw_rl_controller/event` and `/fw_rl_controller/mode` topics:

```text
damping -> (stand_up_down) -> standing -> (still for stand_hold) -> map -> base resolves -> (free_walk) -> walking
```

| Topic / service | Type | Meaning |
|---|---|---|
| `~/state` | `std_msgs/String`, latched | `init`, `standing_up`, `standing`, `waiting_localization`, `switching`, `walking`, `recovering`, `held`, `timed_out` |
| `~/ready` | `std_msgs/Bool`, latched | true while the robot walks and may take velocity commands |
| `~/sit` | `std_srvs/Trigger` | lie down and stay down |
| `~/stand` | `std_srvs/Trigger` | resume (after `~/sit` or a timeout) |

| Parameter | Default | Meaning |
|---|---|---|
| `controller` | `/fw_rl_controller` | the controller's namespace |
| `gait` | `free_walk` | `free_walk` or `classic_walk` |
| `wait_for_frame` | `map` | switch to the gait only once this frame resolves to `base_frame`; empty: at once |
| `base_frame` | `base` | |
| `stand_hold` | 2.0 s | still stand before the switch, for a lidar-inertial odometry's initialisation |
| `stand_timeout` | 900 s | give up (`timed_out`) if the robot never stands |
| `resend_period` | 5 s | repeat an unanswered event |
| `sit_on_shutdown` | true | |

Velocity commands do not pass through here: Nav2 publishes to `/fw_rl_controller/move`
directly, which the controller consumes only while a walking policy runs and drops after 1 s.
A client that must not send goals before the robot walks waits on `~/ready`.

The state machine lives in `gait_logic.py` without ROS dependencies, so its tests run with plain `pytest`.

See [docs/architecture.md](../../docs/architecture.md#start-up-sequence) for how the gait manager fits into the start-up.
