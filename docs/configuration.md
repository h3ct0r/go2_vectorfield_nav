# Configuration

- [Simulation launch arguments](#simulation-launch-arguments)
- [Navigation launch arguments](#navigation-launch-arguments)
- [Teleop launch arguments](#teleop-launch-arguments)
- [The Nav2 parameter overlay](#the-nav2-parameter-overlay)
- [Controller tuning](#controller-tuning)
- [Gait manager](#gait-manager)
- [Container settings](#container-settings)

## Simulation launch arguments

`ros2 launch go2_vf_bringup sim.launch.py` starts the whole stack. Its arguments:

| Argument | Default | Description |
|---|---|---|
| `world` | `blocks` | Environment: `cave`, `office`, `warehouse`, `levels`; a firmware world (`flat`, `blocks`, `hall`, `curbs`, `stairs_low`, ...); or the path to a MuJoCo scene that includes `go2.xml` |
| `lio` | `true` | Run BIEVR-LIO on the Mid-360 and publish `map → odom`. With `false`, a static identity transform makes `map` equal to `odom` |
| `nav` | `true` | Start Nav2 through `nav2.launch.py` |
| `rviz` | `true` | Start RViz with `rviz/go2_vf.rviz` |
| `headless` | `false` | Run `unitree_mujoco` without a window; its viewer renders into a virtual screen |
| `gait` | `free_walk` | Walking policy: `free_walk` or `classic_walk` |
| `terrain` | `false` | Use the firmware's terrain map in the costmaps instead of the voxel layers |
| `extra_params` | | Additional Nav2 overlay files, space separated, applied after the project's overlay |
| `policies_dir` | `src/unitree_firmware_rl/policies` | Directory of the RL policies |
| `mid360_pose` | `-0.14 0 0.11 0 0 0` | Mid-360 mount in the trunk frame: x y z roll pitch yaw |
| `rear_lidar` | `false` | Add a second L1 on the back, looking down behind the robot (`/lidar_rear/points`, frame `lidar_rear`); its cloud joins the costmaps or the terrain map |
| `rear_lidar_pose` | `-0.25 0 -0.03 0 2.8782 3.14159` | Rear L1 mount in the trunk frame: the head L1 mirrored, tilted 15° back from straight down |
| `domain` | `1` | unitree_sdk2 DDS domain, kept apart from `ROS_DOMAIN_ID` |

## Navigation launch arguments

`launch/nav2.launch.py` is included by `sim.launch.py` and can also run on its own, next to a robot
stack started separately:

| Argument | Default | Description |
|---|---|---|
| `base_params` | fw_bringup's `nav2_go2.yaml` | Nav2 parameter file the overlay is merged onto |
| `overlay` | `config/vectorfield_overlay.yaml` | Controller overlay |
| `extra_params` | | Additional overlay files, applied last |
| `validate` | `true` | Abort the launch if the merged parameters fail the controller's validator; `false` only prints the findings |
| `global_frame` | `map` | Frame of the global costmap and goals: `map` or `odom` |
| `clouds` | `/lidar/points /mid360/points` | Point cloud topics used by the costmaps |
| `terrain` | `false` | Terrain map instead of voxel layers |
| `recoveries` | `no_backup` | Behaviour tree: `no_backup`, `wait_only` or `all` |
| `cmd_vel_out` | `/fw_rl_controller/move` | Output topic of the velocity smoother |
| `yaw_rate_loop` | `false` | Insert the firmware's yaw-rate integral between the smoother and the robot |
| `use_sim_time` | `false` | Simulated time; `unitree_mujoco` publishes no `/clock` |

## Teleop launch arguments

`ros2 launch go2_vf_bringup teleop.launch.py` starts the robot without navigation and the keyboard
teleop (keys in the [README](../README.md#keyboard-teleoperation)):

| Argument | Default | Description |
|---|---|---|
| `controller` | `fw_rl` | `fw_rl`: the RL walking policies, fixed body height. `fw_sport`: the normal-mode trot, with body height |
| `sim` | `mujoco` | `mujoco` or `real` |
| `world` | `flat` | MuJoCo: an environment as in `sim.launch.py` |
| `headless` | `false` | MuJoCo: run the simulator without a window |
| `network_interface` | `eth0` | `real`: the computer's interface on the robot's network |
| `terminal` | `xterm` | `xterm` opens the teleop in its own window; `none` leaves it to `ros2 run go2_nav_adapter keyboard_teleop` |
| `rviz` | `false` | Start RViz with the project's view |
| `policies_dir` | `src/unitree_firmware_rl/policies` | `fw_rl`: directory of the RL policies |

## The Nav2 parameter overlay

The Nav2 configuration is assembled at launch from two files, so that each project owns only what it
should:

1. **Base:** [`nav2_go2.yaml`](https://github.com/h3ct0r/unitree_firmware_rl/blob/main/fw_bringup/config/nav2_go2.yaml)
   from unitree_firmware_rl. It holds the robot-specific settings: footprint (0.72 m × 0.34 m),
   costmaps, planner, behaviour tree and timeouts.
2. **Overlay:** [`vectorfield_overlay.yaml`](../src/go2_vf_bringup/config/vectorfield_overlay.yaml)
   from this repository. It contains only the `controller_server` and `velocity_smoother` sections.

`nav2.launch.py` deep-merges the overlay onto the base with `vectorfield_bringup.params.merge`. The
`FollowPath` block is replaced as a whole, so no parameter of the firmware's default controller leaks
in. The merged file is then checked by the controller's validator, the same check `vf-tune` runs, before
any Nav2 node starts.

To change controller parameters without editing the overlay, pass your own file:

```bash
ros2 launch go2_vf_bringup sim.launch.py world:=office extra_params:=$HOME/my_tuning.yaml
```

An overlay file uses the regular Nav2 parameter layout and may contain only the `controller_server`
and `velocity_smoother` sections.

## Controller tuning

The values in the overlay follow the Go2's measured behaviour, documented in
`unitree_firmware_rl/docs/firmware_analysis.md` (sections 6.3 and 6.8):

| Parameter | Value | Reason |
|---|---|---|
| `motion_model` | `omnidirectional` | The walking policy strafes at up to 1 m/s, so the holonomic tracking law applies the field directly in the body frame |
| `omni_heading_policy` | `path_tangent` | The body faces along the path, keeping the forward-facing L1 lidar useful |
| `desired_speed` | 0.4 m/s | Speed along the path |
| `max_linear_vel` | 0.6 m/s | The policy tracks 1 m/s commands at about 0.9 m/s; a margin keeps the blind controller safe |
| `max_lateral_vel` | 0.3 m/s | Lateral speed limit |
| `max_angular_vel` | 1.0 rad/s | In-place turns reach about half the commanded rate |
| `min_approach_speed` | 0.15 m/s | The gait stops stepping below about 0.1 m/s |
| `use_rotate_to_heading` | `false` | The goal heading is free (`yaw_goal_tolerance: 3.14`) |
| `obstacle_mode` | `contour` | Drive around obstacles that block the path; `none` stops and lets Nav2 replan |
| `xy_goal_tolerance` | 0.25 m | Goal checker position tolerance |
| `min_y_velocity_threshold` | 0.001 m/s | Nav2's default of 0.5 m/s would hide every measured lateral velocity from the controller |
| Velocity smoother limits | x ±0.6 m/s, y ±0.3 m/s, θ ±1.0 rad/s | At least the controller's limits on every axis; the firmware's lateral limit of 0 would clamp all strafing |

## Gait manager

`gait_manager` (package `go2_nav_adapter`) is configured through ROS parameters. The full reference is
in the [package README](../src/go2_nav_adapter/README.md).

| Parameter | Default | Description |
|---|---|---|
| `gait` | `free_walk` | Walking policy to switch to |
| `wait_for_frame` | `map` | Switch to walking only once this frame resolves to `base_frame`; empty to switch immediately |
| `stand_hold` | 2.0 s | Time the robot stays still before switching, for the LIO to initialise |
| `stand_timeout` | 900 s | Give up if the robot never reaches `standing` |
| `stand_after_damping` | `false` | Stand up again when the controller drops into damping; `false` stays `stopped` until `~/stand`. `sim.launch.py` sets it to `true` |
| `sit_on_shutdown` | `true` | Lie the robot down when the node stops (Ctrl-C, SIGINT or SIGTERM) |

## Container settings

Container settings live in `.env`, created from [`.env.example`](../.env.example). The ones most
often changed:

| Setting | Default | Description |
|---|---|---|
| `NOVNC_PORT` | 3090 | Browser desktop port on macOS (bridge networking) |
| `ROS_DOMAIN_ID` | 0 | ROS 2 domain; unitree_sdk2 uses domain 1 separately |
| `ROS_TRANSPORT` | `dds` | `dds` or `zenoh`. `bridge` is not supported, see [troubleshooting](troubleshooting.md) |
| `COMPOSE_EXTRA` | | Extra compose overlays, for example `compose/dev-links.yaml` (see [development](development.md#working-on-the-source-repositories)) |

Run `./dev.sh status` to see what each setting resolves to on your machine.
