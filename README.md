# go2_vectorfield_nav

A Unitree Go2 that navigates with Nav2's global planner and a **vector-field local planner**
([vectorfield_nav2](https://github.com/h3ct0r/vectorfield_nav2)), walking on the reverse-engineered
RL locomotion controller of [unitree_firmware_rl](https://github.com/h3ct0r/unitree_firmware_rl) in
MuJoCo, with lidar-inertial odometry (BIEVR-LIO) for a `map` frame. All of it in one ROS 2 Jazzy
devcontainer, on the pattern of
[ros2_devcontainer_docker_compose](https://github.com/h3ct0r/ros2_devcontainer_docker_compose).

<p align="center">
  <img src="docs/img/blocks.gif" width="720" alt="The Go2 following a Nav2 path through the blocks world with the vector-field controller; RViz shows the field arrows, the costmaps and the plan">
</p>
<p align="center">
  <img src="docs/img/blocks_rviz.png" width="48%" alt="RViz: the vector field around the robot, the local and global costmaps and the global plan">
  <img src="docs/img/blocks_mujoco.png" width="48%" alt="unitree_mujoco: the Go2 in the blocks world">
</p>

```mermaid
flowchart LR
  subgraph plant["unitree_firmware_rl: the same path as the real robot"]
    mj["unitree_mujoco<br/>1 kHz, DDS domain 1"] <-- "rt/lowcmd, rt/lowstate" --> hw["ros2_control_node<br/>hardware_unitree_sdk2"]
    hw --> rl["fw_rl_controller<br/>ONNX FreeWalk, 50 Hz"]
    rl -- "~/odom" --> otf["odom_tf.py<br/>/odom (body twist), odom->base"]
    otf --> sens["mujoco_sensors_node.py<br/>/lidar/points, /mid360/points"]
    sens --> lio["BIEVR-LIO + lio_map_odom.py<br/>map->odom"]
  end
  subgraph nav["Nav2 (fw_bringup/nav2.launch.py controller:=file)"]
    gc["global costmap (map)"] --> pl["planner_server"] --> bt["bt_navigator"]
    lc["local costmap (odom)"] --> cs["controller_server<br/>FollowPath = VectorFieldController"]
    bt --> cs --> vs["velocity_smoother"]
  end
  vs -- "/fw_rl_controller/move" --> rl
  gm["go2_nav_adapter/gait_manager"] -- "/fw_rl_controller/event" --> rl
  rl -- "/fw_rl_controller/mode" --> gm
```

## Quick start

Needs Docker (Desktop on macOS with 6+ CPUs and 8+ GB for the VM, or Engine on Linux), `vcstool`
(`pip install vcstool` or `brew install vcstool`) and SSH access to the two source repositories
(`unitree_firmware_rl` is private).

```bash
git clone git@github.com:h3ct0r/go2_vectorfield_nav.git && cd go2_vectorfield_nav
cp .env.example .env                       # settings; ./dev.sh status shows what they resolve to
vcs import src < go2_vf_nav.repos          # vectorfield_nav2, unitree_firmware_rl
./dev.sh build                             # the image (docker/Dockerfile): 15-60 min the first time
./dev.sh up                                # the container; or "Reopen in Container" in VS Code
./dev.sh shell                             # a shell inside
scripts/post_create.sh                     # once: import, rosdep, colcon build (VS Code runs it for you)
```

## Running

Inside the container (`./dev.sh shell`, VS Code's terminal, or `ssh -p 3032 ubuntu@localhost`), the
workspace is already sourced:

```bash
ros2 launch go2_vf_bringup sim.launch.py world:=blocks
```

starts, in this order: unitree_mujoco with the Go2 and the chosen world, `ros2_control` with the
RL controller, the simulated L1 and Mid-360 lidars, the gait manager, BIEVR-LIO, Nav2 and RViz.
The simulator's window and RViz open on the container's desktop at
http://localhost:3090/?autoconnect=true (the ports are in `.env`; on Linux with host networking
they open on your own display). After 10-20 s the robot stands up, holds still while the LIO
initialises, then starts the walking policy; `gait_manager/state` goes `walking`.

Then give it a goal, with RViz's **Nav2 Goal** tool or from a second shell:

```bash
ros2 run go2_vf_bringup send_goal.py --world blocks        # the scenario's goal (fw_bringup/worlds/scenarios.json)
ros2 run go2_vf_bringup send_goal.py 3 0                   # x y [yaw°] in the map frame
```

`send_goal.py` waits until the robot walks and Nav2 is active, sends `NavigateToPose`, and prints
the result, the time it took and the final distance to the goal.

| `sim.launch.py` argument | Default | What |
|---|---|---|
| `world` | `blocks` | this repo's `cave`, `office`, `warehouse` (see Environments), `fw_bringup/worlds`' `flat`, `blocks`, `hall`, `curbs`, `stairs_low`, ..., or a MuJoCo scene file |
| `lio` | `true` | BIEVR-LIO on the Mid-360, `map -> odom`; `false`: `map` is `odom` |
| `rviz` | `true` | RViz with `rviz/go2_vf.rviz` |
| `headless` | `false` | the simulator without a display (its viewer renders into Xvfb) |
| `gait` | `free_walk` | or `classic_walk` |
| `terrain` | `false` | the firmware's terrain map in the costmaps instead of the voxel layers |
| `extra_params` | | more Nav2 overlay files, applied after `config/vectorfield_overlay.yaml` |

Useful while it runs:

```bash
ros2 topic echo /gait_manager/state            # init, standing_up, standing, waiting_localization, walking, ...
ros2 run tf2_ros tf2_echo map base             # where the LIO thinks the robot is
ros2 topic hz /lidar/points /mid360/points     # ~11 Hz and 10 Hz
ros2 service call /gait_manager/sit std_srvs/srv/Trigger   # lie down (and /gait_manager/stand)
```

Headless, for tests and CI: `sim.launch.py world:=flat headless:=true lio:=false rviz:=false`, then
`send_goal.py 3 0`. The whole thing as a launch test: `test/test_sim_nav.py` (see Development).

## Environments

Three navigation test worlds of this repository, generated by
[`worlds/make_worlds.py`](src/go2_vf_bringup/worlds/make_worlds.py) (static boxes and cylinders on flat
ground, deterministic; `test/test_worlds.py` keeps the committed files in step), next to the
firmware's terrain scenarios. Each has a scenario goal for `send_goal.py --world <name>`.

| | |
|---|---|
| **cave** `world:=cave` — a 2.4-3.2 m tunnel winding for 26 m with two chambers, rough tilted walls with outcrops, a 2.2 m ceiling, stalagmites and rubble along the walls. Structure everywhere for the LIO; the field contours the rubble. | <img src="docs/img/cave_map.png" width="100%"> |
| <img src="docs/img/cave_rviz.png" width="100%"> | **office** `world:=office` — a 2.2 m corridor with four rooms on each side behind 1 m doors, desks, chairs, cabinets and plants; the goal is inside the last room on the left, through its door. |
| <img src="docs/img/office_map.png" width="100%"> | <img src="docs/img/office_rviz.png" width="100%"> |
| **warehouse** `world:=warehouse` — four continuous rack rows with 2.4 m aisles and one cross aisle, pallets and crates half-blocking the aisles, columns and a loading area; the goal is at the far end of the north aisle, past the pallets. | <img src="docs/img/warehouse_map.png" width="100%"> |
| <img src="docs/img/warehouse_rviz.png" width="100%"> | Regenerate after editing the generator: `python3 src/go2_vf_bringup/worlds/make_worlds.py --plot docs/img` (the plots need matplotlib). A world of your own: any MuJoCo scene that includes `go2.xml`, by path: `world:=/path/to/scene.xml`. |

## What runs

| Piece | From | Role |
|---|---|---|
| `unitree_mujoco` | unitree_firmware_rl (underlay) | the Go2 in MuJoCo at 1 kHz, on unitree_sdk2 DDS (domain 1, `lo`) |
| `ros2_control_node` + `fw_rl_controller` | unitree_firmware_rl | the firmware's RL walking policy (ONNX), 500 Hz / 50 Hz |
| `odom_tf.py` | unitree_firmware_rl | `/odom` (body-frame twist) and `odom -> base` from the controller's odometry |
| `mujoco_sensors_node.py` | unitree_firmware_rl | the L1 (`/lidar/points`) and a Mid-360 (`/mid360/points`), ray-cast in a second MuJoCo |
| BIEVR-LIO + `lio_map_odom.py` | unitree_firmware_rl | lidar-inertial odometry on the Mid-360, `map -> odom` at 20 Hz with a degeneracy guard |
| `gait_manager` | **go2_nav_adapter** (here) | stand up, hold still for the LIO, wait for `map`, switch to `free_walk`, report `~/ready` |
| Nav2 | fw_bringup's `nav2.launch.py` | rolling costmaps from the clouds, NavFn, the BT without back-up, the velocity smoother |
| `VectorFieldController` | vectorfield_nav2 | `FollowPath`: the global plan followed by a vector field, obstacle contouring from the local costmap |
| overlay, launch, RViz, goals | **go2_vf_bringup** (here) | `config/vectorfield_overlay.yaml` merged onto `fw_bringup/config/nav2_go2.yaml` |

**Frames:** `map` (LIO) → `odom` (the controller's odometry, ground truth in MuJoCo) → `base` →
links. The global costmap and goals are in `map`, the local costmap and the controller in `odom`.
In MuJoCo the ground lies at z = −0.025 m in `odom` (the foot-contact convention).

**Commands:** controller_server → velocity_smoother → `/fw_rl_controller/move` (`geometry_msgs/Twist`,
the sport API's Move input): consumed only while a walking policy runs, dropped after 1 s, so no
extra gate is needed. Nothing here depends on vectorfield inside the firmware repo, nor on the Go2
inside vectorfield_nav2.

**Time:** wall clock everywhere; unitree_mujoco publishes no `/clock`.

## Status

Headless runs on an Apple Silicon Mac (Docker Desktop, 12 CPUs), FreeWalk, 2026-10-28:

| World | Goal | Result |
|---|---|---|
| flat | 3 m ahead, then back to the origin | reached in 10 s each way; `/odom`'s twist is body-frame (positive `linear.x` walking back at 180°) |
| blocks | the scenario's goal, 12 m through the boxes | reached in 47 s around the blocks, no controller errors |
| hall, with BIEVR-LIO | the scenario's goal, 23 m through the doorway | reached in 165 s after four "failed to make progress" retries; `map` within ~8 cm of the ground-truth odometry |
| cave, with LIO | 26 m along the tunnel and through both chambers | reached in 82 s, no retries; `map` within 1 cm of ground truth |
| office, with LIO | 25 m down the corridor and through the last door | reached in 76-78 s, no retries |
| warehouse, with LIO | 25 m through the middle aisle, the cross aisle and the north aisle | reached in 90 s after four controller retries: the pallets leave 1.4-1.6 m and the field reports "blocked" in the tightest spots (the `contour` vs `none` comparison is a follow-up) |

Not done yet: the real robot (`sim:=real`), the terrain map worlds (stairs, ramps), a comparison of
`obstacle_mode: contour` against `cbf`, and the goal heading (`use_rotate_to_heading`).

## Tuning

`src/go2_vf_bringup/config/vectorfield_overlay.yaml` is the only file to touch for the controller;
`launch/nav2.launch.py` merges it onto the firmware's Nav2 file and runs the controller's validator
(`vf-tune`) on the result before anything starts (`validate:=false` to only print its findings).
More overlays go in `extra_params:=a.yaml b.yaml`. The numbers that matter on this robot:

| Knob | Value | Why |
|---|---|---|
| `motion_model` | `omnidirectional` | the gait strafes (|vy| up to 1 m/s); the holonomic law commands the field directly in the body frame |
| `desired_speed` / `max_linear_vel` | 0.4 / 0.6 m/s | FreeWalk tracks 1 m/s commands at ~0.9 m/s; the blind controller is safer slow |
| `min_approach_speed` | 0.15 m/s | the gait stands still under ~0.1 m/s |
| `use_rotate_to_heading` | false | in-place turns reach ~50 % of the commanded rate; the goal yaw is free (`yaw_goal_tolerance: 3.14`) |
| `obstacle_mode` | `contour` | drive around what the costmap marks; `none` stops and lets Nav2 replan |
| velocity_smoother y axis | ±0.3 m/s | the firmware's 0 would clamp every lateral command |

The firmware's measurements behind these are in `unitree_firmware_rl/docs/firmware_analysis.md`
§6.3 (the policies) and §6.8 (Nav2 runs).

## Development

- **The three repositories together:** `COMPOSE_EXTRA=compose/dev-links.yaml` in `.env` binds
  `../vectorfield_nav2` and `../unitree_firmware_rl` over `src/` (symlinks don't cross a Docker
  Desktop bind mount).
- **Devcontainer files:** `dev.sh`, `compose/*.yaml` (except `dev-links.yaml`) and
  `.devcontainer/initialize.sh` are copied verbatim from upstream by `tools/sync_devcontainer.sh`;
  `compose.yaml`, `.env.example`, `docker/`, `docker-bake.hcl` and `devcontainer.json` are this
  project's. Review `git diff` after a sync.
- **Builds:** `colcon_defaults.yaml` (via `COLCON_DEFAULTS_FILE`) ignores `fw_advanced_controller`
  and `fw_sport_controller` (OCS2) and `vectorfield_system_tests`.
- **Tests:** `colcon test --packages-select go2_nav_adapter go2_vf_bringup`. The headless
  simulation run (`test/test_sim_nav.py`) needs `-DGO2_VF_SIM_TESTS=ON`. `pre-commit install` for
  ruff and shellcheck.
- **CI:** `image.yml` publishes the image to GHCR when `docker/`, the bake file or the `.repos` change;
  `ci.yml` builds and tests the workspace in it per PR, and runs the simulation nightly. Both need a
  deploy key for the private firmware repository (`FIRMWARE_DEPLOY_KEY`).

## Troubleshooting

| Symptom | Cause, fix |
|---|---|
| `free(): invalid pointer` from `ros2_control_node` or the simulator | unitree_sdk2's bundled CycloneDDS loaded next to ROS's. `ROS_TRANSPORT=bridge` is unsupported here; keep `dds` (or `zenoh`). The image never puts `/opt/unitree_robotics/lib` on the global `LD_LIBRARY_PATH`; `fw_rl.launch.py` adds it per process |
| the robot stands but never walks; `gait_manager/state` stays `waiting_localization` | no `map -> base`: the LIO has not started (it waits for a still stand) or `lio:=false` without the static transform. `ros2 run tf2_ros tf2_echo map base` |
| `controller_server` dies at configure with `invalid configuration` | the merged parameters failed the controller's validator; the launch printed the findings. Costmap rules are checked against the 5 m local costmap |
| stale-state trips in the controller's status, falls on turns | the VM is overloaded: give Docker Desktop more CPUs (≥ 6) and memory (≥ 8 GB); `headless:=true`; `rviz:=false` |
| `policies_dir ... has no index.yaml` | the firmware checkout is missing or has no `policies/` (the private repo's); `sim.launch.py policies_dir:=` |
| `vcs import` asks for a password | the firmware repository is private: an SSH key with access, forwarded into the container (VS Code does; `./dev.sh shell` uses the container's own `~/.ssh`) |

## Licensing

Apache-2.0 (see `LICENSE`). The integrated projects keep their own licenses (`NOTICE`). The firmware
repository's `policies/` and `firmware/` directories are Unitree-proprietary: they stay in that
checkout and never enter this repository, its image or its build context (`.dockerignore`).
