# go2_vectorfield_nav

Autonomous navigation for the Unitree Go2 in MuJoCo: Nav2 plans the global path, a vector-field
controller follows it, and the robot walks on its reinforcement-learning locomotion policy.

[![ROS 2 Jazzy](https://img.shields.io/badge/ROS%202-Jazzy-22314E?logo=ros&logoColor=white)](https://docs.ros.org/en/jazzy/)
[![Nav2](https://img.shields.io/badge/Nav2-Jazzy-1F6FEB)](https://docs.nav2.org/)
[![MuJoCo](https://img.shields.io/badge/MuJoCo-3.3-0B5394)](https://mujoco.org/)
[![Platform](https://img.shields.io/badge/platform-macOS%20%7C%20Linux-6E7781)](#requirements)
[![License](https://img.shields.io/badge/license-Apache--2.0-2DA44E)](LICENSE)
[![Docs](https://img.shields.io/badge/docs-website-1F5FBF)](https://h3ct0r.github.io/go2_vectorfield_nav/)

<p align="center">
  <img src="docs/img/demo.webp" width="720" alt="RViz view of the Go2 walking through the cave environment: the global plan in red, the vector field as arrows around the robot, and the costmaps built from the lidars">
  <br>
  <sub>The Go2 crossing the cave environment (3× speed). Red: global plan. Arrows: the vector field. Colours: costmaps from the simulated lidars.</sub>
</p>

## Overview

- **Global and local planning.** Nav2 plans on costmaps built live from two simulated lidars; the
  [vectorfield_nav2](https://github.com/h3ct0r/vectorfield_nav2) controller follows the plan as a
  convergent vector field and contours obstacles the plan did not account for.
- **The real robot's control path.** Velocity commands drive the Go2's RL walking policy through
  `ros2_control` and unitree_sdk2, exactly as on hardware
  ([unitree_firmware_rl](https://github.com/h3ct0r/unitree_firmware_rl)).
- **Lidar-inertial localization.** BIEVR-LIO on a simulated Livox Mid-360 provides the `map` frame.
- **One command.** A single launch file starts the simulator, controller, sensors, localization,
  Nav2 and RViz inside a reproducible ROS 2 Jazzy devcontainer.
- **Test environments.** A cave, an office, a warehouse and a multi-level hall with stairs and a
  ramp, generated from code, each with a reference goal.

## Contents

- [Requirements](#requirements)
- [Quick start](#quick-start)
- [Usage](#usage)
- [Keyboard teleoperation](#keyboard-teleoperation)
- [Running on the real Go2](#running-on-the-real-go2)
- [Environments](#environments)
- [Architecture](#architecture)
- [Validation](#validation)
- [Documentation](#documentation)
- [Roadmap](#roadmap)
- [License](#license)

<!-- site:getting-started -->

## Requirements

- Docker: Docker Desktop on macOS (at least 6 CPUs and 8 GB assigned) or Docker Engine on Linux.
- [vcstool](https://github.com/dirk-thomas/vcstool), to import the source repositories.
- SSH access to [unitree_firmware_rl](https://github.com/h3ct0r/unitree_firmware_rl), which is private.
- About 15 GB of disk for the image and build volumes, and 15 to 60 minutes for the first image build.

## Quick start

Clone the repository, import the sources and build the image:

```bash
git clone git@github.com:h3ct0r/go2_vectorfield_nav.git
cd go2_vectorfield_nav
cp .env.example .env
vcs import src < go2_vf_nav.repos
./dev.sh build
```

Then open the workspace in one of two ways.

**VS Code.** Open the folder and choose **Reopen in Container**. The container builds the workspace on
first start.

**Command line.** Start the container, open a shell in it, and build the workspace once:

```bash
./dev.sh up
```

```bash
./dev.sh shell
```

```bash
scripts/post_create.sh
```

## Usage

Launch an environment from a shell inside the container:

```bash
ros2 launch go2_vf_bringup sim.launch.py world:=cave
```

The simulator and RViz open on the container's desktop at
<http://localhost:3090/?autoconnect=true> on macOS, or on your own display on Linux. The robot stands
up, holds still while the localization initialises, and starts walking after 10 to 30 seconds.

**Send a goal from RViz.** Select **Nav2 Goal** in the toolbar, then click and drag on the map. For
several goals in sequence, use **Waypoint / Nav Through Poses Mode** in the Navigation 2 panel.

**Send a goal from the command line.** The script waits until the robot is walking, sends the goal
and reports the outcome:

```bash
ros2 run go2_vf_bringup send_goal.py --world cave
```

```bash
ros2 run go2_vf_bringup send_goal.py 3.0 0.0
```

The most used launch arguments:

| Argument | Default | Description |
|---|---|---|
| `world` | `blocks` | `cave`, `office`, `warehouse`, `levels`, a firmware world such as `flat` or `hall`, or a MuJoCo scene path |
| `lio` | `true` | Localize with BIEVR-LIO; `false` uses odometry as the map frame |
| `rviz` | `true` | Start RViz with the project's view |
| `headless` | `false` | Run the simulator without a window |
| `gait` | `free_walk` | Walking policy: `free_walk` or `classic_walk` |

All arguments, the Nav2 overlay and tuning guidance are in [docs/configuration.md](docs/configuration.md).

<!-- site:getting-started-end -->

## Keyboard teleoperation

<!-- site:teleop -->

`teleop.launch.py` starts the robot, without navigation, and a keyboard teleop in its own terminal
window. It drives either of the firmware's controllers:

| Controller | Walking | Body height |
|---|---|---|
| `fw_rl` (default) | The RL walking policies, the same as navigation uses | Fixed: the policies were trained at one height |
| `fw_sport` | The port of the robot's normal-mode trot | 0.20 to 0.36 m, nominal 0.32 m, in 2 cm steps |

Walk with the RL policies in MuJoCo:

```bash
ros2 launch go2_vf_bringup teleop.launch.py
```

Trot with body height control, for example to crouch under an obstacle:

```bash
ros2 launch go2_vf_bringup teleop.launch.py controller:=fw_sport world:=office
```

On the real robot, after the setup steps of [Running on the real Go2](#running-on-the-real-go2):

```bash
ros2 launch go2_vf_bringup teleop.launch.py sim:=real network_interface:=eth0 controller:=fw_sport
```

The keys are read in the window titled **Go2 keyboard teleop**, which needs focus. To run the teleop in
a shell of your own instead, add `terminal:=none` to the launch and run:

```bash
ros2 run go2_nav_adapter keyboard_teleop --ros-args -p controller:=fw_sport
```

| Keys | `fw_rl` | `fw_sport` |
|---|---|---|
| `w` `s` / `a` `d` / `q` `e` (hold) | Forward and back, left and right, turn | Same |
| `space` | Stop | Stop |
| `+` `-` | Speed scale, 0.1 to 1 (starts at 0.5) | Same |
| `u` / `j` | Stand up / lie down | `StandUp` / `StandDown` |
| `1` `2` | `free_walk` / `classic_walk` | Gaits 1 and 2 (`SwitchGait`); also `3` `4` |
| `i` `k` `o` | Not available | Body height up, down, back to nominal |
| `b` | | `BalanceStand` |
| `r` | `recovery` | `RecoveryStand` |
| `x` | Damping: the motors go soft | `Damp` |

With `fw_rl`, press `u`, wait until the status line shows `standing`, then `1` to walk. `fw_sport`
stands up by itself. Motion keys move the robot while held, and it stops 0.7 s after the key is
released. The teleop publishes on the same topic as Nav2, so do not drive while a goal is running.

<!-- site:teleop-end -->

## Running on the real Go2

<!-- site:real-robot -->

> [!WARNING]
> The real-robot path has been rehearsed in MuJoCo but not yet run on hardware. Take it one step at a
> time, in an open area, with the robot in a harness or on the ground and someone ready to stop it.

The same nodes run on the robot. Only the controller's launch changes: `sim:=real` drives the motors
through unitree_sdk2 on the robot's network, and the robot's L1 lidar takes the place of the simulated
ones. This tutorial uses the L1 alone, as on a stock Go2.

You need:

- A Go2 EDU, or another unit that allows low-level control.
- A Linux computer (x86_64 or arm64) on the robot's Ethernet, with this workspace built as in
  [Quick start](#quick-start). On Linux the container uses host networking, so it sees the robot's DDS
  traffic. Docker Desktop on macOS cannot reach the robot.

### 1. Rehearse in MuJoCo

Run steps 4 to 8 once without the robot, adding `real_rehearsal:=true world:=hall` to the controller's
launch in step 4. The rehearsal runs the real robot's launch path against the simulator, with the
lidars published the way the robot's drivers publish them, on their topics, frames and clocks.

### 2. Connect to the robot

Give the computer's Ethernet interface an address on the robot's network, then check that the robot
answers. Replace `eth0` with your interface's name, here and in step 4.

```bash
sudo ip addr add 192.168.123.99/24 dev eth0
```

```bash
ping -c 3 192.168.123.161
```

Inside the container, keep `ROS_DOMAIN_ID=0` and `ROS_TRANSPORT=dds` in `.env` (the defaults), so ROS
sees the robot's topics. The L1's cloud should be listed:

```bash
ros2 topic list | grep utlidar
```

### 3. Release the sport mode

Release the robot's own locomotion through the Unitree app or unitree_sdk2's
`MotionSwitcherClient::ReleaseMode`. Otherwise the robot's firmware and this controller fight over
the motors.

### 4. Start the controller

With the robot lying on the ground or hanging in its harness:

```bash
ros2 launch fw_bringup fw_rl.launch.py sim:=real controller:=fw_rl network_interface:=eth0 sensors:=true sport_api:=false policies_dir:=src/unitree_firmware_rl/policies
```

The controller starts in damping: the motors are soft and the robot does not move.

### 5. Run the staged bring-up test

Before any navigation, the firmware's bring-up test checks the robot's sensors, legs, stand-up,
standing still, a slow walk and a turn on the spot. It asks before each stage and ends with the robot
lying down:

```bash
ros2 run fw_bringup bringup_test.py --controller fw_rl
```

Go on only if every stage passes.

### 6. Start localization, navigation and RViz

Each in its own shell inside the container (`./dev.sh shell`):

```bash
ros2 launch fw_bringup lio.launch.py sim:=real controller:=fw_rl lidar:=lidar
```

```bash
ros2 launch go2_vf_bringup nav2.launch.py clouds:=/lidar/points
```

```bash
rviz2 -d $(ros2 pkg prefix go2_vf_bringup)/share/go2_vf_bringup/rviz/go2_vf.rviz
```

Then, with the area around the robot clear, start the gait manager. It stands the robot up, holds it
still while the localization initializes, and switches on the walking policy:

```bash
ros2 run go2_nav_adapter gait_manager
```

### 7. Check the sensors and the localization

Do these checks before sending a goal:

1. In RViz, with the fixed frame `base`, the floor in `/lidar/points` is level and about 0.3 m below
   the robot. A tilt or an offset means the L1's mount differs from the robot description.
2. Drive the robot around with the [keyboard teleop](#keyboard-teleoperation) (motion keys only:
   the gait manager handles standing and walking) and watch `map → base`: no jumps, and close to
   zero back at the start.

   ```bash
   ros2 run go2_nav_adapter keyboard_teleop --ros-args -p controller:=fw_rl
   ```

3. The local costmap shows the walls and furniture around the robot, and nothing underneath it.

### 8. Send a first goal

Start with a goal 2 to 3 m away in open space. Goals are in the `map` frame, which begins where the
robot stood up, with x pointing forward. Use **Nav2 Goal** in RViz, or:

```bash
ros2 run go2_vf_bringup send_goal.py 2.0 0.0
```

### Stopping

- **Normal stop:** press Ctrl-C in the gait manager's shell. The robot lies down.
- **Emergency:** drop the controller to damping. The motors go soft and the robot sinks to the
  ground:

  ```bash
  ros2 topic pub --once /fw_rl_controller/event std_msgs/msg/String "{data: damping}"
  ```

  The gait manager reports `stopped` and leaves the robot down. Once it is safe, stand it up again:

  ```bash
  ros2 service call /gait_manager/stand std_srvs/srv/Trigger
  ```

The firmware's notes on the real robot, covering lidar frames, clocks, compute on the robot's Orin
and the rehearsal results, are in unitree_firmware_rl's `docs/firmware_analysis.md`, sections 6.2
and 6.8.

<!-- site:real-robot-end -->

## Environments

Four environments ship with this repository, generated by
[`make_worlds.py`](src/go2_vf_bringup/worlds/make_worlds.py). The firmware's terrain worlds remain
available, and any MuJoCo scene that includes `go2.xml` can be passed by path.

<table>
  <thead>
    <tr>
      <th width="33%">3D view</th>
      <th width="33%">Layout and reference route</th>
      <th width="33%">Navigation run</th>
    </tr>
  </thead>
  <tbody>
    <tr>
      <td colspan="3"><b>Cave</b> (<code>world:=cave</code>). A 26 m winding tunnel, 2.4 to 3.2 m wide, with two chambers, stalagmites, rubble and a 2.2 m ceiling.</td>
    </tr>
    <tr>
      <td><img src="docs/img/cave_3d.webp" width="100%" alt="Oblique render of the cave environment"></td>
      <td><img src="docs/img/cave_map.png" width="100%" alt="Top view of the cave with the start, waypoints and goal"></td>
      <td><img src="docs/img/cave_rviz.webp" width="100%" alt="RViz during the cave run"></td>
    </tr>
    <tr>
      <td colspan="3"><b>Office</b> (<code>world:=office</code>). A 2.2 m corridor with eight furnished rooms behind 1 m doors; the goal is inside the last room.</td>
    </tr>
    <tr>
      <td><img src="docs/img/office_3d.webp" width="100%" alt="Oblique render of the office environment"></td>
      <td><img src="docs/img/office_map.png" width="100%" alt="Top view of the office with the start, waypoints and goal"></td>
      <td><img src="docs/img/office_rviz.webp" width="100%" alt="RViz during the office run"></td>
    </tr>
    <tr>
      <td colspan="3"><b>Warehouse</b> (<code>world:=warehouse</code>). Rack rows with 2.4 m aisles and one cross aisle, partly blocked by pallets and crates.</td>
    </tr>
    <tr>
      <td><img src="docs/img/warehouse_3d.webp" width="100%" alt="Oblique render of the warehouse environment"></td>
      <td><img src="docs/img/warehouse_map.png" width="100%" alt="Top view of the warehouse with the start, waypoints and goal"></td>
      <td><img src="docs/img/warehouse_rviz.webp" width="100%" alt="RViz during the warehouse run"></td>
    </tr>
    <tr>
      <td colspan="3"><b>Levels</b> (<code>world:=levels</code>). A hall with terraces at 0.48, 0.96 and 1.44 m, joined by three flights of six 8 cm steps and a 10° ramp, with railings; the goal is on the top terrace. Run it on the firmware's terrain map, see <a href="#stairs">Stairs</a>.</td>
    </tr>
    <tr>
      <td><img src="docs/img/levels_3d.webp" width="100%" alt="Oblique render of the levels environment: three terraces, three flights of stairs and a ramp"></td>
      <td><img src="docs/img/levels_map.png" width="100%" alt="Top view of the levels environment with the start, waypoints and goal"></td>
      <td><img src="docs/img/levels_backwards.webp" width="100%" alt="The Go2 walking down a flight of stairs backwards under Nav2, with the rear lidar's hits on the steps below drawn in orange"></td>
    </tr>
  </tbody>
</table>

### Stairs

The levels environment needs the firmware's terrain map, which marks steps and slopes the walking policy
cannot take, and an overlay that turns off the controller's footprint check (on stairs the terrain map
marks the step edges under the body as lethal, and the check would refuse every command):

```bash
ros2 launch go2_vf_bringup sim.launch.py world:=levels terrain:=true rear_lidar:=true \
  extra_params:=$(ros2 pkg prefix go2_vf_bringup)/share/go2_vf_bringup/config/stairs_overlay.yaml
```

Nav2 climbs the stairs and the ramp. To come down a flight, walk down backwards: with the robot
facing up the stairs, hold its heading, send the goal below, and restore the heading policy after:

```bash
ros2 param set /controller_server FollowPath.omni_heading_policy fixed
ros2 run go2_vf_bringup send_goal.py 0.8 0.0
ros2 param set /controller_server FollowPath.omni_heading_policy path_tangent
```

`rear_lidar:=true` adds a second L1 on the robot's back, looking down at the steps behind it
(`/lidar_rear/points`, orange in RViz).

## Architecture

The simulator and controller stack is the same one that runs on the physical Go2. This repository adds
the gait manager, the Nav2 configuration for the vector-field controller, the launch files and the
environments.

```mermaid
flowchart LR
  subgraph robot["Robot stack (unitree_firmware_rl)"]
    sim["unitree_mujoco"] <--> ctrl["ros2_control +<br/>RL walking policy"]
    ctrl --> sens["Simulated lidars"]
    sens --> lio["BIEVR-LIO"]
  end
  subgraph nav["Navigation (Nav2)"]
    planner["Global planner"] --> vf["Vector-field controller"]
  end
  sens -- "point clouds" --> nav
  lio -- "map → odom" --> nav
  vf -- "velocity" --> ctrl
  gm["Gait manager"] -- "stand / walk" --> ctrl
```

Components, frames, the start-up sequence, global planning and costmap construction are described in
[docs/architecture.md](docs/architecture.md).

## Validation

<!-- site:validation -->

Each environment's reference goal, reached with localization enabled, in a headless run on an
Apple Silicon Mac (Docker Desktop, 12 CPUs) on 2026-10-28:

| Environment | Route | Time to goal | Notes |
|---|---|---|---|
| Cave | 26 m through both chambers | 79–82 s | No retries; localization within 1 cm of ground truth |
| Office | 25 m along the corridor and through a door | 76–78 s | No retries |
| Warehouse | 25 m through three aisles | 88–90 s | Up to four controller retries where pallets narrow the aisle to 1.5 m |
| Hall (firmware world) | 23 m through a doorway | 165 s | Four progress retries; localization within 8 cm |

The final distance to the goal, measured on the odometry, was 0.19–0.26 m in every run. Nav2's goal
checker accepts 0.25 m, measured in the `map` frame.

The levels environment, with localization and the terrain map, in Docker on a Linux desktop with the
viewer and RViz open, on 2026-12-06:

| Route | Result |
|---|---|
| Up the first flight to the first terrace | Reached in 29–35 s (3 runs) |
| Up the ramp to the second terrace, then the third flight to the top | 7 runs: the second terrace in 47–106 s in 6, the top in 43–69 s in 5. Misses: twice NavFn routed through unseen ground and the goal timed out, once the robot stopped on the top step |
| Down the first or the third flight backwards, heading held | Reached in 23–28 s, 7 of 7 (5 with the rear lidar, 2 without) |
| Down the third flight facing forwards | 2 of 3 (14 and 29 s); once the robot did not move off the top step (without the rear lidar) |

<!-- site:validation-end -->

## Documentation

The documentation site, with clips of every environment and the stairs:
<https://h3ct0r.github.io/go2_vectorfield_nav/>. The same pages, in `docs/`:

| Document | Contents |
|---|---|
| [Environments](docs/environments.md) | The four environments, with a clip of each reference run |
| [Stairs and terrain](docs/stairs.md) | The levels environment, the terrain map, walking down stairs backwards, the rear lidar |
| [Architecture](docs/architecture.md) | Components, data flow, frames, start-up sequence, global planning, costmaps |
| [Configuration](docs/configuration.md) | Launch arguments, the Nav2 overlay, controller tuning, gait manager parameters |
| [Development](docs/development.md) | Repository layout, devcontainer, multi-repository workflow, tests, CI, new environments |
| [Troubleshooting](docs/troubleshooting.md) | Common failures and their fixes |
| [go2_nav_adapter](src/go2_nav_adapter/README.md) | Gait manager node reference |
| [go2_vf_bringup](src/go2_vf_bringup/README.md) | Launch, configuration and environment package reference |

## Roadmap

- A first run on the physical Go2, following [the tutorial](#running-on-the-real-go2).
- Stairs facing forwards, and global routes that avoid unseen ground, in the levels environment.
- Comparison of the controller's obstacle modes (`contour`, `none`, `cbf`).
- Goal heading control and global path smoothing.

## Related projects

- [vectorfield_nav2](https://github.com/h3ct0r/vectorfield_nav2): the vector-field Nav2 controller.
- [unitree_firmware_rl](https://github.com/h3ct0r/unitree_firmware_rl): Go2 simulation, RL controller, sensors and localization.
- [ros2_devcontainer_docker_compose](https://github.com/h3ct0r/ros2_devcontainer_docker_compose): the devcontainer this setup is based on.

## License

Apache-2.0, see [LICENSE](LICENSE). Integrated projects keep their own licenses, listed in
[NOTICE](NOTICE). The firmware repository's `policies/` and `firmware/` directories are proprietary
to Unitree and are never copied into this repository or its image.
