# go2_vf_bringup

Launch files, Nav2 configuration, RViz view and test environments for running the Unitree Go2 with the
[vectorfield_nav2](https://github.com/h3ct0r/vectorfield_nav2) controller on the
[unitree_firmware_rl](https://github.com/h3ct0r/unitree_firmware_rl) MuJoCo stack.

## Usage

Start the simulation, localization, Nav2 and RViz in an environment:

```bash
ros2 launch go2_vf_bringup sim.launch.py world:=cave
```

Send the environment's reference goal, or any position in the `map` frame:

```bash
ros2 run go2_vf_bringup send_goal.py --world cave
```

```bash
ros2 run go2_vf_bringup send_goal.py 3.0 0.0
```

Drive the robot from the keyboard, with the RL policies or, for body height control, the
normal-mode trot:

```bash
ros2 launch go2_vf_bringup teleop.launch.py controller:=fw_sport
```

Launch arguments are documented in [docs/configuration.md](../../docs/configuration.md).

## Contents

| Path | Description |
|---|---|
| `launch/sim.launch.py` | The whole stack: `fw_rl.launch.py` with the L1 and Mid-360 lidars, `gait_manager`, `lio.launch.py`, Nav2, RViz |
| `launch/teleop.launch.py` | `fw_rl.launch.py` with `fw_rl` or `fw_sport`, in MuJoCo or on the robot, and `keyboard_teleop` in an xterm |
| `go2_vf_bringup/` | Python helpers the launch files share: world and policy lookups |
| `launch/nav2.launch.py` | Merges the overlay onto the firmware's Nav2 parameters, validates the result and starts Nav2 |
| `config/vectorfield_overlay.yaml` | Controller and velocity smoother parameters for the Go2 |
| `config/stairs_overlay.yaml` | For stairs on the terrain map: the controller's footprint check off |
| `rviz/go2_vf.rviz` | RViz view following the robot: model, clouds, costmaps, global plan, vector field |
| `scripts/send_goal.py` | Waits for the robot to walk, sends `NavigateToPose`, reports time and final distance |
| `worlds/make_worlds.py` | Generates the cave, office, warehouse and levels scenes and `worlds/scenarios.json`; `--plot` draws top views |
| `worlds/render_worlds.py` | Renders a 3D view of each environment for the documentation |

## Tests

| Test | Checks |
|---|---|
| `test/test_params.py` | The merged parameters keep the firmware's costmaps and pass the controller's validator |
| `test/test_worlds.py` | The committed scenes match the generator, parse, keep the start clear and the goal in range |
| `test/test_sim_nav.py` | Headless run to a goal on flat ground; registered with `-DGO2_VF_SIM_TESTS=ON` |

See the [repository README](../../README.md) and [docs/](../../docs/) for the architecture and tuning.
