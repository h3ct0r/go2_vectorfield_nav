# Architecture

This page describes how the pieces fit together: which process does what, how data and commands flow,
how the robot starts up, and how Nav2 turns lidar data into a global path that the vector-field
controller follows.

- [Components](#components)
- [Data flow](#data-flow)
- [Frames, commands and time](#frames-commands-and-time)
- [Start-up sequence](#start-up-sequence)
- [Global planning](#global-planning)
- [From point clouds to costmaps](#from-point-clouds-to-costmaps)
- [Local planning](#local-planning)

## Components

| Component | Source | Role |
|---|---|---|
| `unitree_mujoco` | unitree_firmware_rl (underlay) | Go2 physics at 1 kHz, exchanging state and commands over unitree_sdk2 DDS (domain 1, loopback) |
| `ros2_control_node` and `fw_rl_controller` | unitree_firmware_rl | Hardware interface at 500 Hz and the ONNX walking policy at 50 Hz |
| `odom_tf.py` | unitree_firmware_rl | Publishes `/odom` with a body-frame twist and the `odom → base` transform |
| `mujoco_sensors_node.py` | unitree_firmware_rl | Simulated Unitree L1 (`/lidar/points`, 11 Hz) and Livox Mid-360 (`/mid360/points`, 10 Hz); with `rear_lidar:=true`, a second instance for a rear L1 (`/lidar_rear/points`, 11 Hz) |
| BIEVR-LIO and `lio_map_odom.py` | unitree_firmware_rl | Lidar-inertial odometry on the Mid-360, published as `map → odom` at 20 Hz |
| `gait_manager` | go2_nav_adapter | Stands the robot up, waits for localization, switches to the walking policy, reports readiness |
| Nav2 | fw_bringup `nav2.launch.py` | Costmaps, global planner, behaviour tree, velocity smoother |
| `VectorFieldController` | vectorfield_nav2 | Nav2 `FollowPath` plugin: follows the global path as a vector field |
| Launch, configuration, environments | go2_vf_bringup | Merges the controller overlay into the Nav2 parameters and starts everything |

The robot stack is unchanged from the one that runs on the physical Go2. Nothing in
unitree_firmware_rl depends on the vector-field controller, and nothing in vectorfield_nav2 is
specific to the Go2.

## Data flow

```mermaid
flowchart LR
  subgraph plant["Robot stack (unitree_firmware_rl)"]
    mj["unitree_mujoco<br/>1 kHz"] <-- "rt/lowcmd, rt/lowstate" --> hw["ros2_control_node<br/>hardware_unitree_sdk2"]
    hw --> rl["fw_rl_controller<br/>RL policy, 50 Hz"]
    rl -- "~/odom" --> otf["odom_tf.py"]
    otf -- "/odom, odom → base" --> sens["mujoco_sensors_node.py"]
    sens --> lio["BIEVR-LIO +<br/>lio_map_odom.py"]
  end
  subgraph nav["Nav2"]
    gc["Global costmap<br/>(map)"] --> pl["planner_server<br/>NavFn A*"]
    pl --> bt["bt_navigator"]
    lc["Local costmap<br/>(odom)"] --> cs["controller_server<br/>VectorFieldController"]
    bt --> cs --> vs["velocity_smoother"]
  end
  sens -- "/lidar/points, /mid360/points" --> gc
  sens -- "/lidar/points, /mid360/points" --> lc
  lio -- "map → odom" --> gc
  vs -- "/fw_rl_controller/move" --> rl
  gm["gait_manager"] -- "/fw_rl_controller/event" --> rl
  rl -- "/fw_rl_controller/mode" --> gm
```

## Frames, commands and time

**Frames.** `map → odom → base → robot links`.

- `map` comes from BIEVR-LIO. It starts where the robot stood when localization initialised, facing
  +x. With `lio:=false`, `map` is identical to `odom`.
- `odom` is the controller's odometry. In MuJoCo this is ground truth; on the physical robot it is
  the leg and IMU estimator.
- The global costmap and goals are in `map`; the local costmap and the controller work in `odom`.
- In MuJoCo the ground lies at z = −0.025 m in `odom`, following the firmware's foot-contact convention.

**Commands.** `controller_server → velocity_smoother → /fw_rl_controller/move` as an unstamped
`geometry_msgs/Twist`. This is the controller's "Move" input from the Unitree sport API. It is used
only while a walking policy runs and expires after 1 s without new messages, so no separate gate is
needed between Nav2 and the robot.

**Time.** Everything runs on wall-clock time. `unitree_mujoco` does not publish `/clock`.

**Middleware.** ROS 2 uses Fast DDS on `ROS_DOMAIN_ID=0`. unitree_sdk2 uses its own CycloneDDS on
domain 1 over the loopback interface, loaded only into the processes that need it.

## Start-up sequence

The gait manager orders the start-up so that the lidar-inertial odometry initialises on a motionless
robot. Nav2 starts immediately and waits for its transforms.

```mermaid
sequenceDiagram
  participant GM as gait_manager
  participant RL as fw_rl_controller
  participant LIO as BIEVR-LIO
  participant NAV as Nav2
  RL->>GM: mode = damping
  GM->>RL: event stand_up_down
  RL->>GM: mode = standing
  Note over GM,RL: hold still for 2 s
  RL-->>LIO: wait_standing.py releases the LIO
  LIO->>NAV: map → odom
  GM->>GM: map → base resolves
  GM->>RL: event free_walk
  RL->>GM: mode = free_walk
  GM->>NAV: ~/ready = true (goals accepted)
```

## Global planning

The global path comes from Nav2's NavFn planner, running A* on the global costmap. The relevant
settings are in [`fw_bringup/config/nav2_go2.yaml`](https://github.com/h3ct0r/unitree_firmware_rl/blob/main/fw_bringup/config/nav2_go2.yaml).

- **Search space.** The global costmap is a 60 m × 60 m rolling window at 0.1 m resolution, centred
  on the robot in the `map` frame. Goals beyond about 30 m are outside it and cannot be planned
  directly.
- **Cost.** Each cell's traversal cost is a constant plus its costmap value. Inflation raises the cost
  within 0.55 m of obstacles, so paths keep to the middle of corridors and doorways.
- **Goal tolerance.** If the goal cell is occupied, the planner uses the nearest free cell within 0.5 m.
- **Replanning.** The behaviour tree recomputes the path at 1 Hz from the current pose.
- **No smoothing.** The path is passed to the controller as NavFn produces it, with grid corners.

**Unknown space is planned as free.** The global costmap does not track unknown space
(`track_unknown_space: false`) and the planner may cross it (`allow_unknown: true`). Cells the lidars
have never seen are therefore indistinguishable from open floor, and the first path to a distant goal
is an optimistic straight line through unexplored areas. It bends around walls as the lidars reveal
them and the plan is recomputed.

This makes point-to-point navigation possible without a prior map, with three consequences:

- A route that turns out to be closed is discovered only by walking towards it.
- Any gap wider than about 0.35 m reads as passable until it is seen to be closed.
- A goal inside a closed room plans through the unseen wall, failing only once the wall is observed.

Alternatives are to plan only through observed space (`track_unknown_space: true`,
`allow_unknown: false`), or to provide a prior map through a static costmap layer.

## From point clouds to costmaps

Both costmaps are built from the **raw lidar clouds**. BIEVR-LIO's own map is not used; its only
contribution is the `map → odom` transform that places each scan in the global costmap.

Each cloud topic is an observation source of a Nav2 `VoxelLayer`, configured by
[`fw_bringup/launch/nav2.launch.py`](https://github.com/h3ct0r/unitree_firmware_rl/blob/main/fw_bringup/launch/nav2.launch.py):

1. **Transform.** Each cloud is transformed into the costmap frame at its timestamp: `odom` for the
   local costmap, `map` for the global one.
2. **Height filter.** Points between 0.10 m and 1.5 m above the ground are obstacles. Lower points are
   floor, since the gait steps over about 8 cm; higher points, such as a ceiling, are ignored.
3. **Range filter.** Points closer than 0.6 m to the sensor are discarded, because they are the robot's
   own legs. Points beyond 4 m (local costmap) or 12 m (global costmap) are ignored.
4. **Marking.** Points mark cells in a 3D voxel grid of 5 cm layers. A single marked voxel makes its
   column an obstacle (`mark_threshold: 0`).
5. **Clearing.** A ray traced from the sensor to every point clears the voxels it passes through,
   removing obstacles that have moved and stale marks.
6. **Projection and inflation.** The voxel columns project to a 2D grid, and an inflation layer adds a
   cost gradient within 0.55 m of every obstacle.

A voxel layer marks what rises above the floor, not what is missing from it, so holes and drops are
invisible. The provided environments are flat for this reason. For uneven terrain, `terrain:=true`
replaces the voxel layers with the firmware's terrain map: a 2.5D elevation grid built from the same
clouds that marks steps over 10 cm, slopes over 18°, holes and drops as obstacles.

## Local planning

The `VectorFieldController` replaces Nav2's default controller as the `FollowPath` plugin. Each control
cycle, at 20 Hz, it:

1. Takes a window of the global path about 2 m ahead of the robot.
2. Builds a vector field around that path: far from the path the field points towards it, and close
   to the path it points along it.
3. Converts the field into a body-frame velocity with the holonomic law, since the Go2 can strafe, and
   turns the body towards the path tangent.
4. Checks the local costmap for collisions along the predicted motion. With `obstacle_mode: contour`
   it drives around an obstacle that blocks the path; otherwise it stops and lets Nav2 replan.

The controller's parameters are validated before Nav2 starts. See
[configuration.md](configuration.md#controller-tuning) for the values used on the Go2 and the
[vectorfield_nav2 documentation](https://github.com/h3ct0r/vectorfield_nav2) for the method.
