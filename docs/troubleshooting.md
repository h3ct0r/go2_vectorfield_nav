# Troubleshooting

| Symptom | Cause | Fix |
|---|---|---|
| `free(): invalid pointer` from `ros2_control_node` or the simulator | unitree_sdk2's bundled CycloneDDS loaded next to ROS's CycloneDDS | Keep `ROS_TRANSPORT=dds` (or `zenoh`) in `.env`; `bridge` selects `rmw_cyclonedds_cpp` and is not supported. Never add `/opt/unitree_robotics/lib` to the global `LD_LIBRARY_PATH` |
| The robot stands but never walks; `gait_manager/state` stays `waiting_localization` | No `map → base` transform: the LIO has not started or has not produced a pose | Check `ros2 run tf2_ros tf2_echo map base`. The LIO starts only after the robot has stood still for 2 s. Use `lio:=false` to rule it out |
| `controller_server` fails at configure with `invalid configuration` | The merged parameters failed the controller's validator | Read the findings printed at launch. Costmap rules are checked against the 5 m local costmap |
| A goal is rejected | Nav2 is not active yet, or the goal is outside the 60 m global costmap | Wait until `gait_manager/ready` is true; split far goals into waypoints |
| Planning fails near walls | The goal cell is inside an obstacle's inflation and no free cell lies within 0.5 m | Place the goal further from walls |
| The robot takes routes through narrow gaps, or walls it has not seen | Unknown space is planned as free | Expected; see [global planning](architecture.md#global-planning) |
| `gait_manager/state` is `stopped` | The controller dropped into damping: an emergency stop, a safety trip, or a fall it could not recover from | Check the robot, then `ros2 service call /gait_manager/stand std_srvs/srv/Trigger` |
| Controller reports `BLOCKED` and Nav2 retries | An obstacle narrows the passage below the footprint plus margin | Usually recovers after a replan. Persistent cases: try `obstacle_mode: none` in an overlay |
| Stale-state warnings, falls on turns, controller overruns | The Docker VM is overloaded | Give Docker Desktop at least 6 CPUs and 8 GB; use `headless:=true` and `rviz:=false` |
| `policies_dir ... has no index.yaml` | The firmware checkout is missing its `policies/` | Import the sources with `vcs import`, or pass `policies_dir:=` |
| `vcs import` asks for a password | The firmware repository is private | Use an SSH key with access; VS Code forwards your agent into the container |
| No window appears on macOS | GUI applications open on the container's desktop | Open <http://localhost:3090/?autoconnect=true> (the port is `NOVNC_PORT` in `.env`) |

## Inspecting a running system

```bash
ros2 topic echo /gait_manager/state
```

```bash
ros2 run tf2_ros tf2_echo map base
```

```bash
ros2 topic hz /lidar/points /mid360/points
```

```bash
ros2 topic echo /fw_rl_controller/mode
```

To lie the robot down and stand it up again:

```bash
ros2 service call /gait_manager/sit std_srvs/srv/Trigger
```

```bash
ros2 service call /gait_manager/stand std_srvs/srv/Trigger
```
