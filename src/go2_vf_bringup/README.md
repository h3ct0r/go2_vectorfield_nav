# go2_vf_bringup

The Unitree Go2 navigating with Nav2's global planner and the vector-field controller
([`vectorfield_nav2_controller`](https://github.com/h3ct0r/vectorfield_nav2)) as the local planner,
on [`unitree_firmware_rl`](https://github.com/h3ct0r/unitree_firmware_rl)'s MuJoCo stack.

```
ros2 launch go2_vf_bringup sim.launch.py world:=cave          # sim + gait manager + LIO + Nav2 + RViz
ros2 run go2_vf_bringup send_goal.py --world cave             # the scenario's goal, or: send_goal.py 3 0
```

| File | What |
|---|---|
| `config/vectorfield_overlay.yaml` | the controller and velocity-smoother overlay merged onto `fw_bringup/config/nav2_go2.yaml` |
| `launch/nav2.launch.py` | merge + validate (vf-tune) + `fw_bringup/launch/nav2.launch.py controller:=file` |
| `launch/sim.launch.py` | `fw_rl.launch.py` (MuJoCo, L1 + Mid-360), `gait_manager`, `lio.launch.py`, Nav2, RViz |
| `rviz/go2_vf.rviz` | fixed frame `map`: robot, clouds, costmaps, `/plan`, `/FollowPath/*` |
| `worlds/make_worlds.py` | generates `worlds/mujoco/{cave,office,warehouse}.xml` and `worlds/scenarios.json`; `--plot DIR` draws top views |
| `scripts/send_goal.py` | waits for `gait_manager/ready`, sends `NavigateToPose`, reports time and final distance; `--world` takes this package's scenarios and the firmware's |
| `test/test_params.py` | the merged parameters pass the controller's validator |
| `test/test_worlds.py` | the committed worlds match the generator, parse, and keep a clear start and a reachable goal |
| `test/test_sim_nav.py` | headless flat-ground run to a goal (`-DGO2_VF_SIM_TESTS=ON`) |

See the repository README for the architecture, the frames and the tuning notes.
