# Stairs and terrain

The levels environment has three terraces, at 0.48, 0.96 and 1.44 m, joined by three flights of six
8 cm steps and a 10° ramp. The walking policy climbs and descends those steps; what it takes is
navigation that lets it.

```{clip} levels_climb
:alt: The Go2 climbing the ramp to the second terrace and the third flight of stairs to the top, in MuJoCo and in RViz
:class: g2-split
```

## The terrain map

The default costmaps mark everything 0.10 to 1.5 m above the ground as an obstacle, so they wall off
every step. The firmware's terrain map (`terrain:=true`) builds a 2.5D elevation grid from the lidar
clouds instead and marks as lethal only what the walking policy cannot cross:

- a step higher than 0.10 m (the policy crosses 8 cm steps, not 12 cm ones);
- a slope steeper than 18° (a 15° ramp passes, a 20° one does not);
- a drop, a narrow gap, and ground never seen close to the robot, where an edge could hide.

Cells where the robot's feet have stood are never lethal. The levels environment keeps within those
numbers, and its test checks that it does
([`test_worlds.py`](../src/go2_vf_bringup/test/test_worlds.py)).

On stairs the terrain map also marks the step edges under the robot's body as lethal, and the
controller's footprint check would then refuse every command. `config/stairs_overlay.yaml` turns that
check off; the vector field still contours the lethal cells of the local costmap.

```bash
ros2 launch go2_vf_bringup sim.launch.py world:=levels terrain:=true rear_lidar:=true \
  extra_params:=$(ros2 pkg prefix go2_vf_bringup)/share/go2_vf_bringup/config/stairs_overlay.yaml
ros2 run go2_vf_bringup send_goal.py --world levels
```

## Walking down backwards

Nav2 takes the robot up the stairs and the ramp. Down the stairs, it is more reliable with the robot
facing up them and walking backwards: in our runs, seven of seven backward descents reached the goal,
while facing forwards the robot once stayed on the top step of a flight
([Validation](validation.md)).

The controller drives the Go2 as an omnidirectional base: the body moves with the field, and the
heading follows a policy of its own (`omni_heading_policy`, by default the path's tangent). Holding
the heading while the robot faces up the stairs makes it walk down backwards:

```bash
ros2 param set /controller_server FollowPath.omni_heading_policy fixed
ros2 run go2_vf_bringup send_goal.py 0.8 0.0      # the foot of the first flight
ros2 param set /controller_server FollowPath.omni_heading_policy path_tangent
```

The robot reaches a terrace facing up the stairs it climbed, so the descent can start right away.
The robot walks down at about 0.14 m/s and stays on the flight's centre line within a few centimetres.

```{clip} levels_backwards
:alt: The Go2 walking down the first flight backwards, facing up the stairs, with the rear lidar's hits on the steps below in orange
:class: g2-split
```

## The rear lidar

Walking backwards, the Go2's own L1 lidar (under its chin) looks up the stairs, and the Mid-360 on its
back is mounted level: its lowest beams point 7° below the horizon. `rear_lidar:=true` adds a second
L1 on the back of the robot, the head L1 mirrored, tilted 15° back from straight down, so that the
steps behind and below the robot are seen.

| | |
|---|---|
| Topic and frame | `/lidar_rear/points`, `lidar_rear` |
| Mount | `rear_lidar_pose`, default `-0.25 0 -0.03 0 2.8782 3.14159` (x y z roll pitch yaw in the trunk frame) |
| Model | Unitree L1: a 360° × 90° hemisphere, about 2 000 points per frame at 11 Hz |
| Used by | The costmaps or the terrain map, with the other two lidars; RViz shows it in orange |

In MuJoCo it is a second instance of the firmware's simulated sensors node, so it needs no change to
the firmware. In our runs the backward descents reached the goal with and without it.

![The Go2 walking down a flight of stairs backwards, with the rear lidar's hits on the steps below in orange](img/levels_backwards.webp)

## Limits

- The terrain map is 2.5D: one height per cell, so no stacked floors (a floor above another).
- Facing forwards, the robot once stayed on the top step of the third flight (the controller found no
  free path ahead); the backward descents did not.
- NavFn sometimes routes through ground that no lidar has seen yet: twice in seven runs it led the
  robot around the hall or off a terrace instead of up the stairs, and the goal timed out.
