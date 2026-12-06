---
hide-toc: true
---

# go2_vectorfield_nav

::::::{grid} 1 1 2 2
:gutter: 4
:class-container: vf-hero

:::::{grid-item}
:class: vf-hero-text

Autonomous navigation for the Unitree Go2 in MuJoCo, on the real robot's control path.

Nav2 plans on costmaps built live from simulated lidars, a vector-field controller follows the plan,
and the Go2 walks on its reinforcement-learning locomotion policy, localized by lidar-inertial
odometry. One command starts all of it; click a goal in RViz and the robot walks there.

::::{div} vf-buttons

```{button-ref} getting_started
:ref-type: doc
:color: primary

Get started
```

```{button-ref} environments
:ref-type: doc
:color: primary
:outline:

Environments
```

```{button-link} https://github.com/h3ct0r/go2_vectorfield_nav
:color: primary
:outline:

{octicon}`mark-github` GitHub
```

::::
:::::

:::::{grid-item}

```{clip} hero
:alt: The Go2 in MuJoCo climbing a flight of stairs under Nav2, in the levels environment
:class: g2-single
```

:::::
::::::

```{clip} cave
:alt: Left, the Go2 walking through the cave in MuJoCo; right, RViz with the global plan, the vector field and the costmaps built from the lidars
:class: g2-split
```

The cave run at 3× speed: the simulation (left) and what Nav2 sees (right): the lidar clouds, the
costmaps built from them, the global plan and the vector field the controller follows.

## What it does

::::{grid} 1 2 3 3
:gutter: 3

:::{grid-item-card} Global and local planning
:class-card: vf-feature

Nav2 plans on costmaps built live from two simulated lidars; the
[vectorfield_nav2](https://h3ct0r.github.io/vectorfield_nav2/) controller follows the plan as a
convergent vector field and contours obstacles the plan did not account for.
:::

:::{grid-item-card} The real robot's control path
:class-card: vf-feature

Velocity commands drive the Go2's RL walking policy through `ros2_control` and unitree_sdk2,
exactly as on hardware. The same nodes run on the robot.
:::

:::{grid-item-card} Lidar-inertial localization
:class-card: vf-feature

BIEVR-LIO on a simulated Livox Mid-360 provides the `map` frame, next to the Go2's own L1 lidar.
:::

:::{grid-item-card} Stairs and ramps
:class-card: vf-feature

On the firmware's terrain map the robot climbs 8 cm stairs and ramps, and walks down stairs
backwards with a second, rear lidar watching the steps below.
:::

:::{grid-item-card} One command
:class-card: vf-feature

A single launch file starts the simulator, controller, sensors, localization, Nav2 and RViz inside
a reproducible ROS 2 Jazzy devcontainer, on Linux or macOS.
:::

:::{grid-item-card} Test environments
:class-card: vf-feature

A cave, an office, a warehouse and a multi-level hall, generated from code, each with a reference
goal and a recorded run.
:::

::::

## Environments

::::{grid} 1 2 2 2
:gutter: 3

:::{grid-item-card} Cave
:link: environments
:link-type: doc
:class-card: vf-example

```{clip} cave
:alt: The Go2 walking through the cave
:class: g2-split
```

**26 m winding tunnel** · two chambers, rubble, a low ceiling

```bash
ros2 launch go2_vf_bringup sim.launch.py world:=cave
```

:::

:::{grid-item-card} Office
:link: environments
:link-type: doc
:class-card: vf-example

```{clip} office
:alt: The Go2 walking down the office corridor and through a door
:class: g2-split
```

**Corridor and rooms** · eight furnished rooms behind 1 m doors

```bash
ros2 launch go2_vf_bringup sim.launch.py world:=office
```

:::

:::{grid-item-card} Warehouse
:link: environments
:link-type: doc
:class-card: vf-example

```{clip} warehouse
:alt: The Go2 walking through the warehouse aisles past pallets
:class: g2-split
```

**Rack aisles** · 2.4 m aisles partly blocked by pallets and crates

```bash
ros2 launch go2_vf_bringup sim.launch.py world:=warehouse
```

:::

:::{grid-item-card} Levels
:link: stairs
:link-type: doc
:class-card: vf-example

```{clip} levels_climb
:alt: The Go2 climbing a ramp and a flight of stairs to the top terrace
:class: g2-split
```

**Terraces, stairs and a ramp** · on the firmware's terrain map

```bash
ros2 launch go2_vf_bringup sim.launch.py world:=levels terrain:=true rear_lidar:=true extra_params:=$(ros2 pkg prefix go2_vf_bringup)/share/go2_vf_bringup/config/stairs_overlay.yaml
```

:::

::::

## How it fits together

```{mermaid}
flowchart TB
    sim["unitree_mujoco<br/>Go2 physics at 1 kHz"] -- "unitree_sdk2 DDS" --> ctrl["fw_rl_controller<br/>RL walking policy, 50 Hz"]
    sim --> sens["Simulated lidars<br/>L1 and Mid-360"]
    sens --> lio["BIEVR-LIO<br/>map → odom"]
    sens --> nav["Nav2<br/>costmaps, NavFn"]
    lio --> nav
    nav --> vf["VectorFieldController<br/>FollowPath"]
    vf -- "velocity commands" --> ctrl
```

The robot stack comes from [unitree_firmware_rl](https://github.com/h3ct0r/unitree_firmware_rl) (a
private repository: its RL policies and firmware are Unitree's), the controller from [vectorfield_nav2](https://github.com/h3ct0r/vectorfield_nav2), and this repository
joins them: the gait manager, the launch files, the Nav2 overlay and the environments.
{doc}`architecture` has the details.

```{toctree}
:hidden:
:caption: Guide

getting_started
environments
stairs
teleop
real_robot
```

```{toctree}
:hidden:
:caption: Reference

architecture
configuration
validation
development
troubleshooting
```

```{toctree}
:hidden:
:caption: Related

vectorfield_nav2 <https://h3ct0r.github.io/vectorfield_nav2/>
GitHub repository <https://github.com/h3ct0r/go2_vectorfield_nav>
```
