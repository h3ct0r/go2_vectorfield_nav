# Environments

Four environments ship with this repository, generated from code by
[`make_worlds.py`](../src/go2_vf_bringup/worlds/make_worlds.py): static boxes and cylinders,
deterministic, each with a reference route and goal. Start one with `world:=<name>` and send its goal
with `send_goal.py --world <name>`:

```bash
ros2 launch go2_vf_bringup sim.launch.py world:=office
ros2 run go2_vf_bringup send_goal.py --world office
```

The firmware's terrain worlds (`flat`, `blocks`, `hall`, `curbs`, `stairs_low`, ...) remain available
by name, and any MuJoCo scene that includes `go2.xml` can be passed by path:
`world:=/path/to/scene.xml`. {doc}`development` explains how to add an environment.

The clips are recordings of the reference runs, sped up (each says how much in its corner): on the
left the simulation, on the right RViz, with the lidar clouds, the costmaps built from them, the
global plan (red) and the vector field the controller follows (arrows).

## Cave

`world:=cave` · A 26 m winding tunnel, 2.4 to 3.2 m wide, with two chambers, stalagmites, rubble
along the walls and a 2.2 m ceiling. Structure everywhere for the lidar-inertial odometry; the field
contours the rubble.

```{clip} cave
:alt: The Go2 walking 26 m through the cave, in MuJoCo and in RViz
:class: g2-split
```

::::{grid} 1 3 3 3
:gutter: 2
:class-container: g2-gallery

:::{grid-item}
![Oblique render of the cave](img/cave_3d.webp)

3D view (ceiling hidden)
:::

:::{grid-item}
![Top view of the cave with the start, the route and the goal](img/cave_map.png)

Layout and reference route
:::

:::{grid-item}
![RViz during the cave run](img/cave_rviz.webp)

RViz during the run
:::

::::

## Office

`world:=office` · A 2.2 m corridor with four rooms on each side behind 1 m doors, furnished with
desks, chairs, cabinets and plants. The goal is inside the last room on the left, through its door.

```{clip} office
:alt: The Go2 walking down the office corridor and into the last room, in MuJoCo and in RViz
:class: g2-split
```

::::{grid} 1 3 3 3
:gutter: 2
:class-container: g2-gallery

:::{grid-item}
![Oblique render of the office](img/office_3d.webp)

3D view
:::

:::{grid-item}
![Top view of the office with the start, the route and the goal](img/office_map.png)

Layout and reference route
:::

:::{grid-item}
![RViz during the office run](img/office_rviz.webp)

RViz during the run
:::

::::

## Warehouse

`world:=warehouse` · Four rack rows with 2.4 m aisles and one cross aisle, partly blocked by pallets
and crates, with columns and a loading area. The goal is at the far end of the north aisle, past the
pallets.

```{clip} warehouse
:alt: The Go2 walking through the warehouse aisles past the pallets, in MuJoCo and in RViz
:class: g2-split
```

::::{grid} 1 3 3 3
:gutter: 2
:class-container: g2-gallery

:::{grid-item}
![Oblique render of the warehouse](img/warehouse_3d.webp)

3D view
:::

:::{grid-item}
![Top view of the warehouse with the start, the route and the goal](img/warehouse_map.png)

Layout and reference route
:::

:::{grid-item}
![RViz during the warehouse run](img/warehouse_rviz.webp)

RViz during the run
:::

::::

## Levels

`world:=levels` · A hall with terraces at 0.48, 0.96 and 1.44 m, joined by three flights of six 8 cm
steps (30 cm treads, 2 m wide) and a 10° ramp, with railings, columns, crates and benches. The goal is
on the top terrace. It runs on the firmware's terrain map; {doc}`stairs` explains how, and how the
robot comes down.

```{clip} levels_climb
:alt: The Go2 climbing the ramp to the second terrace and the third flight of stairs to the top, in MuJoCo and in RViz
:class: g2-split
```

::::{grid} 1 3 3 3
:gutter: 2
:class-container: g2-gallery

:::{grid-item}
![Oblique render of the levels environment](img/levels_3d.webp)

3D view
:::

:::{grid-item}
![Top view of the levels environment with the start, the route and the goal](img/levels_map.png)

Layout and reference route
:::

:::{grid-item}
![RViz while the robot climbs the stairs](img/levels_rviz.webp)

RViz on the stairs (the terrain map's costmap)
:::

::::
