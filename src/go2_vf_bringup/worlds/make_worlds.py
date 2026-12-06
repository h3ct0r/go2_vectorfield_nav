#!/usr/bin/env python3
# Copyright 2026 Héctor Azpúrua
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""Generate the navigation test environments for unitree_mujoco.

    python3 src/go2_vf_bringup/worlds/make_worlds.py
        -> worlds/mujoco/<name>.xml and worlds/scenarios.json next to this file

Environments for the whole stack (lidars, LIO, costmaps, planner, vector field): a winding cave
with chambers and rubble, an office with rooms off a corridor, and a warehouse with rack aisles and
pallets, on flat ground so the blind walking controller never meets a step; and split levels joined
by 8 cm stairs and a 10 degree ramp, for the terrain map (terrain:=true). The robot starts
at the origin facing +x; every scenario's waypoints end at its goal, 20-28 m away (the global
costmap's rolling window reaches 30 m). The files follow fw_bringup/worlds (unitree_firmware_rl):
static boxes and cylinders, `sim.launch.py world:=<name>` finds them here before the firmware's.

The geometry is deterministic (seeded), so the committed files match the generator
(test/test_worlds.py checks it).
"""

from __future__ import annotations

import json
import math
import os
import random
from dataclasses import dataclass, field

HERE = os.path.dirname(os.path.abspath(__file__))
FRICTION = 1.0

COLORS = {
    'rock': (0.42, 0.38, 0.34),
    'rock_dark': (0.30, 0.27, 0.25),
    'rubble': (0.50, 0.46, 0.40),
    'wall': (0.82, 0.80, 0.76),
    'partition': (0.70, 0.72, 0.75),
    'desk': (0.62, 0.45, 0.28),
    'chair': (0.25, 0.28, 0.35),
    'cabinet': (0.45, 0.47, 0.50),
    'plant': (0.25, 0.50, 0.28),
    'rack': (0.85, 0.45, 0.15),
    'pallet': (0.60, 0.48, 0.30),
    'column': (0.55, 0.55, 0.58),
    'stairs': (0.68, 0.66, 0.62),
    'terrace': (0.60, 0.62, 0.58),
    'ramp': (0.62, 0.58, 0.52),
    'railing': (0.35, 0.40, 0.48),
    'crate': (0.55, 0.40, 0.25),
}


@dataclass
class Geom:
    """A static box (full extents) or cylinder (radius, height) at pos with yaw (and roll, pitch)."""

    kind: str
    size: tuple
    pos: tuple
    rpy: tuple = (0.0, 0.0, 0.0)
    color: tuple = COLORS['wall']
    group: int = 0  # MuJoCo geom group: 3 and up are hidden in the viewer, still seen by the lidars


@dataclass
class Scenario:
    name: str
    title: str
    description: str
    waypoints: list
    geoms: list = field(default_factory=list)
    camera: tuple = (10.0, 0.0, 12.0, -90.0, -55.0)  # viewer: centre x, y, extent, azimuth, elevation
    features: dict = field(default_factory=dict)


def box(size, pos, yaw=0.0, color=COLORS['wall'], roll=0.0, pitch=0.0):
    return Geom('box', tuple(size), tuple(pos), (roll, pitch, yaw), color)


def wall(x0, y0, x1, y1, height=2.5, thick=0.15, color=COLORS['wall']):
    """A wall from (x0, y0) to (x1, y1) standing on the ground."""
    length = math.hypot(x1 - x0, y1 - y0)
    yaw = math.atan2(y1 - y0, x1 - x0)
    return box((length + thick, thick, height), (0.5 * (x0 + x1), 0.5 * (y0 + y1), 0.5 * height), yaw, color)


def cylinder(radius, height, pos, color):
    return Geom('cylinder', (radius, height), (pos[0], pos[1], pos[2] + 0.5 * height), (0.0, 0.0, 0.0), color)


def wall_with_gap(x0, x1, y, gap_centre, gap_width, **kw):
    """A wall along x at y with a door gap."""
    return [wall(x0, y, gap_centre - 0.5 * gap_width, y, **kw), wall(gap_centre + 0.5 * gap_width, y, x1, y, **kw)]


def footprint_distance(g, px=0.0, py=0.0):
    """Distance from (px, py) to a geom's footprint on the ground (0 inside it)."""
    if g.kind == 'cylinder':
        return max(0.0, math.hypot(px - g.pos[0], py - g.pos[1]) - g.size[0])
    c, s = math.cos(g.rpy[2]), math.sin(g.rpy[2])
    dx, dy = px - g.pos[0], py - g.pos[1]
    lx, ly = c * dx + s * dy, -s * dx + c * dy  # into the box frame
    return math.hypot(max(0.0, abs(lx) - 0.5 * g.size[0]), max(0.0, abs(ly) - 0.5 * g.size[1]))


def clear_start(geoms, radius=1.0):
    """Drop what stands within radius of the origin below 1.5 m: the robot stands up there."""
    return [
        g
        for g in geoms
        if footprint_distance(g) > radius or g.pos[2] - 0.5 * (g.size[2] if g.kind == 'box' else g.size[1]) > 1.5
    ]


def room_walls(x0, y0, x1, y1, doors=(), height=2.5, thick=0.15, color=COLORS['wall']):
    """The four walls of a rectangle, with door gaps: (side, along, width), side in n, s, e, w."""
    gaps = {'n': [], 's': [], 'e': [], 'w': []}
    for side, along, width in doors:
        gaps[side].append((along - 0.5 * width, along + 0.5 * width))
    out = []

    def run(side, a0, a1, make):
        segments = [(a0, a1)]
        for g0, g1 in sorted(gaps[side]):
            new = []
            for s0, s1 in segments:
                if g1 <= s0 or g0 >= s1:
                    new.append((s0, s1))
                    continue
                if g0 > s0:
                    new.append((s0, g0))
                if g1 < s1:
                    new.append((g1, s1))
            segments = new
        out.extend(make(s0, s1) for s0, s1 in segments)

    run('s', x0, x1, lambda a, b: wall(a, y0, b, y0, height, thick, color))
    run('n', x0, x1, lambda a, b: wall(a, y1, b, y1, height, thick, color))
    run('w', y0, y1, lambda a, b: wall(x0, a, x0, b, height, thick, color))
    run('e', y0, y1, lambda a, b: wall(x1, a, x1, b, height, thick, color))
    return out


# --- cave -----------------------------------------------------------------------------------


def cave(rng):
    """A winding tunnel with two chambers, rough walls, a low ceiling, rubble and stalagmites."""
    # centreline: a random walk of 2 m segments that keeps a general +x heading and fits in 26 m
    points, heading, x, y = [(-2.0, 0.0)], 0.0, -2.0, 0.0
    while x < 24.0:
        # wander, but pull the heading back to +x and the line back towards y = 0
        heading += rng.uniform(-0.55, 0.55) - 0.45 * heading - 0.12 * y
        heading = max(-1.0, min(1.0, heading))
        x, y = x + 2.0 * math.cos(heading), y + 2.0 * math.sin(heading)
        points.append((x, y))
    n = len(points)
    chambers = [n // 3, 2 * n // 3]

    def width_at(i):
        if i <= 1:  # the cave mouth, where the robot stands up
            return 3.6
        if any(abs(i - c) <= 1 for c in chambers):
            return 5.5
        return 2.4 + 0.8 * math.sin(0.7 * i) + rng.uniform(-0.1, 0.1)

    widths = [width_at(i) for i in range(n)]
    # the walls: the centreline offset to each side at every vertex (along the bisector, so the
    # width holds through the bends), joined wall by wall: no gaps for the planner to find
    sides = {1: [], -1: []}
    for i, (px, py) in enumerate(points):
        a0 = math.atan2(points[i][1] - points[i - 1][1], points[i][0] - points[i - 1][0]) if i > 0 else None
        a1 = math.atan2(points[i + 1][1] - py, points[i + 1][0] - px) if i < n - 1 else None
        if a0 is None:
            yaw, stretch = a1, 1.0
        elif a1 is None:
            yaw, stretch = a0, 1.0
        else:
            d = math.atan2(math.sin(a1 - a0), math.cos(a1 - a0))
            yaw, stretch = a0 + 0.5 * d, 1.0 / max(math.cos(0.5 * d), 0.5)
        nx, ny = -math.sin(yaw), math.cos(yaw)
        for side in (1, -1):
            r = 0.5 * widths[i] * stretch
            sides[side].append((px + side * r * nx, py + side * r * ny))
    geoms = []
    thick = 0.9
    for side in (1, -1):
        line = sides[side]
        for (x0, y0), (x1, y1) in zip(line, line[1:], strict=False):
            # push the slab outward by half its thickness so its inner face is the offset line
            yaw = math.atan2(y1 - y0, x1 - x0)
            ox, oy = -math.sin(yaw) * side * 0.5 * thick, math.cos(yaw) * side * 0.5 * thick
            w = wall(x0 + ox, y0 + oy, x1 + ox, y1 + oy, height=2.6, thick=thick, color=COLORS['rock'])
            geoms.append(box(w.size, w.pos, w.rpy[2], COLORS['rock'], roll=rng.uniform(-0.08, 0.08) * side))
            # outcrops embedded in the wall, protruding at most 0.3 m into the tunnel
            if rng.random() < 0.8:
                t = rng.uniform(0.2, 0.8)
                cx, cy = x0 + t * (x1 - x0), y0 + t * (y1 - y0)
                size = rng.uniform(0.3, 0.7)
                depth = rng.uniform(0.4, 0.8)
                inset = 0.5 * depth - rng.uniform(0.1, 0.3)
                geoms.append(
                    box(
                        (size, depth, rng.uniform(0.4, 1.2)),
                        (cx - math.sin(yaw) * side * inset, cy + math.cos(yaw) * side * inset, 0.3),
                        yaw + rng.uniform(-0.3, 0.3),
                        COLORS['rock_dark'],
                        roll=rng.uniform(-0.3, 0.3),
                    )
                )
    # end cap behind the goal, and a ceiling slab per segment 2.2 m up (geom group 3: hidden in the
    # viewer and the docs' renders, still ray-cast by the lidars, so the Mid-360 sees it)
    (ex, ey), (ax, ay) = points[-1], points[-2]
    yaw = math.atan2(ey - ay, ex - ax)
    geoms.append(
        box(
            (thick, widths[-1] + 2 * thick, 2.6),
            (ex + 0.5 * thick * math.cos(yaw), ey + 0.5 * thick * math.sin(yaw), 1.3),
            yaw,
            COLORS['rock'],
        )
    )
    for i in range(n - 1):
        (x0, y0), (x1, y1) = points[i], points[i + 1]
        yaw = math.atan2(y1 - y0, x1 - x0)
        geoms.append(
            box(
                (3.2, 0.5 * (widths[i] + widths[i + 1]) + 2.5, 0.4),
                (0.5 * (x0 + x1), 0.5 * (y0 + y1), 2.4),
                yaw,
                COLORS['rock_dark'],
            )
        )
        geoms[-1].group = 3  # hidden in the viewer and renders; the lidars still see it
    # chambers: stalagmites off the centreline, to go around
    for c in chambers:
        cx, cy = points[c]
        a = math.atan2(points[c + 1][1] - points[c - 1][1], points[c + 1][0] - points[c - 1][0])
        for side in (1, -1):
            r = rng.uniform(0.2, 0.35)
            d = rng.uniform(1.2, 1.8)
            geoms.append(
                cylinder(
                    r,
                    2.2,
                    (
                        cx - math.sin(a) * side * d + rng.uniform(-0.8, 0.8) * math.cos(a),
                        cy + math.cos(a) * side * d + rng.uniform(-0.8, 0.8) * math.sin(a),
                        0.0,
                    ),
                    COLORS['rock'],
                )
            )
    # rubble along the walls (12-30 cm: above the 8 cm the gait steps over, so the costmap must see it)
    for _ in range(16):
        i = rng.randrange(2, n - 1)
        (px, py), (qx, qy) = points[i], points[i + 1]
        a = math.atan2(qy - py, qx - px)
        side = rng.choice((1, -1))
        d = 0.5 * widths[i] - rng.uniform(0.35, 0.7)
        s_ = rng.uniform(0.12, 0.3)
        geoms.append(
            box(
                (s_, s_ * rng.uniform(0.6, 1.3), s_ * 0.7),
                (px - math.sin(a) * side * d, py + math.cos(a) * side * d, 0.3 * s_ * 0.7),
                rng.uniform(0, math.pi),
                COLORS['rubble'],
                roll=rng.uniform(-0.2, 0.2),
            )
        )
    geoms = clear_start(geoms)
    waypoints = [points[i] for i in range(3, n - 1, 3)]
    gx, gy = ex - 1.5 * math.cos(yaw), ey - 1.5 * math.sin(yaw)  # the goal 1.5 m short of the end cap
    waypoints.append((gx, gy))
    waypoints = [(round(wx, 2), round(wy, 2)) for wx, wy in waypoints]
    xs, ys = [q[0] for q in points], [q[1] for q in points]
    return Scenario(
        'cave',
        'Winding cave',
        'A 2.4-3.2 m wide tunnel that winds for 26 m with two 5.5 m chambers, rough tilted walls with outcrops, a '
        'ceiling at 2.2 m, stalagmites in the chambers and rubble (12-30 cm) along the walls. Structure everywhere '
        'for the LIO; the field contours the rubble and the outcrops.',
        waypoints,
        geoms,
        camera=(0.5 * (min(xs) + max(xs)), 0.5 * (min(ys) + max(ys)), 16.0, -90.0, -65.0),
        features={'length_m': 26, 'min_width_m': 2.3, 'ceiling_m': 2.2},
    )


# --- office ---------------------------------------------------------------------------------


def office(rng):
    """A corridor with four rooms on each side, doors, desks, chairs, cabinets and plants."""
    geoms = []
    x0, x1, hw = -2.0, 22.0, 1.1  # corridor x range and half width
    rooms = []
    for i in range(4):
        rx0, rx1 = x0 + 6.0 * i, x0 + 6.0 * (i + 1)
        for side in (1, -1):
            ry0, ry1 = (hw, hw + 5.5) if side > 0 else (-hw - 5.5, -hw)
            door_x = rx0 + 1.5 + rng.uniform(0.0, 3.0)
            rooms.append((rx0, ry0, rx1, ry1, side, door_x))
    # outer shell and corridor walls with the doors cut out
    geoms += room_walls(x0, -hw - 5.5, x1, hw + 5.5, doors=(), color=COLORS['wall'])
    for rx0, ry0, rx1, ry1, side, door_x in rooms:
        y_corr = ry0 if side > 0 else ry1  # the wall shared with the corridor, with the door in it
        geoms += wall_with_gap(rx0, rx1, y_corr, door_x, 1.0, color=COLORS['partition'])
        # the walls between rooms
        if rx0 > x0:
            geoms.append(wall(rx0, ry0, rx0, ry1, color=COLORS['partition']))
        # furniture: a desk against the far wall, a chair, a cabinet, sometimes a plant
        far = ry1 - 0.5 if side > 0 else ry0 + 0.5
        dx = rx0 + 3.0
        geoms.append(box((1.6, 0.8, 0.75), (dx, far, 0.375), 0.0, COLORS['desk']))
        geoms.append(box((0.5, 0.5, 0.95), (dx, far - side * 0.9, 0.475), rng.uniform(-0.3, 0.3), COLORS['chair']))
        geoms.append(box((0.5, 1.0, 1.8), (rx0 + 0.45, far, 0.9), 0.0, COLORS['cabinet']))
        if rng.random() < 0.6:
            geoms.append(cylinder(0.25, 0.9, (rx1 - 0.6, y_corr + side * 0.6, 0.0), COLORS['plant']))
    # clutter in the corridor: a cabinet, crates and a plant, leaving at least 1 m
    geoms.append(box((0.5, 1.0, 1.8), (5.0, hw - 0.3, 0.9), 0.0, COLORS['cabinet']))
    geoms.append(box((0.6, 0.6, 0.5), (9.5, -hw + 0.45, 0.25), 0.3, COLORS['crate']))
    geoms.append(box((0.4, 0.4, 0.4), (10.1, -hw + 0.4, 0.2), 0.1, COLORS['crate']))
    geoms.append(cylinder(0.25, 0.9, (14.0, hw - 0.4, 0.0), COLORS['plant']))
    geoms.append(box((0.5, 1.0, 1.8), (17.5, -hw + 0.3, 0.9), 0.0, COLORS['cabinet']))
    # the goal: inside the last room on the north side, through its door
    goal_room = [r for r in rooms if r[4] > 0][-1]
    gx0, gy0, gx1, gy1, _, door_x = goal_room
    waypoints = [(6.0, 0.0), (12.0, 0.0), (door_x, 0.0), (door_x, gy0 + 1.0), (gx0 + 1.6, gy0 + 3.0)]
    return Scenario(
        'office',
        'Office floor',
        'A 2.2 m corridor with four rooms on each side behind 1 m doors, desks, chairs and cabinets inside, '
        'cabinets, crates and plants narrowing the corridor. The goal is inside the last room on the left, '
        'through its door.',
        [(round(x, 2), round(y, 2)) for x, y in waypoints],
        geoms,
        camera=(10.0, 0.0, 14.0, -90.0, -70.0),
        features={'door_width_m': 1.0, 'corridor_width_m': 2.2},
    )


# --- warehouse ------------------------------------------------------------------------------


def warehouse(rng):
    """Rack rows with aisles, pallets and crates in the aisles, columns, a loading area."""
    geoms = []
    x0, y0, x1, y1 = -3.0, -8.0, 29.0, 8.0
    geoms += room_walls(x0, y0, x1, y1, doors=(('e', 0.0, 3.0),), height=4.0, thick=0.2)
    # four rack rows along x, 1.2 m deep, 2.4 m aisles between them, one 2.4 m cross aisle at x = 13.7;
    # the robot starts in the middle aisle. The rows are continuous: a seam between rack segments
    # would be a shortcut the planner takes and the robot can barely squeeze through
    rows_y = [-5.4, -1.8, 1.8, 5.4]
    cross_x, cross_w = 13.7, 2.4
    for ry in rows_y:
        for x_start, x_end in ((3.0, cross_x - 0.5 * cross_w), (cross_x + 0.5 * cross_w, 25.5)):
            geoms.append(box((x_end - x_start, 1.2, 2.4), (0.5 * (x_start + x_end), ry, 1.2), 0.0, COLORS['rack']))
    # pallets and crates in the aisles, never closing one completely, nor the cross aisle
    for _ in range(14):
        ay = rng.choice([-3.6, 0.0, 3.6])
        ax = rng.uniform(2.5, 25.0)
        if abs(ax - cross_x) < 0.5 * cross_w + 1.0:
            ax += 2.5 * cross_w
        off = rng.choice([-0.65, 0.65])
        if rng.random() < 0.6:
            geoms.append(
                box(
                    (1.2, 0.8, 0.5 + rng.uniform(0, 0.6)), (ax, ay + off, 0.3), rng.uniform(-0.2, 0.2), COLORS['pallet']
                )
            )
        else:
            s = rng.uniform(0.4, 0.7)
            geoms.append(box((s, s, s), (ax, ay + off, 0.5 * s), rng.uniform(0, 1.5), COLORS['crate']))
    # columns at the row ends and a loading area with crates near the east door
    for cx in (2.0, 25.5):
        for cy in (-3.6, 3.6):
            geoms.append(cylinder(0.2, 4.0, (cx, cy, 0.0), COLORS['column']))
    for _ in range(5):
        s = rng.uniform(0.5, 0.9)
        geoms.append(
            box(
                (s, s, s),
                (26.0 + rng.uniform(0, 2.0), rng.uniform(-6.0, 6.0), 0.5 * s),
                rng.uniform(0, 1.5),
                COLORS['crate'],
            )
        )
    # the middle aisle to the cross aisle, then east along the north aisle to the goal (west of the
    # racks the aisles are open, so a goal there would need no aisle at all)
    waypoints = [(8.0, 0.0), (cross_x, 0.0), (cross_x, 3.6), (23.5, 3.6)]
    return Scenario(
        'warehouse',
        'Warehouse aisles',
        'Four rack rows 2.4 m high with 2.4 m aisles and one cross aisle, pallets and crates half-blocking the '
        'aisles, columns, and a loading area with crates by the east door. The goal is at the east end of the '
        'north aisle: through the middle aisle, the cross aisle and the north aisle, past the pallets.',
        waypoints,
        geoms,
        camera=(13.0, 0.0, 22.0, -90.0, -75.0),
        features={'aisle_width_m': 2.4, 'rack_height_m': 2.4},
    )


# --- levels ---------------------------------------------------------------------------------

RISE, RUN, STEPS = 0.08, 0.30, 6  # a flight: 0.48 m up over 1.8 m, steps the walking policy climbs
STAIRS_WIDTH = 2.0
RAMP_DEG = 10.0
RAILING = 0.9  # railing height above the floor it stands on


def flight(x0, y0, along, base, color=COLORS['stairs']):
    """STEPS solid steps up from height base, starting at (x0, y0) and climbing along +x or +y, centred
    across. Each step is a box from the ground up to its tread."""
    out = []
    for k in range(STEPS):
        top = base + (k + 1) * RISE
        a = (k + 0.5) * RUN
        if along == 'x':
            out.append(box((RUN, STAIRS_WIDTH, top), (x0 + a, y0, 0.5 * top), 0.0, color))
        else:
            out.append(box((STAIRS_WIDTH, RUN, top), (x0, y0 + a, 0.5 * top), 0.0, color))
    return out


def terrace(x0, y0, x1, y1, height, color=COLORS['terrace']):
    """A solid level from the ground up to height."""
    return box((x1 - x0, y1 - y0, height), (0.5 * (x0 + x1), 0.5 * (y0 + y1), 0.5 * height), 0.0, color)


def railings(x0, y0, x1, y1, height, openings=()):
    """Railings along a level's edges, standing on the ground (solid walls up to height + RAILING), with
    openings (side, along, width) where stairs or a ramp meet the level."""
    return room_walls(x0, y0, x1, y1, doors=openings, height=height + RAILING, thick=0.12, color=COLORS['railing'])


def ramp(x_centre, y_top, height, width=STAIRS_WIDTH, thick=1.0, past_foot=0.3, color=COLORS['ramp']):
    """A ramp of RAMP_DEG down along -y from a level's south edge at y_top (its top meets the edge at height)
    to the ground: a thick tilted box, buried in the level at the top and under the ground at the foot,
    so that nothing is hollow under it. Returns the box and the y where it meets the ground."""
    phi = math.radians(RAMP_DEG)
    length = height / math.sin(phi) + past_foot  # along the slope
    mid_y = y_top - 0.5 * length * math.cos(phi)  # the middle of the top face
    mid_z = height - 0.5 * length * math.sin(phi)
    centre = (x_centre, mid_y + 0.5 * thick * math.sin(phi), mid_z - 0.5 * thick * math.cos(phi))
    return box((width, length, thick), centre, 0.0, color, roll=phi), y_top - height / math.tan(phi)


def levels(rng):
    """Split levels joined by stairs and a ramp: no level above another, as the costmaps are 2.5D."""
    h1, h2, h3 = STEPS * RISE, 2 * STEPS * RISE, 3 * STEPS * RISE  # 0.48, 0.96, 1.44 m
    half = 0.5 * STAIRS_WIDTH
    stairs_x1 = 2.2  # the first flight starts 2.2 m ahead of the robot
    t1 = (stairs_x1 + STEPS * RUN, -2.0, 10.0, 4.0)  # x0, y0, x1, y1
    t2 = (t1[2] + STEPS * RUN, -2.0, 18.0, 4.0)
    s3_x = 16.0  # the third flight climbs north from the middle terrace
    t3 = (13.0, t2[3] + STEPS * RUN, 18.0, 9.0)
    ramp_x = 14.5
    geoms = room_walls(-3.0, -9.5, 21.0, 11.0)  # the hall around it all, 2.5 m walls

    geoms += flight(stairs_x1, 0.0, 'x', 0.0)
    geoms.append(terrace(*t1, h1))
    geoms += flight(t1[2], 0.0, 'x', h1)
    geoms.append(terrace(*t2, h2))
    geoms += flight(s3_x, t2[3], 'y', h2)
    geoms.append(terrace(*t3, h3))
    ramp_box, ramp_foot = ramp(ramp_x, t2[1], h2)
    geoms.append(ramp_box)

    # railings on every edge but where stairs or the ramp meet it, and along both sides of each flight and
    # of the ramp
    geoms += railings(*t1, h1, openings=(('w', 0.0, STAIRS_WIDTH), ('e', 0.0, STAIRS_WIDTH)))
    geoms += railings(
        *t2,
        h2,
        openings=(('w', 0.0, STAIRS_WIDTH), ('n', s3_x, STAIRS_WIDTH), ('s', ramp_x, STAIRS_WIDTH)),
    )
    geoms += railings(*t3, h3, openings=(('s', s3_x, STAIRS_WIDTH),))
    for x0, x1, top in ((stairs_x1, t1[0], h1), (t1[2], t2[0], h2)):
        geoms += [wall(x0, side, x1, side, top + RAILING, 0.12, COLORS['railing']) for side in (-half, half)]
    geoms += [wall(x, t2[3], x, t3[1], h3 + RAILING, 0.12, COLORS['railing']) for x in (s3_x - half, s3_x + half)]
    geoms += [
        wall(x, ramp_foot, x, t2[1], h2 + RAILING, 0.12, COLORS['railing']) for x in (ramp_x - half, ramp_x + half)
    ]

    # things to see and to walk around: columns and crates on the ground, benches and plants up top
    for x, y in ((0.0, -6.0), (6.0, -6.0), (19.5, 0.0), (-1.5, 6.0), (8.0, 8.0)):
        geoms.append(cylinder(0.25, 2.5, (x, y, 0.0), COLORS['column']))
    for _ in range(6):
        s = rng.uniform(0.4, 0.7)
        x, y = rng.uniform(1.0, 11.0), rng.uniform(-8.5, -4.5)
        geoms.append(box((s, s, s), (x, y, 0.5 * s), rng.uniform(0, 1.5), COLORS['crate']))
    geoms.append(box((1.6, 0.5, 0.45), (7.0, 3.2, h1 + 0.225), 0.0, COLORS['desk']))  # a bench on the terrace
    geoms.append(cylinder(0.25, 0.9, (5.0, -1.3, h1), COLORS['plant']))
    geoms.append(cylinder(0.25, 0.9, (17.2, 3.2, h2), COLORS['plant']))
    geoms.append(box((1.6, 0.5, 0.45), (15.5, 8.4, h3 + 0.225), 0.0, COLORS['desk']))  # one on the lookout
    geoms = clear_start(geoms)

    waypoints = [(1.5, 0.0), (5.0, 0.0), (9.5, 0.0), (13.0, 0.5), (s3_x, 3.5), (s3_x, 7.5)]
    return Scenario(
        'levels',
        'Split levels',
        f'Four levels side by side in a hall: the ground, a terrace at {h1:.2f} m, a second at {h2:.2f} m and a '
        f'lookout at {h3:.2f} m, each reached by a flight of {STEPS} steps ({RISE * 100:.0f} cm rise, '
        f'{RUN * 100:.0f} cm run, {STAIRS_WIDTH:.1f} m wide), and a {RAMP_DEG:.0f} degree ramp from the second '
        'terrace back to the ground. Railings on every edge. The goal is on the lookout, three flights up. '
        'Run it with the terrain map (terrain:=true) and config/stairs_overlay.yaml.',
        waypoints,
        geoms,
        camera=(9.0, 0.0, 16.0, -90.0, -55.0),
        features={
            'levels_m': [0.0, h1, h2, h3],
            'rise_m': RISE,
            'run_m': RUN,
            'stairs_width_m': STAIRS_WIDTH,
            'ramp_deg': RAMP_DEG,
            'terrain': True,
        },
    )


# --- writers --------------------------------------------------------------------------------


def quat(rpy):
    r, p, y = (0.5 * v for v in rpy)
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return (
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    )


def fmt(values):
    return ' '.join(f'{v:.4f}' for v in values)


def geom_xml(g):
    if g.kind == 'box':
        size = fmt(0.5 * a for a in g.size)
    else:  # cylinder: radius, half height
        size = fmt((g.size[0], 0.5 * g.size[1]))
    return (
        f'    <geom type="{g.kind}" size="{size}" pos="{fmt(g.pos)}" quat="{fmt(quat(g.rpy))}" '
        f'rgba="{fmt(g.color)} 1" friction="{FRICTION} 1 1"' + (f' group="{g.group}"' if g.group else '') + '/>'
    )


def mujoco_scene(sc):
    cx, cy, extent, azimuth, elevation = sc.camera
    geoms = '\n'.join(geom_xml(g) for g in sc.geoms)
    return f"""<mujoco model="go2 {sc.name}">
  <!-- generated by go2_vf_bringup/worlds/make_worlds.py: {sc.title} -->
  <include file="go2.xml"/>
  <option timestep="0.001"/>
  <statistic center="{cx:.2f} {cy:.2f} 0.5" extent="{extent:.1f}"/>
  <visual>
    <headlight diffuse="0.6 0.6 0.6" ambient="0.35 0.35 0.35" specular="0 0 0"/>
    <rgba haze="0.15 0.25 0.35 1"/>
    <global azimuth="{azimuth:.0f}" elevation="{elevation:.0f}" offwidth="1920" offheight="1080"/>
  </visual>
  <asset>
    <texture type="skybox" builtin="gradient" rgb1="0.3 0.5 0.7" rgb2="0 0 0" width="512" height="3072"/>
    <texture type="2d" name="groundplane" builtin="checker" mark="edge" rgb1="0.2 0.3 0.4" rgb2="0.1 0.2 0.3"
      markrgb="0.8 0.8 0.8" width="300" height="300"/>
    <material name="groundplane" texture="groundplane" texuniform="true" texrepeat="5 5" reflectance="0.2"/>
  </asset>
  <worldbody>
    <light pos="0 0 3" dir="0 0 -1" directional="true"/>
    <geom name="floor" pos="0 0 0" size="0 0 0.05" type="plane" material="groundplane" friction="1 1 1"/>
{geoms}
  </worldbody>
</mujoco>
"""


def scenarios(seed=7):
    rng = random.Random(seed)
    return [cave(rng), office(rng), warehouse(rng), levels(rng)]


def plot(sc, path):
    """A top view of the geometry and the waypoints (matplotlib), for the docs."""
    import matplotlib

    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle, Polygon

    # 1200 x 800 px at 100 dpi, the docs' image size; large text, since the README shows it at a third
    plt.rcParams.update({'font.size': 20, 'axes.labelsize': 20, 'legend.fontsize': 18})
    fig, ax = plt.subplots(figsize=(12, 8))
    xs_all, ys_all = [0.0], [0.0]
    for g in sc.geoms:
        if g.pos[2] - 0.5 * (g.size[2] if g.kind == 'box' else g.size[1]) > 1.5:
            continue  # ceilings: above the costmap's 1.5 m
        if g.kind == 'cylinder':
            ax.add_patch(Circle(g.pos[:2], g.size[0], color=g.color))
            xs_all += [g.pos[0] - g.size[0], g.pos[0] + g.size[0]]
            ys_all += [g.pos[1] - g.size[0], g.pos[1] + g.size[0]]
            continue
        sx, sy = 0.5 * g.size[0], 0.5 * g.size[1]
        c, s_ = math.cos(g.rpy[2]), math.sin(g.rpy[2])
        corners = [
            (g.pos[0] + c * dx - s_ * dy, g.pos[1] + s_ * dx + c * dy)
            for dx, dy in ((-sx, -sy), (sx, -sy), (sx, sy), (-sx, sy))
        ]
        ax.add_patch(Polygon(corners, closed=True, color=g.color))
        xs_all += [x for x, _ in corners]
        ys_all += [y for _, y in corners]
    xs, ys = zip(*([(0.0, 0.0)] + list(sc.waypoints)), strict=True)
    ax.plot(xs, ys, 'o--', color='#1f6feb', lw=3.0, ms=8, label='route')
    ax.plot(0, 0, '>', color='#2da44e', ms=22, label='start')
    ax.plot(xs[-1], ys[-1], '*', color='#cf222e', ms=28, label='goal')
    # fit the 3:2 frame around everything, with a 1 m margin
    x0, x1, y0, y1 = min(xs_all) - 1.0, max(xs_all) + 1.0, min(ys_all) - 1.0, max(ys_all) + 1.0
    cx, cy, w, h = 0.5 * (x0 + x1), 0.5 * (y0 + y1), x1 - x0, y1 - y0
    w, h = max(w, 1.5 * h), max(h, w / 1.5)
    ax.set_xlim(cx - 0.5 * w, cx + 0.5 * w)
    ax.set_ylim(cy - 0.5 * h, cy + 0.5 * h)
    ax.set_aspect('equal', adjustable='box')
    ax.set_xlabel('x [m]')
    ax.set_ylabel('y [m]')
    ax.legend(loc='upper left', framealpha=0.9)
    ax.grid(alpha=0.25)
    fig.subplots_adjust(left=0.08, right=0.99, bottom=0.1, top=0.99)
    fig.savefig(path, dpi=100)
    plt.close(fig)


def main():
    import argparse

    ap = argparse.ArgumentParser(description=__doc__.split('\n', 1)[0])
    ap.add_argument('--plot', metavar='DIR', help='also write a top view of each world as <DIR>/<name>_map.png')
    args = ap.parse_args()
    out = os.path.join(HERE, 'mujoco')
    os.makedirs(out, exist_ok=True)
    index = {}
    for sc in scenarios():
        with open(os.path.join(out, f'{sc.name}.xml'), 'w', encoding='utf-8') as f:
            f.write(mujoco_scene(sc))
        index[sc.name] = {
            'title': sc.title,
            'description': sc.description,
            'ground': 0.0,
            'waypoints': [list(w) for w in sc.waypoints],
            'features': sc.features,
            'geoms': len(sc.geoms),
        }
        print(f'{sc.name}: {len(sc.geoms)} geoms, goal {sc.waypoints[-1]}')
        if args.plot:
            os.makedirs(args.plot, exist_ok=True)
            plot(sc, os.path.join(args.plot, f'{sc.name}_map.png'))
    with open(os.path.join(HERE, 'scenarios.json'), 'w', encoding='utf-8') as f:
        json.dump(index, f, indent=2)
        f.write('\n')


if __name__ == '__main__':
    main()
