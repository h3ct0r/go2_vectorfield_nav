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
"""The committed worlds match worlds/make_worlds.py, parse, and keep their goals within reach."""

import json
import math
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

WORLDS = Path(__file__).resolve().parents[1] / 'worlds'
MAX_GOAL_DISTANCE = 29.0  # the global costmap is a 60 m rolling window
MAX_GEOMS = 160  # the simulated lidars ray-cast every geom at 10 Hz


@pytest.fixture(scope='module')
def generator():
    sys.path.insert(0, str(WORLDS))
    try:
        import make_worlds
    finally:
        sys.path.pop(0)
    return make_worlds


@pytest.fixture(scope='module')
def scenarios(generator):
    return {sc.name: sc for sc in generator.scenarios()}


def test_committed_files_match_the_generator(generator, scenarios):
    for name, sc in scenarios.items():
        committed = (WORLDS / 'mujoco' / f'{name}.xml').read_text(encoding='utf-8')
        assert committed == generator.mujoco_scene(sc), f'{name}.xml is stale: run worlds/make_worlds.py'
    index = json.loads((WORLDS / 'scenarios.json').read_text(encoding='utf-8'))
    assert set(index) == set(scenarios)
    for name, sc in scenarios.items():
        assert index[name]['waypoints'] == [list(w) for w in sc.waypoints]


@pytest.mark.parametrize('name', ['cave', 'office', 'warehouse', 'levels'])
def test_scene_is_well_formed(name, scenarios):
    root = ET.parse(WORLDS / 'mujoco' / f'{name}.xml').getroot()
    assert root.tag == 'mujoco'
    assert root.find('include').get('file') == 'go2.xml'
    geoms = root.findall('worldbody/geom')
    assert geoms[0].get('name') == 'floor'
    assert 10 < len(geoms) - 1 <= MAX_GEOMS
    for geom in geoms[1:]:
        assert geom.get('type') in ('box', 'cylinder')
        assert len(geom.get('size').split()) == (3 if geom.get('type') == 'box' else 2)


@pytest.mark.parametrize('name', ['cave', 'office', 'warehouse', 'levels'])
def test_goal_within_the_costmap_and_the_route_long_enough(name, scenarios):
    sc = scenarios[name]
    gx, gy = sc.waypoints[-1]
    assert math.hypot(gx, gy) < MAX_GOAL_DISTANCE
    route = [(0.0, 0.0)] + list(sc.waypoints)
    length = sum(math.hypot(x1 - x0, y1 - y0) for (x0, y0), (x1, y1) in zip(route, route[1:], strict=False))
    assert length > 15.0


@pytest.mark.parametrize('name', ['cave', 'office', 'warehouse', 'levels'])
def test_start_is_clear(name, generator, scenarios):
    """Nothing below 1.5 m within 0.8 m of the origin: the robot stands up there."""
    for g in scenarios[name].geoms:
        bottom = g.pos[2] - 0.5 * (g.size[2] if g.kind == 'box' else g.size[1])
        if bottom < 1.5:
            assert generator.footprint_distance(g) > 0.8, f'{g.kind} at {g.pos} too close to the start'


def test_levels_within_what_the_robot_and_the_terrain_map_take(generator, scenarios):
    """Steps under the terrain map's step limit (0.10 m) and the ramp under its slope limit (18 degrees);
    each flight joins two levels."""
    sc = scenarios['levels']
    assert generator.RISE < 0.10
    assert generator.RAMP_DEG < 18.0
    heights = sc.features['levels_m']
    assert all(
        math.isclose(b - a, generator.STEPS * generator.RISE) for a, b in zip(heights, heights[1:], strict=False)
    )
