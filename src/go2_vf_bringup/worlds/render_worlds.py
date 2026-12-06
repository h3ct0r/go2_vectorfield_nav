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
"""Render an oblique 3D view of each environment, with the Go2 standing at the start, for the docs.

    python3 src/go2_vf_bringup/worlds/render_worlds.py docs/img [--world cave] [--size 1200x800]
        -> docs/img/<name>_3d.webp

Runs in the development container: it needs the mujoco Python bindings, the Go2 model of
unitree_mujoco ($UNITREE_MUJOCO_DIR/../../unitree_robots/go2) and an OpenGL context (MUJOCO_GL=egl,
or glfw with a DISPLAY such as the container's VNC desktop :2). Geom groups 3 and up (the cave
ceiling) are hidden, as in the simulator's viewer.
"""

import argparse
import os
import shutil
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
WORLDS = ('cave', 'office', 'warehouse', 'levels')

# Go2 standing pose (unitree_mujoco's stand-up target): hip, thigh, calf per leg (FL, FR, RL, RR)
STAND = (0.0, 0.67, -1.3) * 4
STAND_HEIGHT = 0.27

# Free camera per world: look-at x, y, z, distance [m], azimuth, elevation [deg]. An azimuth near
# 90 looks along +y from the -y side, so +x (start to goal) runs left to right as in the top views.
CAMERAS = {
    'cave': (11.5, -1.8, 0.0, 27.0, 82.0, -66.0),
    'office': (10.0, 0.0, 0.0, 28.0, 80.0, -62.0),
    'warehouse': (12.5, 0.0, 0.0, 26.0, 78.0, -52.0),
    'levels': (9.5, 0.5, 0.6, 25.0, 60.0, -42.0),
}


def go2_dir():
    """The Go2 model directory of unitree_mujoco."""
    sim = os.environ.get('UNITREE_MUJOCO_DIR', '/opt/underlay/src/unitree_mujoco/simulate/build')
    path = os.path.normpath(os.path.join(sim, '..', '..', 'unitree_robots', 'go2'))
    if not os.path.isfile(os.path.join(path, 'go2.xml')):
        raise SystemExit(f'no go2.xml in {path}: run in the development container (or set UNITREE_MUJOCO_DIR)')
    return path


def stage(scene, robot):
    """Copy the scene next to links to go2.xml and its meshes (as fw_rl.launch.py does); return its path."""
    d = tempfile.mkdtemp(prefix='go2_render_')
    for name in ('go2.xml', 'assets'):
        os.symlink(os.path.join(robot, name), os.path.join(d, name))
    path = os.path.join(d, os.path.basename(scene))
    shutil.copy(scene, path)
    return path


def render(name, out_dir, width, height):
    """Render one world; return the image path."""
    import mujoco
    from PIL import Image

    scene = stage(os.path.join(HERE, 'mujoco', f'{name}.xml'), go2_dir())
    model = mujoco.MjModel.from_xml_path(scene)
    model.vis.global_.offwidth = max(model.vis.global_.offwidth, width)
    model.vis.global_.offheight = max(model.vis.global_.offheight, height)
    data = mujoco.MjData(model)
    data.qpos[2] = STAND_HEIGHT
    data.qpos[3:7] = (1.0, 0.0, 0.0, 0.0)
    data.qpos[7:19] = STAND
    mujoco.mj_forward(model, data)

    camera = mujoco.MjvCamera()
    camera.type = mujoco.mjtCamera.mjCAMERA_FREE
    x, y, z, distance, azimuth, elevation = CAMERAS[name]
    camera.lookat[:] = (x, y, z)
    camera.distance, camera.azimuth, camera.elevation = distance, azimuth, elevation
    option = mujoco.MjvOption()
    option.geomgroup[:] = (1, 1, 1, 0, 0, 0)  # as the viewer: groups 3-5 hidden
    with mujoco.Renderer(model, height=height, width=width) as renderer:
        renderer.update_scene(data, camera=camera, scene_option=option)
        renderer.scene.flags[mujoco.mjtRndFlag.mjRND_SHADOW] = False  # aliased stripes at this scale
        pixels = renderer.render()
    path = os.path.join(out_dir, f'{name}_3d.webp')
    Image.fromarray(pixels).save(path, quality=88, method=6)
    shutil.rmtree(os.path.dirname(scene), ignore_errors=True)
    return path


def main():
    """Render the requested worlds."""
    ap = argparse.ArgumentParser(description=__doc__.split('\n', 1)[0])
    ap.add_argument('out_dir', help='where to write <name>_3d.webp')
    ap.add_argument('--world', choices=WORLDS, action='append', help='only this world (repeatable)')
    ap.add_argument('--size', default='1200x800', help='image size WIDTHxHEIGHT')
    args = ap.parse_args()
    width, height = (int(v) for v in args.size.split('x'))
    os.makedirs(args.out_dir, exist_ok=True)
    for name in args.world or WORLDS:
        print(render(name, args.out_dir, width, height))


if __name__ == '__main__':
    main()
