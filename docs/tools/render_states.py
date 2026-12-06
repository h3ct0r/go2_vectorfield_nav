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
"""Render the simulation's view of a documentation clip from record_live.py's log.

    MUJOCO_GL=egl python3 docs/tools/render_states.py <states.npz> <scene.xml> [--camera chase|side]
        [--azimuth A] [--elevation E] [--distance D] [--see-through] [--see-through-above H] [--dots]
        [--every N] > sim.rgb

One 720 x 540 rgb24 frame per logged frame (or per N-th with --every), to stdout. The camera looks at the
robot, smoothed over +-1.5 s; chase keeps it behind the robot (azimuth: an offset from the heading), side
holds the azimuth fixed. --see-through makes the levels' walls and railings translucent,
--see-through-above every static geom whose top is higher than H m (walls, racks); --dots draws the rear
lidar's hits in orange. The cave's ceiling (geom group 3) is hidden, as in the simulator's viewer.
"""

import argparse
import math
import os
import sys

import mujoco
import numpy as np
from ament_index_python.packages import get_package_prefix

# the firmware's simulated sensors stage the scene with the Go2 model and sites on it
sys.path.insert(0, os.path.join(get_package_prefix('fw_bringup'), 'lib', 'fw_bringup'))
from mujoco_sensors_node import mirror_model  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument('states')
ap.add_argument('scene')
ap.add_argument('--camera', default='chase')
ap.add_argument('--azimuth', type=float, default=0.0)
ap.add_argument('--elevation', type=float, default=-35.0)
ap.add_argument('--distance', type=float, default=3.5)
ap.add_argument('--see-through', action='store_true')
ap.add_argument('--see-through-above', type=float)
ap.add_argument('--dots', action='store_true')
ap.add_argument('--every', type=int, default=1)
args = ap.parse_args()

W, H = 720, 540
REAR = (-0.25, 0.0, -0.03, 0.0, 2.8782, 3.14159)
log = np.load(args.states, allow_pickle=True)
pose, joints, names, clouds = log['pose'], log['joints'], list(log['joint_names']), log['clouds']

robot_dir = os.path.normpath(os.path.join(os.environ['UNITREE_MUJOCO_DIR'], '..', '..', 'unitree_robots', 'go2'))
model = mujoco.MjModel.from_xml_path(mirror_model(args.scene, robot_dir, {'lidar_rear': REAR}))
model.vis.global_.offwidth, model.vis.global_.offheight = 1280, 960
if args.see_through:
    for g in range(model.ngeom):
        c = model.geom_rgba[g, :3]
        if any(np.allclose(c, k, atol=0.006) for k in ((0.35, 0.40, 0.48), (0.82, 0.80, 0.76))):
            model.geom_rgba[g, 3] = 0.15


def geom_top(g):
    """Return the height of the top of the world's geom g (its position is in the world frame)."""
    rot = np.zeros(9)
    mujoco.mju_quat2Mat(rot, model.geom_quat[g])
    up = rot.reshape(3, 3)[2]  # each local axis's height component
    size, z = model.geom_size[g], model.geom_pos[g, 2]
    if model.geom_type[g] == mujoco.mjtGeom.mjGEOM_BOX:
        return z + np.abs(up) @ size
    if model.geom_type[g] == mujoco.mjtGeom.mjGEOM_CYLINDER:
        return z + abs(up[2]) * size[1] + math.hypot(up[0], up[1]) * size[0]
    return z + model.geom_rbound[g]


if args.see_through_above is not None:
    for g in range(model.ngeom):
        # the world's own geoms (body 0), not the floor plane
        if model.geom_bodyid[g] == 0 and model.geom_type[g] != mujoco.mjtGeom.mjGEOM_PLANE:
            if geom_top(g) > args.see_through_above:
                model.geom_rgba[g, 3] = min(model.geom_rgba[g, 3], 0.2)
data = mujoco.MjData(model)
mujoco.mj_resetDataKeyframe(model, data, 0)
site = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, 'lidar_rear')
adr = [
    model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n)]
    if mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n) >= 0
    else -1
    for n in names
]

# the camera's target, smoothed both ways in time (a centred moving average, edges held)
n = len(pose)
k = 15
pos = pose[:, :3].astype(float)
w_, x_, y_, z_ = pose[:, 3], pose[:, 4], pose[:, 5], pose[:, 6]
yaw = np.unwrap(np.arctan2(2 * (w_ * z_ + x_ * y_), 1 - 2 * (y_ * y_ + z_ * z_)))


def smooth(a):
    """Return a centred moving average of a over 2k+1 frames, the edges held."""
    pad = np.concatenate([np.repeat(a[:1], k, 0), a, np.repeat(a[-1:], k, 0)])
    kernel = np.ones(2 * k + 1) / (2 * k + 1)
    if a.ndim == 1:
        return np.convolve(pad, kernel, mode='valid')
    return np.stack([np.convolve(pad[:, i], kernel, mode='valid') for i in range(a.shape[1])], axis=1)


look, heading = smooth(pos), np.degrees(smooth(yaw))
renderer = mujoco.Renderer(model, H, W)
option = mujoco.MjvOption()
option.geomgroup[:] = (1, 1, 1, 0, 0, 0)
cam = mujoco.MjvCamera()
cam.type = mujoco.mjtCamera.mjCAMERA_FREE
out = sys.stdout.buffer
for i in range(0, n, args.every):
    data.qpos[:7] = pose[i]
    data.qpos[2] += 0.025
    for a, v in zip(adr, joints[i], strict=True):
        if a >= 0 and not math.isnan(v):
            data.qpos[a] = v
    mujoco.mj_kinematics(model, data)
    cam.lookat[:] = look[i] + np.array([0.0, 0.0, -0.05])
    cam.distance, cam.elevation = args.distance, args.elevation
    cam.azimuth = args.azimuth if args.camera == 'side' else heading[i] + args.azimuth
    renderer.update_scene(data, camera=cam, scene_option=option)
    sc = renderer.scene
    if args.dots and clouds[i] is not None:
        pts = data.site_xpos[site] + clouds[i].astype(float) @ data.site_xmat[site].reshape(3, 3).T
        for p in pts:
            if sc.ngeom >= sc.maxgeom:
                break
            mujoco.mjv_initGeom(
                sc.geoms[sc.ngeom],
                mujoco.mjtGeom.mjGEOM_SPHERE,
                np.array([0.012, 0, 0]),
                p,
                np.eye(3).flatten(),
                np.array([1.0, 0.55, 0.0, 1.0], dtype=np.float32),
            )
            sc.ngeom += 1
    out.write(renderer.render().tobytes())
out.flush()
print(f'{len(range(0, n, args.every))} frames', file=sys.stderr)
