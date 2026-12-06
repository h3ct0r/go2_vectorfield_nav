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
"""Record the live part of a documentation clip: RViz's frames to stdout, the robot's state to a file.

    python3 docs/tools/record_live.py <states.npz> [--fps 10] [--max 300] [--dots] > rviz.rgb

Run it next to a running sim.launch.py, on the display RViz is on ($DISPLAY). Every 1/fps s, until
the file /tmp/stop_rec exists or --max s pass, it grabs RViz's 3D view (a 4:3 crop, 720 x 540
rgb24 frames to stdout) and logs the robot's pose and joints (/odom, /joint_states) and, with
--dots, the rear lidar's cloud. render_states.py renders the simulation's view from the log
afterwards: offscreen rendering without a GPU takes ~120 ms a frame, too slow to keep up live.
"""

import argparse
import os
import sys
import time

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from PIL import Image
from sensor_msgs.msg import JointState, PointCloud2
from sensor_msgs_py import point_cloud2
from Xlib import X, display

ap = argparse.ArgumentParser()
ap.add_argument('states')
ap.add_argument('--fps', type=float, default=10.0)
ap.add_argument('--max', type=float, default=300.0)
ap.add_argument('--dots', action='store_true')
args = ap.parse_args()

W, H = 720, 540
state = {'pose': None, 'joints': {}, 'cloud': None}


def on_odom(m):
    """Keep the robot's pose."""
    q, v = m.pose.pose.orientation, m.pose.pose.position
    state['pose'] = (v.x, v.y, v.z, q.w, q.x, q.y, q.z)


def on_joints(m):
    """Keep the joint positions."""
    state['joints'].update(zip(m.name, m.position, strict=True))


def on_cloud(m):
    """Keep up to 700 points of the rear lidar's cloud."""
    pts = np.array([(p[0], p[1], p[2]) for p in point_cloud2.read_points(m, ('x', 'y', 'z'))], dtype=np.float32)
    state['cloud'] = pts.reshape(-1, 3)[:: max(1, len(pts) // 700)]


rclpy.init()
node = rclpy.create_node('record_live')
node.create_subscription(Odometry, '/odom', on_odom, 10)
node.create_subscription(JointState, '/joint_states', on_joints, 10)
if args.dots:
    node.create_subscription(PointCloud2, '/lidar_rear/points', on_cloud, 5)

xd = display.Display(os.environ.get('DISPLAY', ':1'))
root = xd.screen().root


def find(w):
    """Return the RViz window under w, or None."""
    try:
        name = w.get_wm_name()
        if isinstance(name, str) and 'RViz' in name:
            return w
        for c in w.query_tree().children:
            r = find(c)
            if r is not None:
                return r
    except Exception:
        return None
    return None


win = None
for _ in range(100):
    win = find(root)
    if win is not None:
        break
    time.sleep(0.2)
if win is None:
    sys.exit('no RViz window on :1')
g, at = win.get_geometry(), win.translate_coords(root, 0, 0)
wx, wy = -at.x, -at.y
sg = root.get_geometry()
# RViz's 3D view: inside the window's thin left edge, below its menu and tool bars, above its status bar
left_x, right_x = max(wx + 16, 0), min(wx + g.width, sg.width)
top, bottom = max(wy + 64, 0), min(wy + g.height - 30, sg.height)
cw = right_x - left_x
ch = min(int(cw * 3 / 4), bottom - top)
cw = int(ch * 4 / 3)
cx, cy = left_x + (right_x - left_x - cw) // 2, top + (bottom - top - ch) // 2

out = sys.stdout.buffer
times, poses, joints, clouds = [], [], [], []
period = 1.0 / args.fps
start = time.monotonic()
next_t = start
while time.monotonic() - start < args.max and not os.path.exists('/tmp/stop_rec'):
    while time.monotonic() < next_t:
        rclpy.spin_once(node, timeout_sec=max(0.0, min(0.01, next_t - time.monotonic())))
    next_t += period
    if state['pose'] is None:
        continue
    raw = root.get_image(cx, cy, cw, ch, X.ZPixmap, 0xFFFFFFFF).data
    out.write(Image.frombytes('RGB', (cw, ch), raw, 'raw', 'BGRX').resize((W, H), Image.BILINEAR).tobytes())
    times.append(time.monotonic() - start)
    poses.append(state['pose'])
    joints.append(dict(state['joints']))
    clouds.append(state['cloud'])
out.flush()
names = sorted({n for j in joints for n in j})
np.savez_compressed(
    args.states,
    t=np.array(times),
    pose=np.array(poses),
    joint_names=np.array(names),
    joints=np.array([[j.get(n, np.nan) for n in names] for j in joints]),
    clouds=np.array(clouds, dtype=object),
)
print(f'{len(times)} frames in {times[-1] if times else 0:.1f} s', file=sys.stderr)
