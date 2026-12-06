#!/bin/bash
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

# Join a clip's two recordings (render_states.py's simulation view and record_live.py's RViz view,
# 720x540 at 10 fps, frame for frame) side by side, labelled and sped up, into the site's media:
#
#   docs/tools/make_clip.sh <sim.mp4> <rviz.mp4> <speed> docs/_static/media/<name> [start_s] [end_s]
#     -> <name>.mp4 (1280x480, H.264, 25 fps) and its poster <name>.jpg
#
# CRF (default 31) and FPS (default 25) trade size for quality. Needs ffmpeg with libx264.
set -euo pipefail
[ $# -ge 4 ] || { sed -n '16,22p' "$0"; exit 2; }
sim=$1 rviz=$2 speed=$3 out=$4 start=${5:-0} end=${6:-}
font=${FONT:-/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf}
trim="trim=start=$start${end:+:end=$end},setpts=PTS-STARTPTS"
label() {
  echo "drawtext=fontfile=$font:text='$1':x=$2:y=14:fontsize=19:fontcolor=white:box=1:boxcolor=black@0.55:boxborderw=8"
}
# RViz's capture keeps a few pixels of the window's edge on the right: crop them
ffmpeg -loglevel error -y -i "$sim" -i "$rviz" -filter_complex "
  [0:v]$trim[a];
  [1:v]$trim,crop=704:528:0:6,scale=720:540[b];
  [a][b]hstack=inputs=2,$(label 'Simulation (MuJoCo)' 14),$(label 'Nav2 in RViz' 734),$(label "${speed}×" 'w-tw-14'),
  setpts=PTS/$speed,fps=${FPS:-25},scale=1280:480:flags=lanczos[v]" \
  -map '[v]' -an -c:v libx264 -preset slow -crf "${CRF:-31}" -pix_fmt yuv420p -movflags +faststart "$out.mp4"
duration=$(ffprobe -v error -show_entries format=duration -of csv=p=0 "$out.mp4")
ffmpeg -loglevel error -y -ss "$(awk -v d="$duration" 'BEGIN { print d * 0.45 }')" -i "$out.mp4" -frames:v 1 -q:v 3 "$out.jpg"
printf '%s.mp4: %.1f s, %s kB\n' "$out" "$duration" "$(($(stat -c %s "$out.mp4") / 1024))"
