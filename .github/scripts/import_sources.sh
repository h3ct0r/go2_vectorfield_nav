#!/usr/bin/env bash
# Import the workspace sources (go2_vf_nav.repos). The private firmware repository comes over
# SSH with the deploy key the workflow loads into an agent; the public ones use HTTPS URLs in the
# .repos file, since that key grants access to the firmware repository only.
set -euo pipefail
# vcstool 0.3.0 (the image's version) still imports pkg_resources, which setuptools 80 and later
# no longer ship
venv="${RUNNER_TEMP:-/tmp}/vcstool"
python3 -m venv "$venv"
"$venv/bin/pip" install --quiet "vcstool==0.3.0" "setuptools<80"
"$venv/bin/vcs" import src < go2_vf_nav.repos
