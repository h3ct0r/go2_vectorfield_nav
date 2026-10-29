#!/usr/bin/env bash
# Import the workspace sources (go2_vf_nav.repos). The private firmware repository comes over
# SSH with the deploy key the workflow loads into an agent; that key grants access to that
# repository only, so the public vectorfield_nav2 comes over HTTPS.
set -euo pipefail
git config --global url."https://github.com/h3ct0r/vectorfield_nav2.git".insteadOf \
    "git@github.com:h3ct0r/vectorfield_nav2.git"
# vcstool still imports pkg_resources, which setuptools 80 and later no longer ship
venv="${RUNNER_TEMP:-/tmp}/vcstool"
python3 -m venv "$venv"
"$venv/bin/pip" install --quiet vcstool "setuptools<80"
"$venv/bin/vcs" import src < go2_vf_nav.repos
