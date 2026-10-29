#!/usr/bin/env bash
# Import the workspace sources (go2_vf_nav.repos). The private firmware repository comes over
# SSH with the deploy key the workflow loads into an agent; that key grants access to that
# repository only, so the public vectorfield_nav2 comes over HTTPS.
set -euo pipefail
git config --global url."https://github.com/h3ct0r/vectorfield_nav2.git".insteadOf \
    "git@github.com:h3ct0r/vectorfield_nav2.git"
pipx install vcstool > /dev/null
vcs import src < go2_vf_nav.repos
