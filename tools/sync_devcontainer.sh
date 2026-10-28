#!/usr/bin/env bash
# Re-copies the devcontainer runtime files this project vendors from
# h3ct0r/ros2_devcontainer_docker_compose, at one pinned commit.
#
#   tools/sync_devcontainer.sh [ref]     # default: the sha in tools/DEVCONTAINER_UPSTREAM
#
# Only the files listed in SYNCED are copied verbatim (they carry no project-specific
# settings; everything project-specific lives in .env, compose.yaml, docker/ and
# .devcontainer/jazzy/devcontainer.json, which this script never touches). The commit and the
# list are recorded in tools/DEVCONTAINER_UPSTREAM, so `git diff` after a sync shows exactly
# what changed upstream. Review that diff before committing: dev.sh writes .env and selects
# the compose overlays, so an upstream change there can change how the container starts.
set -euo pipefail

UPSTREAM_URL=${UPSTREAM_URL:-https://github.com/h3ct0r/ros2_devcontainer_docker_compose.git}
SYNCED=(
    dev.sh
    .devcontainer/initialize.sh
    compose/devices.yaml
    compose/gpu-jetson.yaml
    compose/gpu-nvidia.yaml
    compose/host-pid.yaml
    compose/macos.yaml
    compose/net-bridge.yaml
    compose/net-host.yaml
    compose/platform.yaml
    compose/rootless.yaml
    compose/x11-host.yaml
)

cd "$(dirname "$0")/.."
record=tools/DEVCONTAINER_UPSTREAM
ref=${1:-$(sed -n 's/^commit: //p' "$record")}
[ -n "$ref" ] || { echo "sync_devcontainer.sh: no ref given and none recorded in $record" >&2; exit 1; }

tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
# A local checkout next to this repo saves the clone (and works offline)
if [ -d "${UPSTREAM_DIR:-../ros2_devcontainer_docker_compose}/.git" ]; then
    git clone -q --no-checkout "${UPSTREAM_DIR:-../ros2_devcontainer_docker_compose}" "$tmp/upstream"
else
    git clone -q --no-checkout "$UPSTREAM_URL" "$tmp/upstream"
fi
git -C "$tmp/upstream" checkout -q "$ref"
sha=$(git -C "$tmp/upstream" rev-parse HEAD)

for file in "${SYNCED[@]}"; do
    mkdir -p "$(dirname "$file")"
    cp "$tmp/upstream/$file" "$file"
done
chmod +x dev.sh .devcontainer/initialize.sh
# One host-specific bind that upstream still carries (a log directory of one machine); an
# empty "volumes:" left behind is invalid compose, so it goes too
awk '
    /\/var\/log\/val_logger/ { next }
    /^    volumes:$/ { held = $0; next }
    held != "" { if ($0 !~ /^      -/) { held = "" } else { print held; held = "" } }
    { print }
' compose/macos.yaml > compose/macos.yaml.tmp && mv compose/macos.yaml.tmp compose/macos.yaml

{
    echo "# Written by tools/sync_devcontainer.sh: the upstream commit and the files copied verbatim."
    echo "repository: $UPSTREAM_URL"
    echo "commit: $sha"
    echo "files:"
    printf '  - %s\n' "${SYNCED[@]}"
} > "$record"
echo "sync_devcontainer.sh: synced ${#SYNCED[@]} files at $sha; review with: git status; git diff"
