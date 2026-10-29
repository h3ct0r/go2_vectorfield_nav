#!/usr/bin/env bash
# GitHub-hosted runners ship toolchains this project never uses (.NET, Android, Haskell, Swift,
# CodeQL). The project image is about 12 GB unpacked, more than a runner has free by default.
set -euo pipefail
df -h /
sudo rm -rf /usr/share/dotnet /usr/local/lib/android /opt/ghc /usr/local/.ghcup /usr/share/swift \
    /usr/local/share/boost /opt/hostedtoolcache/CodeQL
sudo docker image prune --all --force > /dev/null
df -h /
