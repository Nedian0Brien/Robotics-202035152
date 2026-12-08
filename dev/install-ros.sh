#!/usr/bin/env bash
set -euo pipefail

source /etc/os-release
if [[ "$ID" != ubuntu || "$VERSION_ID" != 24.04 ]]; then
    echo "Ubuntu 24.04가 필요합니다." >&2
    exit 1
fi
sudo_cmd=()
if [[ $(id -u) -ne 0 ]]; then sudo_cmd=(sudo); fi
"${sudo_cmd[@]}" apt-get update
"${sudo_cmd[@]}" apt-get install -y curl ca-certificates software-properties-common
"${sudo_cmd[@]}" add-apt-repository -y universe
curl -fL -o /tmp/ros2-apt-source.deb \
    https://github.com/ros-infrastructure/ros-apt-source/releases/download/1.3.0/ros2-apt-source_1.3.0.noble_all.deb
"${sudo_cmd[@]}" dpkg -i /tmp/ros2-apt-source.deb
"${sudo_cmd[@]}" apt-get update
"${sudo_cmd[@]}" apt-get install -y ros-jazzy-desktop
bash "$(dirname "$0")/install-deps.sh"
