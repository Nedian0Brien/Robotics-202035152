#!/usr/bin/env bash
set -euo pipefail

# ROS2 Jazzy가 설치된 Ubuntu 24.04에서 실행
if [[ ! -f /opt/ros/jazzy/setup.bash ]]; then
    echo "ROS2 Jazzy를 먼저 설치하세요." >&2
    exit 1
fi
sudo_cmd=()
if [[ $(id -u) -ne 0 ]]; then sudo_cmd=(sudo); fi
"${sudo_cmd[@]}" apt-get update
"${sudo_cmd[@]}" apt-get install -y --no-install-recommends \
    build-essential git python3-colcon-common-extensions python3-rosdep \
    python3-vcstool libcurl4-openssl-dev \
    ros-jazzy-tf2-ros ros-jazzy-tf2-tools ros-jazzy-tf-transformations \
    ros-jazzy-rmw-cyclonedds-cpp ros-jazzy-turtlebot3-gazebo \
    ros-jazzy-turtlebot3-description ros-jazzy-turtlebot3-teleop \
    ros-jazzy-ros-gz ros-jazzy-rviz2 ros-jazzy-slam-toolbox \
    ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
    ros-jazzy-robot-localization ros-jazzy-teleop-twist-keyboard
