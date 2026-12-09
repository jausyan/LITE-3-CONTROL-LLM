#!/bin/bash
export PATH=/usr/bin:$PATH   # a venv python (e.g. platformio) breaks rosidl
cd "$(dirname "$0")/.." && source /opt/ros/${ROS_DISTRO:-humble}/setup.bash
colcon build --symlink-install "$@"
