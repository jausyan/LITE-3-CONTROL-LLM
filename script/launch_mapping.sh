#!/bin/bash
# SLAM mapping + velocity gate. Drive with script/teleop.sh. args: rviz:=true
. "$(dirname "$0")/env.sh"
ros2 launch lite3_bringup bringup.launch.py mode:=mapping "$@"
