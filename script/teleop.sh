#!/bin/bash
# keyboard teleop through the gate (publishes /cmd_vel)
. "$(dirname "$0")/env.sh" >/dev/null
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.2 -p turn:=0.4
