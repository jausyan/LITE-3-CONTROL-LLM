#!/bin/bash
export PATH=/usr/bin:$PATH
. "$(dirname "$0")/env.sh"
ros2 launch lite3_bringup bringup.launch.py "$@"
