#!/bin/bash
# nav2 + amcl on a saved map + velocity gate. args: map:=/path/x.yaml rviz:=true
. "$(dirname "$0")/env.sh"
ros2 launch lite3_bringup bringup.launch.py mode:=navigation "$@"
