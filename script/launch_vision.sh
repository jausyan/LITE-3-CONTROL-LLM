#!/bin/bash
# vision_lite3 node. args: params:=/path/vision.yaml  (set model_path in config/vision_lite3.yaml first)
. "$(dirname "$0")/env.sh"
ros2 launch lite3_vision vision.launch.py "$@"
