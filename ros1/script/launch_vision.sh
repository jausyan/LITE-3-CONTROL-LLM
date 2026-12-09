#!/bin/bash
# RTSP camera -> vision_lite3. Set model_path / class_names in src/lite3_vision/config/vision_lite3.yaml first.
. "$(dirname "$0")/env.sh"
roslaunch lite3_vision vision.launch "$@"
