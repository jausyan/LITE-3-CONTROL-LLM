#!/bin/bash
# publish a video file or webcam index as /camera/image_raw (test vision off the robot)
# usage: script/fake_camera.sh <video.mp4 | 0>
. "$(dirname "$0")/env.sh" >/dev/null
ros2 run lite3_vision image_source --ros-args -p source:="${1:-0}"
