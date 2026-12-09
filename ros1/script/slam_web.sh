#!/bin/bash
# Start the SLAM peripherals (only the ones not already running) and the web bridge.
# Mapping / localization are then started from the web GUI. Stop with Ctrl-C (this also stops what the GUI started).
#   script/slam_web.sh            -> http://<robot>:8088
#   script/slam_web.sh port:=8090 token:=secret
export PATH=/usr/bin:$PATH
WS="$(cd "$(dirname "$0")/.." && pwd)"
source /opt/ros/noetic/setup.bash
source "$HOME/lite_cog/drivers/leishen_ws/devel/setup.bash"      # lslidar_driver
source "$HOME/lite_cog/transfer/devel/setup.bash"                # message_transformer
source "$WS/devel/setup.bash"                                    # lite3_slam, lite3_bridge

NODES=$(rosnode list 2>/dev/null)
LIDAR=true;       echo "$NODES" | grep -q "/lslidar_driver_node" && LIDAR=false
TRANSFORMER=true; echo "$NODES" | grep -q "/qnx2ros" && TRANSFORMER=false
echo "[slam_web] lidar driver: $([ $LIDAR = true ] && echo START || echo 'already running')"
echo "[slam_web] message_transformer: $([ $TRANSFORMER = true ] && echo START || echo 'already running')"
exec roslaunch lite3_slam slam_web.launch lidar:=$LIDAR transformer:=$TRANSFORMER "$@"
