#!/bin/bash
# usage: run_peripherals.sh lidar:=true transformer:=true
export PATH=/usr/bin:$PATH
HERE="$(cd "$(dirname "$0")/.." && pwd)"
source /opt/ros/noetic/setup.bash
source "$HOME/lite_cog/drivers/leishen_ws/devel/setup.bash"
source "$HOME/lite_cog/transfer/devel/setup.bash"
exec roslaunch "$HERE/launch/peripherals.launch" "$@"
