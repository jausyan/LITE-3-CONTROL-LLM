#!/bin/bash
# usage: run_localization.sh <map_dir> <map_name> [roslaunch args]
export PATH=/usr/bin:$PATH
HERE="$(cd "$(dirname "$0")/.." && pwd)"
source /opt/ros/noetic/setup.bash
source "$HOME/lite_cog/nav/devel/setup.bash"
# lite3_nav (set_initial_pose, used by localization.launch) is built here
[ -f "$HOME/lite3_ws/devel/setup.bash" ] && source "$HOME/lite3_ws/devel/setup.bash"
MAP_DIR=$1; MAP_NAME=$2; shift 2
exec roslaunch "$HERE/launch/localization.launch" map_dir:="$MAP_DIR" map_name:="$MAP_NAME" "$@"
