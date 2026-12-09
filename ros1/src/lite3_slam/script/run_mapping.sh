#!/bin/bash
# mapping stack. ~/lite_cog/slam and ~/lite_cog/nav both contain fast_gicp / ndt_omp: never source both.
export PATH=/usr/bin:$PATH
HERE="$(cd "$(dirname "$0")/.." && pwd)"
source /opt/ros/noetic/setup.bash
source "$HOME/lite_cog/slam/devel/setup.bash"
exec roslaunch "$HERE/launch/mapping.launch" "$@"
