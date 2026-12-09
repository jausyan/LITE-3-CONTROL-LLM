#!/bin/bash
# usage: save_map.sh <out_dir> <name>  -> <out_dir>/<name>.pcd (3D, for localization) + .pgm/.yaml (2D grid)
# The grid is despeckled by default (original kept as <name>.raw.pgm). Mapping must be running. Same two steps as ~/lite_cog/system/scripts/slam/save_map.sh.
export PATH=/usr/bin:$PATH
set -e
OUT=$1; NAME=$2
source /opt/ros/noetic/setup.bash
source "$HOME/lite_cog/slam/devel/setup.bash"
mkdir -p "$OUT"
rosservice call /hdl_graph_slam/save_map "utm: true
resolution: 0.05
destination: '$OUT/$NAME.pcd'"
rosrun map_server map_saver map:=/projected_map -f "$OUT/$NAME"
[ "${CLEAN:-1}" = 1 ] && "$(dirname "$0")/clean_map.sh" "$OUT/$NAME.pgm"   # CLEAN=0 keeps the raw grid
ls -l "$OUT"
