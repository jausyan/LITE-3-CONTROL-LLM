#!/bin/bash
# build on the robot; nice + 4 jobs so navigation keeps running smoothly
export PATH=/usr/bin:$PATH
WS="$(cd "$(dirname "$0")/.." && pwd)"
source /opt/ros/noetic/setup.bash
source "$HOME/lite_cog/transfer/devel/setup.bash"
cd "$WS" && nice -n 10 catkin_make -j4 -DCMAKE_BUILD_TYPE=Release "$@"
