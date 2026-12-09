#!/bin/bash
# 1 m forward test.
#   script/forward_test.sh            DRY RUN: logs the sequence, sends nothing to the robot
#   script/forward_test.sh execute    robot MOVES 1 m forward at 0.2 m/s (stand it up, clear 2 m ahead, hold the e-stop)
#   extra roslaunch args: script/forward_test.sh execute distance:=0.5 rotate_deg:=90
. "$(dirname "$0")/env.sh"
EXEC=false
if [ "$1" = "execute" ]; then EXEC=true; shift; fi
roslaunch lite3_sequence forward_test.launch execute:=$EXEC "$@"
