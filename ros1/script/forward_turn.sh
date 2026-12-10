#!/bin/bash
# Motion control program: move forward, then rotate in place (90 deg by default).
#   script/forward_turn.sh                          DRY RUN (no motion, simulated odometry)
#   script/forward_turn.sh execute                  robot MOVES: 1 m forward, then 90 deg left
#   script/forward_turn.sh execute distance:=0.5 angle:=-90 speed:=0.15
#   script/forward_turn.sh execute auto_mode:=true    # if the robot ignores velocity
# Positive angle = left / counter-clockwise.  Hold the e-stop, keep 2 m clear.
. "$(dirname "$0")/env.sh"

EXEC=false
if [ "$1" = "execute" ]; then EXEC=true; shift; fi

ANGLE=90
ARGS=()
for a in "$@"; do
  case "$a" in
    angle:=*|rotate:=*) ANGLE="${a#*:=}" ;;
    *) ARGS+=("$a") ;;
  esac
done

exec roslaunch lite3_sequence forward_turn.launch execute:=$EXEC angle_deg:=$ANGLE "${ARGS[@]}"
