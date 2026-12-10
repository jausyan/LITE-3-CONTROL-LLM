#!/bin/bash
# Autonomous search mission (lite3_mission FSM).
#   script/mission.sh                          SIMULATION: no motion, no robot needed
#   script/mission.sh execute                  real run (robot MOVES, hold the e-stop)
#   script/mission.sh execute target:=bottle   choose the target class
#   script/mission.sh execute places:=p1,p2    choose/order the places
#   script/mission.sh execute cmd_topic:=/lite3/cmd_vel_in   if the velocity gate runs
#   script/mission.sh sim sim_found:=p2 sim_nav_fail:=p3      rehearse failures
. "$(dirname "$0")/env.sh"

EXEC=false
case "${1:-}" in
  execute) EXEC=true; shift ;;
  sim) shift ;;
esac

exec roslaunch lite3_mission mission.launch execute:=$EXEC \
  places_file:="$LITE3_WS/config/places.yaml" "$@"
