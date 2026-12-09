#!/bin/bash
# usage: script/place.sh init [x y yaw]      set /initialpose (default 0 0 0)
#        script/place.sh save <name>         save the current map pose to config/places.yaml
#        script/place.sh go <name> [name..] [_repeat:=3]   send move_base goals to saved places
. "$(dirname "$0")/env.sh" >/dev/null
cmd=$1; shift
F="_places_file:=$LITE3_WS/config/places.yaml"
case $cmd in
  init) rosrun lite3_nav set_initial_pose "$@" ;;
  save) rosrun lite3_nav save_place "$@" $F ;;
  go)   rosrun lite3_nav go_to_place "$@" $F ;;
  *) sed -n 2,5p "$0" ;;
esac
