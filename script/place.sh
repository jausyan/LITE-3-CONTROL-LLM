#!/bin/bash
# usage: script/place.sh init [x y yaw]      set amcl initial pose (default 0 0 0)
#        script/place.sh save <name>         save current map pose to config/places.yaml
#        script/place.sh go <name> [name..] [-p repeat:=3]   navigate to places
. "$(dirname "$0")/env.sh" >/dev/null
cmd=$1; shift
F="places_file:=$LITE3_WS/config/places.yaml"
case $cmd in
  init) ros2 run lite3_nav set_initial_pose "$@" ;;
  save) ros2 run lite3_nav save_place "$@" --ros-args -p $F ;;
  go)
    names=(); extra=()
    while [ $# -gt 0 ]; do
      if [ "$1" = "-p" ]; then extra+=(-p "$2"); shift 2; else names+=("$1"); shift; fi
    done
    ros2 run lite3_nav go_to_place "${names[@]}" --ros-args -p $F "${extra[@]}" ;;
  *) sed -n 2,5p "$0" ;;
esac
