#!/bin/bash
# Navigation control program: drive the robot along config/route.yaml.
#   script/navigate_route.sh                 use $LITE3_WS/config/route.yaml
#   script/navigate_route.sh my_route.yaml   use another route file
# Needs localization + move_base running (script/slam_web.sh -> Start localization).
# Points are saved with: script/place.sh save <name>
. "$(dirname "$0")/env.sh"

ROUTE="${1:-$LITE3_WS/config/route.yaml}"

exec rosrun lite3_nav navigate_route \
  _route_file:="$ROUTE" \
  _places_file:="$LITE3_WS/config/places.yaml"
