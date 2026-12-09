#!/bin/bash
# usage: script/save_map.sh [name]   -> maps/<name>.pgm + .yaml
. "$(dirname "$0")/env.sh" >/dev/null
ros2 run nav2_map_server map_saver_cli -f "$LITE3_WS/maps/${1:-arena}"
