#!/bin/bash
# copy ros1/ to the robot (~/lite3_ws) and optionally build there.
#   export SSHPASS='<password>'   (or use an ssh key)      never write the password into this repo
#   script/sync_robot.sh          copy only
#   script/sync_robot.sh build    copy + catkin_make on the robot
HOST=${ROBOT:-ysc@192.168.200.42}
DST=${ROBOT_WS:-lite3_ws}
HERE="$(cd "$(dirname "$0")/.." && pwd)"
if [ -n "$SSHPASS" ]; then PRE="sshpass -e"; else PRE=""; fi

$PRE ssh "$HOST" "mkdir -p ~/$DST"
$PRE rsync -az --delete -e ssh --exclude build --exclude devel --exclude config/places.yaml \
  "$HERE/src" "$HERE/script" "$HERE/config" "$HOST:$DST/"
if [ "$1" = "build" ]; then $PRE ssh "$HOST" "~/$DST/script/build.sh"; fi
