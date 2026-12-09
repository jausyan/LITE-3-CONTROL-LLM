#!/bin/bash
# Phase 0.2/0.3: list topics and measure rate + type of the important ones.
# usage: script/check_robot.sh [topic ...]   (default: /cmd_vel_out odom scan camera guesses)
. "$(dirname "$0")/env.sh" >/dev/null
echo "== nodes";  ros2 node list
echo "== topics"; ros2 topic list -t
TOPICS=("$@")
if [ ${#TOPICS[@]} -eq 0 ]; then
  TOPICS=($(ros2 topic list | grep -Ei 'odom|scan|lidar|point|image|camera|imu|cmd_vel|joint|state'))
fi
for t in "${TOPICS[@]}"; do
  echo "== $t"
  ros2 topic info "$t" | sed -n 1,3p
  timeout 3 ros2 topic hz "$t" 2>&1 | tail -n 2
done
