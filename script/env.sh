export PATH=/usr/bin:$PATH
# source this: . script/env.sh
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export LITE3_WS="$WS"
source /opt/ros/${ROS_DISTRO:-humble}/setup.bash
[ -f "$WS/install/setup.bash" ] && source "$WS/install/setup.bash"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"   # TBD: set to the Lite3 domain
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
echo "[env] ROS_DISTRO=$ROS_DISTRO ROS_DOMAIN_ID=$ROS_DOMAIN_ID"
