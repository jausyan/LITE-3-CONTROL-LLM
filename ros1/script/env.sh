# source this on the robot: . script/env.sh
export PATH=/usr/bin:$PATH          # keep conda/venv python out of catkin
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export LITE3_WS="$WS"
source /opt/ros/noetic/setup.bash
[ -f "$HOME/lite_cog/transfer/devel/setup.bash" ] && source "$HOME/lite_cog/transfer/devel/setup.bash"   # message_transformer (SimpleCMD)
[ -f "$WS/devel/setup.bash" ] && source "$WS/devel/setup.bash"
echo "[env] ROS_DISTRO=$ROS_DISTRO ROS_MASTER_URI=${ROS_MASTER_URI:-http://localhost:11311} WS=$WS"
