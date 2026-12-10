#!/bin/bash
# Record the whole mission run into bags/<name>.bag (deliverable).
#   script/record_bag.sh            -> bags/demo.bag
#   script/record_bag.sh demo_found -> bags/demo_found.bag
#   BAG_IMAGE=1 script/record_bag.sh   also record /vision_lite3/image (large)
. "$(dirname "$0")/env.sh"

NAME="${1:-demo}"
mkdir -p "$LITE3_WS/bags"

TOPICS=(/tf /tf_static /odom /amcl_pose /cmd_vel /scan
        /move_base/status
        /vision_lite3/detections
        /mission/state /mission/result)
# per-class topics exist as /vision_lite3/confirmed/<class>; the confidence in
# /mission/result and the boxes in /vision_lite3/detections are enough for the bag.
if [ "${BAG_IMAGE:-0}" = "1" ]; then
  TOPICS+=(/vision_lite3/image)
fi

echo "[bag] writing $LITE3_WS/bags/$NAME.bag"
exec rosbag record -O "$LITE3_WS/bags/$NAME.bag" "${TOPICS[@]}"
