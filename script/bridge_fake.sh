#!/bin/bash
# the bridge with a pretend robot (no ROS): develop and try the GUI on this laptop.
# state is written to /tmp/lite3_fake_ws, not to the real workspace.
HERE="$(cd "$(dirname "$0")/.." && pwd)"
PYTHONPATH="$HERE/ros1/src/lite3_bridge/src" exec /usr/bin/python3 -m lite3_bridge.server --fake \
  --port "${1:-8088}" --host 127.0.0.1 --workspace /tmp/lite3_fake_ws
