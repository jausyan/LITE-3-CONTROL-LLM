#!/bin/bash
# unit tests only (pure computation, never touches the robot): sequence logic, solvePnP, decode
export PATH=/usr/bin:$PATH
. "$(dirname "$0")/env.sh" >/dev/null
cd "$LITE3_WS" && nice -n 10 catkin_make -j4 tests >/dev/null 2>&1 || { echo "tests failed to build"; exit 1; }
for t in lite3_sequence/test_control lite3_vision/test_vision; do
  echo "== $t"; ./devel/lib/$t 2>&1 | grep -E "^\[ +(OK|FAILED|PASSED) +\]|tests ran"
done
