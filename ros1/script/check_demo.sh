#!/bin/bash
# Pre-demo checks. Run on the robot, after `source ~/lite3_ws/script/env.sh`.
#   script/check_demo.sh            target = apple
#   script/check_demo.sh bottle
# Checks the files (places, route, map, YOLO model, target class) and the live
# ROS topics. Does not move the robot. Exit code 1 if something is missing.
. "$(dirname "$0")/env.sh" >/dev/null

TARGET="${1:-apple}"
PYTHON="${PYTHON:-python3}"          # must have PyYAML, like the mission node
FAIL=0
ok()   { printf '  [ok]   %s\n' "$*"; }
bad()  { printf '  [FAIL] %s\n' "$*"; FAIL=$((FAIL + 1)); }
warn() { printf '  [warn] %s\n' "$*"; }

echo "[check] workspace $LITE3_WS, target '$TARGET'"

# ---------------------------------------------------------------- files
"$PYTHON" - "$LITE3_WS" "$TARGET" <<'PY'
import os, sys

try:
    import yaml
except Exception as e:                                       # noqa: BLE001
    print('  [FAIL] python3-yaml is not installed: %s' % e)
    sys.exit(1)

ws, target = sys.argv[1], sys.argv[2]
fail = 0
def ok(m): print('  [ok]   ' + m)
def bad(m):
    global fail
    fail += 1
    print('  [FAIL] ' + m)
def warn(m): print('  [warn] ' + m)

def load(path):
    try:
        with open(path) as f:
            return yaml.safe_load(f) or {}
    except Exception as e:                                   # noqa: BLE001
        bad('%s: %s' % (os.path.relpath(path, ws), e))
        return {}

places_path = os.path.join(ws, 'config', 'places.yaml')
places = load(places_path).get('places') or {}
if len(places) >= 3:
    ok('places: %d (%s)' % (len(places), ', '.join(sorted(places))))
else:
    bad('places: %d, need >= 3 in config/places.yaml (script/place.sh save <name>)'
        % len(places))

route_path = os.path.join(ws, 'config', 'route.yaml')
route = load(route_path).get('route') or []
if not route:
    bad('route: empty or missing config/route.yaml')
else:
    missing = [n for n in route if n not in places]
    if missing:
        bad('route names missing from places.yaml: ' + ', '.join(missing))
    else:
        ok('route: ' + ' -> '.join(route))

maps_dir = os.path.join(ws, 'maps')
maps = []
if os.path.isdir(maps_dir):
    for name in sorted(os.listdir(maps_dir)):
        base = os.path.join(maps_dir, name, name)
        if os.path.exists(base + '.yaml') and os.path.exists(base + '.pgm'):
            maps.append(name)
if maps:
    ok('maps: ' + ', '.join(maps))
else:
    warn('no map with .pgm + .yaml in maps/ (only needed at run time)')

cfg_path = os.path.join(ws, 'src', 'lite3_vision', 'config', 'vision_lite3.yaml')
cfg = load(cfg_path)
model = str(cfg.get('model_path') or '')
names = [str(n) for n in (cfg.get('class_names') or [])]
sizes = list(cfg.get('object_size_m') or [])
if not model:
    bad('vision model_path is empty (copy the ONNX and set it in vision_lite3.yaml)')
elif not os.path.exists(model):
    bad('vision model_path does not exist: ' + model)
else:
    ok('vision model: ' + model)

if target not in names:
    bad("target '%s' is not in class_names" % target)
elif target in names:
    i = names.index(target)
    size = float(sizes[i]) if i < len(sizes) else 0.0
    if size <= 0.0:
        bad("target '%s' has object_size_m = 0 (class disabled)" % target)
    else:
        ok("target '%s': index %d, size %.2f m" % (target, i, size))

sys.exit(min(fail, 100))
PY
PY_STATUS=$?
[ "$PY_STATUS" -ne 0 ] && FAIL=$((FAIL + PY_STATUS))

# ---------------------------------------------------------------- live ROS
if ! command -v rostopic >/dev/null 2>&1; then
  warn 'rostopic not found: source /opt/ros/noetic/setup.bash'
elif ! timeout 3 rostopic list >/dev/null 2>&1; then
  warn 'roscore/master is not reachable: start the robot bring-up first'
else
  TOPICS=$(timeout 5 rostopic list 2>/dev/null)
  need() { echo "$TOPICS" | grep -qx "$1" && ok "topic $1" || bad "topic $1 is missing"; }
  need /odom
  need /vision_lite3/detections
  need "/vision_lite3/confirmed/$(echo "$TARGET" | tr ' ' '_')"
  echo "$TOPICS" | grep -qx /cmd_vel \
    && ok 'topic /cmd_vel' \
    || warn '/cmd_vel is not advertised yet (move_base may advertise it when a goal starts)'
  echo "$TOPICS" | grep -q '^/move_base/goal$' \
    && ok 'move_base action server' \
    || bad 'move_base is not running (start localization + navigation)'
fi

echo
if [ "$FAIL" -eq 0 ]; then
  echo "[check] OK - ready for the mission"
else
  echo "[check] $FAIL problem(s) - fix them before the demo"
fi
exit $((FAIL > 0))
