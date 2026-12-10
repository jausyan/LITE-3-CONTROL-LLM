# LITE-3-CONTROL — autonomous object search with the Deep Robotics Lite3

**ROS 1 Noetic** catkin workspace for the Lite3 robot dog (3D LiDAR + camera).
Course assignment *Robot Bergerak (A)*, see `ref/ASSIGN.pdf`; demo in Tower 2.

The robot is started once and then does the whole mission on its own:

```
localize on a saved map  ->  drive to place 1..N  ->  turn in place and look
                         ->  signal + publish (class, place, confidence)
                         ->  next place  ->  summary
```

Everything runs **without the LLM and without the network**: the place list is a
file (`config/route.yaml` / `config/places.yaml`), so a failing Wi-Fi link cannot
break the demo.

> Status: the robot workspace is `ros1/` and it is built and smoke-tested on a
> fake robot. The map, waypoints, YOLO weights and the final run must be done on
> the real robot — see the checklist in §1 and the pre-demo checks in §11.
> Items still to verify on hardware are marked **(robot)**.

---

## 1. What the assignment requires (checklist)

| # | Requirement | How it is covered | Where |
|---|---|---|---|
| 1 | SLAM map saved as `.pgm` + `.yaml` | `hdl_graph_slam` → 2D grid → `map_saver` | `maps/<name>/` (§5) |
| 2 | Navigate with the ROS nav stack to **≥ 3 places**, poses in a waypoints file | `move_base` + `config/places.yaml`; the route is `config/route.yaml` | `lite3_nav`, §5–§6 |
| 3 | Search for an object at every place, explain the strategy | one full turn in place at each waypoint | `lite3_mission`, §8 |
| 4 | Signal when found **and** publish `(class, place, confidence)` | body wiggle + beep + `lite3_msgs/SearchResult` on `/mission/result` | `lite3_mission`, §8 |
| 5 | Fully autonomous, **explicit state machine** | one `MissionFSM` class, one handler per state | `lite3_mission/scripts/mission_fsm.py`, §8 |
| 6 | Failure handling: unreachable / timeout → record it, continue | `NAV_FAILED` (abort/reject/timeout), `NOT_FOUND` (empty place) | §8 |
| 7 | No false alarms: confirm over several frames | `vision_lite3` n-of-m (5 of 8) + 1 s hold + min confidence | `lite3_vision`, §9 |
| 8 | At least one place without the target → report "not found" | `NOT_FOUND` result per place, mission continues | §8 |
| 9 | Record a rosbag of the full run | `script/record_bag.sh` | §10 |
| 10 | Deliverables: repo + README, map + waypoints, video + bag, per-student report ≤ 6 pages | §10 table | `report/` |

The two individual control programs required from this student are §6
(route navigation) and §7 (forward + 90°).

---

## 2. Robot stack (what runs where)

```
        camera (RTSP) ──► image_source ──► vision_lite3 ──► /vision_lite3/detections
                                                     ├──► /vision_lite3/confirmed/<class>
                                                     └──► /vision_lite3/image

        3D LiDAR ──► hdl_graph_slam / hdl_localization (map -> base_link)
                 └─► map_server + move_base + TEB ──► move_base action

  mission_fsm ──► move_base goal per place
              ├──► /cmd_vel (turn in place while scanning)
              ├──► /mission/state, /mission/result
              └──► body wiggle + beep on FOUND

  forward_test / navigate_route ──► /lite3/cmd_vel_in ──► cmd_vel_gate ──► /cmd_vel
```

The Lite3 Jetson runs ROS 1 Noetic. The heavy SLAM/navigation workspaces
(`~/lite_cog/slam`, `~/lite_cog/nav`) are launched by the wrapper scripts in
`lite3_slam/script/`; this repository contains the mission, vision, motion,
navigation-client and web-bridge packages.

### Packages (`ros1/src/`)

| Package | Job |
|---|---|
| `lite3_msgs` | `Detection`, `DetectionArray`, `SearchResult` |
| `lite3_driver` | `cmd_vel_gate`: `/lite3/cmd_vel_in` → limits → `/cmd_vel` (→ `ros2qnx` → UDP → motion host) |
| `lite3_sequence` | motion functions (`moveTo`, `moveForward`, `rotateByDegree`, …) and the `forward_test` sequence |
| `lite3_nav` | place tools (`set_initial_pose`, `save_place`, `go_to_place`) and the route program `navigate_route` |
| `lite3_vision` | `image_source` (RTSP/file → `sensor_msgs/Image`) and `vision_lite3` (YOLO + solvePnP + n-of-m confirmation) |
| `lite3_mission` | autonomous search FSM, signal, results |
| `lite3_slam` | launch/script wrappers for mapping, localization, peripherals |
| `lite3_bridge` | HTTP/JSON bridge + web GUI for SLAM, map, waypoints and the 3D view |

---

## 3. Build and copy to the robot

The robot address defaults to `ysc@192.168.200.42`, workspace `~/lite3_ws`.
The SSH password is passed through the environment and is never stored:

```bash
export SSHPASS='<robot password>'
ros1/script/sync_robot.sh build          # rsync ros1/{src,script,config} + catkin_make on the robot
```

`sync_robot.sh` deliberately does **not** copy `config/places.yaml` (robot-local
waypoints) and does **not** copy `models/` (weights are copied by hand, §9).

On the robot, source the environment in every terminal:

```bash
source ~/lite3_ws/script/env.sh
```

Build by hand (if needed): `ros1/script/build.sh` (nice + `-j4`, so navigation
keeps running).

---

## 4. Quick demo run (four terminals on the robot)

| Terminal | Command | What it does |
|---|---|---|
| A | `script/slam_web.sh` | LiDAR + `message_transformer` + web bridge; mapping/localization are started from the GUI (or use the scripts below) |
| B | `script/launch_vision.sh` | RTSP camera → YOLO → confirmed topics |
| C | `script/record_bag.sh demo` | records the run into `bags/demo.bag` |
| D | `script/mission.sh execute target:=apple` | the autonomous mission (robot moves) |

Before D: localization is running on the saved map, the robot is standing, the
area is clear, and the e-stop is in hand.

Without the web GUI:

```bash
script/slam_web.sh                       # or start only the bridge/peripherals
# in the GUI: 1. Start SLAM -> Save map -> 2. Start localization
# or directly:
ros1/src/lite3_slam/script/run_mapping.sh
ros1/src/lite3_slam/script/run_localization.sh ~/lite3_ws/maps/arena arena
```

---

## 5. Map, waypoints and route

**Map (mapping run).** Start SLAM, drive the dog around the arena with teleop,
then save. The bridge button **Save map** runs
`lite3_slam/script/save_map.sh` and writes:

```
~/lite3_ws/maps/<name>/<name>.pcd    3D map for hdl_localization
~/lite3_ws/maps/<name>/<name>.pgm    2D grid (despeckled; raw kept as .raw.pgm)
~/lite3_ws/maps/<name>/<name>.yaml   map metadata (resolution, origin)
```

**Waypoints.** With localization running, park the robot on each floor mark and
save the pose (map frame, from `/odom` = `hdl_localization`):

```bash
script/place.sh init 0 0 0          # initial pose on the map (x y yaw); do it at the known start mark
script/place.sh save place1
script/place.sh save place2
script/place.sh save place3
cat config/places.yaml              # x, y, yaw per place
script/place.sh go place1 place2    # quick reachability test
```

`config/places.yaml` is robot-local (`sync_robot.sh` never overwrites it).
Copy it back to the repository when it is final, then commit it so the team and
the grader get the same waypoints:

```bash
sshpass -e scp ysc@192.168.200.42:~/lite3_ws/config/places.yaml ros1/config/places.yaml
```

**Route.** `config/route.yaml` is the ordered list used by the navigation
program and by the mission if you pass `places:=...`:

```yaml
route: [place1, place2, place3]
repeat: 1
nav_timeout_s: 90
```

---

## 6. Individual task 1 — navigate the robot along a route

Program: `lite3_nav/navigate_route` (`ros1/src/lite3_nav/src/navigate_route.cpp`).
It is a normal ROS node that reads an ordered route from YAML and sends one
`move_base` goal per place, reusing the same client as `go_to_place`.

```bash
script/navigate_route.sh                 # uses config/route.yaml
script/navigate_route.sh my_route.yaml   # another route file
```

Output is one line per goal plus a summary:

```
[1] place1     SUCCEEDED 12.4s
[1] place2     SUCCEEDED 18.1s
[1] place3     TIMEOUT   90.0s
FAIL (1 failed)
```

Exit code is non-zero if any goal failed, so it can be used in scripts/CI.
It refuses to start when a route name is missing from `places.yaml`, and it
prints exactly which names are missing. A failed goal (abort, reject, timeout)
is recorded and the program continues with the next place.

---

## 7. Individual task 2 — move forward, then rotate 90°

Program: `lite3_sequence/forward_turn.launch`, a thin wrapper over the existing
`forward_test` sequence (`moveForward` → `rotateByDegree`), so the motion
functions are not duplicated.

```bash
script/forward_turn.sh                                  # DRY RUN, sends nothing
script/forward_turn.sh execute                          # 1 m forward, then 90° left
script/forward_turn.sh execute distance:=0.5 angle:=-90 speed:=0.15
```

* positive `angle` = left / counter-clockwise, negative = right;
* default distance 1.0 m, speed 0.2 m/s, angle 90°;
* dry run integrates simulated odometry, so the full sequence can be tested off-robot;
* real run prints `WAIT_ODOM → COUNTDOWN → MOVE_TO → ROTATE → STOP` on
  `/lite3_sequence/state`, and aborts on a 30 s timeout, lost odometry
  (2 s silence) or moving away from the target;
* velocity goes through `cmd_vel_gate` (`/lite3/cmd_vel_in`, cap 0.4 m/s) and the
  heartbeat `0x21040001` is sent. AUTO_MODE is **not** sent by default (the
  current robot mode is kept). If the robot ignores the velocity, add
  `auto_mode:=true` — it sends `0x21010C03` (as in Group 1's `main.py`) before
  moving **(robot)**.

Motion functions live in `lite3_sequence/utils/control_.cpp` (`moveTo`,
`moveLocal`, `moveForward`, `rotateTo`, `rotateByDegree`); `src/forward_test.cpp`
is only the sequence.

---

## 8. Search mission (the graded part)

Node: `lite3_mission/scripts/mission_fsm.py` (Python/rospy). One explicit state
machine, one handler per state, each with its own loop at 20 Hz.

```
                    goal                       reached                scan done, nothing
  IDLE ──────────────────► NAVIGATE ──────────────────► SCAN ──────────────────────► NOT_FOUND ─┐
   ▲                          │ fail / timeout             │ target confirmed                  │
   │                          ▼                            ▼                                   │
   │                     NAV_FAILED ────────────────► SIGNAL ──► FOUND ───────────────────────┤
   │                          │                        │                                       │
   │                          └──────────► NEXT ◄───────┘                                       │
   └────────────────────────────── next place in the list, or DONE ◄────────────────────────────┘
```

Diagram: `ros1/src/lite3_mission/docs/fsm.{dot,png,svg}`.

| State | Does | Leaves when |
|---|---|---|
| `IDLE` | prints the plan, waits `start_delay_s` | time is up → `NAVIGATE` |
| `NAVIGATE` | sends a `move_base` goal for the place | `SUCCEEDED` → `SCAN`; abort/reject/timeout → `NAV_FAILED` |
| `SCAN` | turns one full circle in place | target confirmed + held `confirm_hold_s` → `SIGNAL`; full circle or `scan_timeout_s` → `NOT_FOUND` |
| `SIGNAL` | publishes `/mission/result` (`FOUND`), wiggles the body, beeps, pauses | → `NEXT` |
| `NEXT` | advances the index | more places → `NAVIGATE`; last → `DONE` |
| `DONE` | prints the summary | mission over |

**Search strategy and why.** The Lite3 camera is forward-facing with a narrow
field of view, so at each waypoint the robot turns in place once (~0.35 rad/s,
~18 s). One turn covers the place from a known, repeatable pose and needs no
extra navigation or approach; the assignment grades detection and reporting,
not grasping. The robot stops and signals as soon as the target is confirmed.

**No false alarms.** `vision_lite3` confirms a class only when it appears in
`confirm_n` of the last `confirm_m` frames (default 5 of 8). On top of that the
mission requires the confirmation to stay true for `confirm_hold_s` (1 s) and
the detection confidence to be at least `min_confidence` (0.5). A single frame
or a distractor can never produce `FOUND`.

**Results.** Every place ends with exactly one `lite3_msgs/SearchResult`:

```yaml
time stamp
string place
string object_class
float32 confidence
string status          # FOUND | NOT_FOUND | NAV_FAILED
geometry_msgs/Pose pose
```

Published on `/mission/result`; the mission always continues with the next
place. Optional CSV (one row per place, for the report): set
`results_file:=/home/ysc/lite3_ws/report/results.csv`.

**Run:**

```bash
# simulation: no motion, fake navigation and fake detections (works without places.yaml)
script/mission.sh sim places:=p1,p2,p3 sim_found:=p2 sim_nav_fail:=p3

# real run: all places from config/places.yaml, in name order
script/mission.sh execute

# real run: explicit target and order
script/mission.sh execute target:=bottle places:=place1,place2,place3

# if the velocity gate is running and /cmd_vel is not accepted:
script/mission.sh execute cmd_topic:=/lite3/cmd_vel_in
```

`execute:=false` is the default, so starting the node never moves the robot
until you say `execute`. `/mission/stop` (`std_msgs/Empty`) zeroes the velocity
and cancels the goal; Ctrl-C does the same.

**Configuration** (`lite3_mission/config/mission.yaml`): navigation/scan
timeouts, scan speed and angle, confirmation hold, minimum confidence, signal
(wiggle angles, beep command), simulation places, optional CSV.

**Failure handling:**

| Failure | What happens |
|---|---|
| place missing from the file | `NAV_FAILED`, next place |
| `move_base` aborts / rejects | `NAV_FAILED`, next place |
| `move_base` timeout (`nav_timeout_s`) | goal cancelled, `NAV_FAILED`, next place |
| no target after a full circle | `NOT_FOUND`, next place |
| one frame / distractor | ignored (n-of-m + hold + confidence) |
| vision node not running | all places `NOT_FOUND` + warning in the log |
| `/mission/stop` or Ctrl-C | zero velocity, goal cancelled, `STOPPED` |

---

## 9. Vision

`vision_lite3` reads the camera image, runs YOLOv8 (ONNX), and for every class
publishes:

| Topic | Type | Content |
|---|---|---|
| `/vision_lite3/detections` | `lite3_msgs/DetectionArray` | class, confidence, box, 3D position |
| `/vision_lite3/target/<class>` | `geometry_msgs/PoseStamped` | closest object; all zeros = not detected |
| `/vision_lite3/confirmed/<class>` | `std_msgs/Bool` | n-of-m confirmation (5 of 8) |
| `/vision_lite3/image` | `sensor_msgs/Image` | annotated frame |

Start it with `script/launch_vision.sh`; if the camera address differs from the
default, pass it through: `script/launch_vision.sh rtsp:=rtsp://<ip>:8554/test`.

**Model.** `models/` is not synced. Copy the ONNX by hand and set the absolute
path in `ros1/src/lite3_vision/config/vision_lite3.yaml`:

```bash
sshpass -e scp yolov8n.onnx ysc@192.168.200.42:~/lite3_ws/models/
# config: model_path: /home/ysc/lite3_ws/models/yolov8n.onnx
```

`backend: onnxruntime` is the default because OpenCV 4.2/4.5 (Noetic) cannot
load YOLOv8 ONNX exports. The build prints `ONNX Runtime: ...` when it is found
in `/usr/local`; if the build warns that it is missing, install ONNX Runtime
(or use an OpenCV-loadable model and set `backend: opencv`).

`class_names` and `object_size_m` must be the model's own class list, in the
model's index order. The committed config uses the standard COCO-80 order
(apple = index 47, bottle = 39, cup = 41); for a custom model replace **both**
lists. `object_size_m` is only used for the distance; 0 disables a class.

**Check before the mission:**

```bash
rostopic echo /vision_lite3/confirmed/apple     # true only on the real target
rostopic echo /vision_lite3/detections          # class + confidence of the boxes
```

Camera intrinsics in `vision_lite3.yaml` are a placeholder; recalibrating
improves the distance but does not affect the class/confidence decision.

---

## 10. Recording and deliverables

```bash
script/record_bag.sh demo               # bags/demo.bag (tf, odom, scan, cmd_vel, results, detections)
BAG_IMAGE=1 script/record_bag.sh demo   # also records the annotated image (large)
```

Copy the artifacts from the robot to the repository (from the repository root):

```bash
sshpass -e scp -r ysc@192.168.200.42:~/lite3_ws/maps/arena maps/
sshpass -e scp ysc@192.168.200.42:~/lite3_ws/bags/demo.bag bags/
```

| Deliverable | Where | Note |
|---|---|---|
| repo + README | this repository | run instructions in §3–§4 |
| map `.pgm` + `.yaml` | `maps/<name>/` | `maps/` is gitignored → `git add -f` |
| 3D map `.pcd` | `maps/<name>/` | needed by localization; can be submitted as a link |
| waypoints | `config/places.yaml` | commit the final version |
| ordered route | `config/route.yaml` | commit |
| rosbag | `bags/demo.bag` | hand in separately (ignored by git) |
| video | link / file | camera + robot + terminal |
| report ≤ 6 pages per student | `report/` | template in `report/REPORT_TEMPLATE.md` |

Suggested demo runs (all recorded): target present → `FOUND`; one empty place
with distractors → `NOT_FOUND`, no false alarm; unreachable place → `NAV_FAILED`
and the mission continues.

---

## 11. Tests and pre-demo checks

```bash
script/check_demo.sh apple     # files + live topics + target class, never moves
script/test.sh                 # unit tests (motion maths, solvePnP, YOLO decode, n-of-m)
script/mission.sh sim places:=p1,p2,p3 sim_found:=p2 sim_nav_fail:=p3
script/forward_turn.sh         # dry run of the forward + 90° program
script/navigate_route.sh       # needs places.yaml; refuses names that are missing
```

`script/test.sh` runs `lite3_sequence/test_control` and
`lite3_vision/test_vision`; both are pure computation and never move the robot.

Before the demo:

1. `places.yaml` has ≥ 3 reachable places (`place.sh go ... _repeat:=3`).
2. `vision_lite3` runs; `confirmed/<target>` reacts to the object and stays
   quiet on distractors.
3. `mission.sh sim ...` prints the expected summary.
4. Map loads in `map_server`, localization TF `map → base_link` is stable.
5. One real run with the target, one with an empty place.
6. Bag + phone video of the final run.
7. `report/` filled in.

---

## 12. Troubleshooting / known limitations

| Symptom | Check |
|---|---|
| `move_base not available` | localization + navigation launched? `rostopic list \| grep move_base` |
| robot does not turn during `SCAN` | `cmd_topic` (`/cmd_vel` vs `/lite3/cmd_vel_in`), gate running, robot in the right mode (`0x21010C03`) **(robot)** |
| robot is in the wrong place on the map | initial pose: `script/place.sh init x y yaw`; the launch also publishes `init_yaw` after 4 s, but `hdl_localization` may ignore `/initialpose` **(robot)** |
| `vision_lite3` stops at start | `model_path` is empty or the ONNX is missing; see §9 |
| target is never confirmed | class name/index mismatch, model has no such class, confidence too high, camera not calibrated |
| all places `NOT_FOUND` | vision node not running, wrong `cmd_topic` (no turn → small field of view), target class misspelled |
| `navigate_route` says `missing: placeN` | save the point first: `script/place.sh save placeN` |
| map does not load | `map_server` needs both `.pgm` and `.yaml`; the `.pcd` is needed by `hdl_localization` |

Known limitations:

* no visual centering: the robot signals from the scan pose (by design, §8);
* camera intrinsics are placeholders (class/confidence unaffected);
* `forward_test` sends `AUTO_MODE` only with `auto_mode:=true` (default keeps
  the current mode); the mission does not send it at all;
* the mapping/localization launches were not exercised on the real robot here;
  the TF `map → base_link` and the LiDAR mount must be checked on hardware;
* the web bridge is an extra, not a graded part; the mission works from a terminal.

---

## 13. Repository layout

```
LITE-3-CONTROL-LLM/
├── README.md
├── ref/ASSIGN.pdf
├── maps/                     saved maps              (gitignored; add -f)
├── models/                   YOLO weights            (gitignored)
├── bags/                     rosbags                 (gitignored; hand in)
├── report/                   report template + results
└── ros1/                     ROS 1 Noetic workspace
    ├── src/
    │   ├── lite3_msgs/       messages
    │   ├── lite3_driver/     cmd_vel_gate
    │   ├── lite3_sequence/   motion functions + forward_test + forward_turn
    │   ├── lite3_nav/        places + navigate_route
    │   ├── lite3_vision/     image_source + vision_lite3
    │   ├── lite3_mission/    search FSM + launch + config + FSM diagram
    │   ├── lite3_slam/       mapping/localization launch wrappers
    │   └── lite3_bridge/     HTTP bridge + web GUI
    ├── config/               places.yaml (waypoints), route.yaml
    └── script/               build, sync, run, test, record helpers
```

Code layout rule: `include/<pkg>/*.hpp` declarations, `utils/*.cpp`
implementations, `src/<node>.cpp` only `main()`; each package builds
`<pkg>_utils` and links its executables against it.
