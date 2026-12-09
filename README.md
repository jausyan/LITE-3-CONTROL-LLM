# LITE-3-CONTROL — Search Mission with the Deep Robotics Lite3

**ROS 2 Foxy** workspace for the Lite3 robot dog (LiDAR + camera). Course assignment: *Robot Bergerak (A)*, see `ref/ASSIGN.pdf`
(due **11 Dec 2026**, demo in Tower 2).

The operator types one sentence in a web GUI (`go to kitchen and find apple`). A small LLM (Groq) turns it into a
command. The robot navigates to the place, spins to look for the object, centers on it using the same
solvePnP vision as `~/robotX/src/vision_geo` (also ROS 2), and signals.

> Status: **plan only**. Nothing below is built yet. Items marked **(TBD)** need a check on the real robot.
> Replan v2: the robot is controlled over **ROS 2 Foxy** (v1 assumed ROS 1).

---

## 1. What the assignment requires (checklist)

| # | Requirement | Where we cover it |
|---|---|---|
| 1 | SLAM map saved as `.pgm` + `.yaml` | §5 step 1 → `maps/arena.{pgm,yaml}` |
| 2 | Navigate (ROS nav stack) to **≥ 3 places**, poses stored in a waypoints file | §5 step 2 → `config/places.yaml` |
| 3 | Object search at each place (YOLO or other), strategy explained | §7 spin-in-place scan |
| 4 | Signal when found **and** publish `(class, place, confidence)` on a topic | §8 |
| 5 | Fully autonomous, **explicit state machine** | §6 (own FSM class) |
| 6 | Failure handling: unreachable / timeout → record it, go to next place | §6 |
| 7 | No false alarms: confirm over several frames | §7 (N-of-M confirmation) |
| 8 | At least one place has **no** target → must report "not found" | §6 `NOT_FOUND` result |
| 9 | Record a rosbag of the full run | §10 (`ros2 bag`) |
| 10 | Deliverables: repo + README, map + waypoints, video + rosbag, report (≤ 6 pages each) | §11 |

The mission FSM must also run **without** the LLM (fixed list of places) so the demo cannot fail because of the network.

---

## 2. Tech stack (kept simple)

| Part | Choice | Why |
|---|---|---|
| ROS | **ROS 2 Foxy** (Ubuntu 20.04, GCC 9, C++14) | given. Foxy is end-of-life: use `apt` binaries only, no newer features |
| Language | **C++14 (`rclcpp`, `ament_cmake`)** for all our nodes, like `~/robotX` | `vision_geo` is C++, so its solvePnP code can be reused. Foxy has GCC 9: no C++20 |
| SLAM | `slam_toolbox` (Foxy build, online async mode) with the Lite3 LiDAR **(TBD: 2D `LaserScan` or 3D point cloud → `pointcloud_to_laserscan`)** | works well on Foxy, saves `.pgm/.yaml` via `nav2_map_server` |
| Navigation | `nav2` (`map_server`, `amcl`, planner, controller, `bt_navigator`) → publishes `/cmd_vel` | standard ROS 2 nav stack; use the **Foxy** parameter layout (it has `recoveries_server`, not `behavior_server`) |
| Vision | YOLO (Ultralytics `.pt` / ONNX / OpenVINO as in `vision_geo`) + OpenCV `solvePnP` | same as `vision_geo` |
| LLM | **Groq API**, chat completions, JSON output, small fast model (e.g. `llama-3.3-70b-versatile` or `llama-3.1-8b-instant`; **check the current model list**) | text → command, low latency |
| GUI | Static web page: `roslibjs` + `ros2djs`/`nav2djs` + `web_video_server` (MJPEG) | no build step |
| Bridge | `rosbridge_suite` (`rosbridge_server`, WebSocket :9090) from `apt` on Foxy | GUI ↔ ROS 2 |
| Bag | `ros2 bag record` (sqlite3) | assignment deliverable |
| FSM | own small class driven by an `rclpy` timer | assignment wants it explicit |

The Groq API key lives in an env var (`GROQ_API_KEY`), never in the repo.

**Network (ROS 2 / DDS):** same `ROS_DOMAIN_ID` on the robot and our laptop **(TBD: value; the Lite3 may already use one)**, same subnet, same RMW.
Keep the heavy nodes (YOLO) on whichever machine has the compute **(TBD)**.

**Lite3 interface (TBD, check first):** how the Lite3 takes velocity commands over ROS 2 (`/cmd_vel` directly, or a vendor
topic/service), how it publishes odometry and LiDAR, and how to stand/sit/blink. If it is not `/cmd_vel`, we write one small
`lite3_driver` node that converts `/cmd_vel` ↔ vendor interface, and everything else stays standard.

---

## 3. Architecture

```
 ┌──────────────────────────── Browser (Web GUI) ────────────────────────────┐
 │  camera + boxes │ SLAM map + place markers │ chat box │ mission state/log  │
 └───────────────────────────────┬────────────────────────────────────────────┘
                     roslibjs (WebSocket :9090)   +  web_video_server (:8080)
                                 │
 ┌───────────────────────────────▼───────────────────────────────────────────┐
 │                       ROS 2 Foxy (Lite3 / laptop, same domain)              │
 │                                                                             │
 │  /gui/command (String) ─► llm_parser ──► /mission/goal (MissionGoal)        │
 │                          (Groq + regex fallback)                            │
 │                                                                             │
 │  /mission/goal ─► mission_fsm ──► nav2 NavigateToPose action (map frame)    │
 │                       │  ▲                                                  │
 │                       │  └── /vision_lite3/target/<class> (PoseStamped)     │
 │                       ├────► /cmd_vel   (spin scan, centering)              │
 │                       ├────► /mission/state, /mission/result                │
 │                       └────► signal (LEDs / motion / sound)  (TBD)          │
 │                                                                             │
 │  camera ─► vision_lite3 ──► /vision_lite3/detections, /vision_lite3/image   │
 │                         └─► /vision_lite3/target/<class>  (one per class)   │
 │                                                                             │
 │  LiDAR ─► slam_toolbox (mapping run)  /  map_server + amcl + nav2 (mission) │
 │  lite3_driver (only if the Lite3 does not take /cmd_vel directly)           │
 └─────────────────────────────────────────────────────────────────────────────┘
```

### Packages (`src/`, all `ament_cmake`)

| Package | Job |
|---|---|
| `lite3_msgs` | `MissionGoal.msg`, `SearchResult.msg` (`ament_cmake`) |
| `lite3_vision` | `vision_lite3` node: YOLO + solvePnP, one target topic per class |
| `lite3_mission` | `mission_fsm`, centering + scan controllers, signal |
| `lite3_llm` | `llm_parser` node: Groq HTTPS call (libcurl) + local regex fallback |
| `lite3_gui` | static web page (`index.html`, `app.js`) + launch for rosbridge / web_video_server |
| `lite3_bringup` | launch files (`mapping.launch.py`, `mission.launch.py`), `config/`, `maps/`, nav2 params |
| `lite3_driver` | **(only if needed)** adapter between `/cmd_vel` and the Lite3 vendor interface |

---

## 4. Vision — `vision_lite3` (port of `vision_geo`)

Same idea as `~/robotX/src/vision_geo` (C++, ROS 2), reused and trimmed, without the GPS/buoy-map parts. Topic naming and the
"all zeros = not detected" rule are kept identical, so the centering code works the same way.

Per frame:
1. Read the camera image with our calibration (`config/camera.yaml`: `camera_matrix`, `distortion_coeffs`, or `camera_info`).
2. Run YOLO → boxes with class + confidence (`conf_threshold`, NMS).
3. For each box, build the 4 image points and the 4 model points of an object of known size (`object_size_m` per class,
   same idea as `vision_geo.yaml`), then `cv2.solvePnP` → `x, y, z`.
4. For each class keep the **closest** detection and publish it.

| Topic | Type | Content |
|---|---|---|
| `/vision_lite3/target/<class>` e.g. `/vision_lite3/target/apple` | `geometry_msgs/PoseStamped` | camera frame, meters: `x` right of image center, `y` down, `z` distance. **All zeros = not detected.** Closest if 2+ visible. |
| `/vision_lite3/detections` | `vision_msgs/Detection2DArray` | raw boxes, class, confidence (GUI overlay + confirmation) |
| `/vision_lite3/image` | `sensor_msgs/Image` | camera frame with boxes drawn → `web_video_server` |

Publishers are created once per class from `class_names` at startup (same as `vision_geo`).
Config (`config/vision_lite3.yaml`): `model_path`, `class_names`, `object_size_m` (same order), `conf_threshold`, camera topic, intrinsics.

Note: `vision_geo` uses a **downward** drone camera. The Lite3 camera is **forward-facing**: `z` = forward distance,
`x` = sideways error. Recalibrate the camera. **(TBD: camera topic and mount.)**

---

## 5. Run order (operator flow)

1. **Map (SLAM).** `ros2 launch lite3_bringup mapping.launch.py` → drive the dog around (teleop) →
   `ros2 run nav2_map_server map_saver_cli -f maps/arena`. Deliverable: `arena.pgm` + `arena.yaml`.
2. **Mark places.** `ros2 launch lite3_bringup mission.launch.py` loads the saved map into nav2. In the GUI, click a spot on the
   map and type a name (`kitchen`, `room`, …). It stores `x, y, yaw` in the map frame in `config/places.yaml`:
   ```yaml
   places:
     kitchen: {x: 10.0, y: 15.0, yaw: 0.0}
     room:    {x: 2.5,  y: 4.0,  yaw: 1.57}
     hall:    {x: 6.0,  y: 1.0,  yaw: 3.14}
   ```
   (For the floor-marked places of the assignment: drive there, read `/amcl_pose`, save.)
3. **Give an order** in the GUI chat box.
4. Watch the camera, map and state in the GUI. E-stop stays physical/remote.

---

## 6. Mission state machine

```
          goal                       reached                  scan done, nothing
 IDLE ───────────► NAVIGATE ───────────────────► SCAN ───────────────────────────► NOT_FOUND ─┐
  ▲                   │ fail / timeout            │ target confirmed                           │
  │                   ▼                           ▼                                            │
  │              NAV_FAILED ───────────────► CENTER ──► SIGNAL ──► FOUND ─────────────────────┤
  │                   │                        │ lost / timeout                                │
  │                   │                        ▼                                               │
  │                   └───────────────────► (record failure)                                   │
  └───────────────────────── next place in the goal list, or DONE ◄─────────────────────────────┘
```

| State | Does | Leaves when |
|---|---|---|
| `IDLE` | wait for `/mission/goal` | goal received |
| `NAVIGATE` | send nav2 `NavigateToPose` goal for the place | `SUCCEEDED` → `SCAN`; aborted or `nav_timeout_s` → `NAV_FAILED` (cancel goal) |
| `SCAN` | rotate in place (§7) | target confirmed → `CENTER`; 360° done or `scan_timeout_s` → `NOT_FOUND` |
| `CENTER` | visual servoing on `/vision_lite3/target/<class>` (§7) | centered and `z ≤ 1.5 m` → `SIGNAL`; lost > N s or `center_timeout_s` → back to `SCAN` once, then `NOT_FOUND` |
| `SIGNAL` | blink/sound/motion + publish result | done → `FOUND` |
| `FOUND` / `NOT_FOUND` / `NAV_FAILED` | publish one `SearchResult` per place, log it | next place, or `DONE` → `IDLE` |

Failure rule: every place ends in exactly one result and the mission **always continues** with the next place.
All timeouts are in `config/mission.yaml`. The FSM is one class with a `step()` called from an `rclpy` timer (e.g. 20 Hz);
the nav2 action is used through `ActionClient` with async futures (no blocking calls inside callbacks).

---

## 7. Search + centering strategy

**Scan (at the waypoint):** rotate in place at a slow `angular.z` (≈ 0.3–0.5 rad/s) for one full 360° (yaw from `/amcl_pose` or
odom). Why: the camera is forward-facing with a narrow field of view, so one full turn covers the place from a single known
pose; it is cheap, repeatable, and needs no extra navigation. Stop as soon as the target is confirmed.

**No false alarms:** a detection counts only if the wanted class has `confidence ≥ conf_min` in **at least `N` of the last
`M` frames** (start with 5 of 8) and the solvePnP `z` is plausible (e.g. 0.3–6 m). One frame is never enough.

**Centering (visual servoing):** read `/vision_lite3/target/<class>` (`x`, `z`):
```
yaw_rate = -k_yaw * x                      # turn until the object is in the middle
vx       =  k_fwd * (z - 1.5)  (clamped)   # approach until z ≈ 1.5 m
done when |x| < center_tol_m  and  z <= 1.5 m   (held ~1 s)
```
All-zero pose longer than `lost_timeout_s` = lost → back to `SCAN` once. Gains, tolerance and speed limits are in
`config/mission.yaml`; everything goes to `/cmd_vel` with limits.

---

## 8. Signal + result

- **Result topic (required):** `/mission/result` (`lite3_msgs/SearchResult`): `place`, `class`, `confidence`, `status`
  (`FOUND | NOT_FOUND | NAV_FAILED`), `pose` (target in map frame if available), `stamp`.
- **Signal on the robot:** blink LED eyes if the Lite3 interface allows it, else a body motion (sit/stand, nod), else a sound.
  **(TBD.)** One function `signal(kind)` so the method can change.
- **GUI:** state, last result and a log line shown live.

---

## 9. LLM command layer (Groq)

Input is free text from the GUI chat box. Output is a **strict JSON** command; the FSM never sees raw text.

| User text | Parsed command | What the robot does |
|---|---|---|
| `go to kitchen and find apple` | `{"cmd":"FIND","place":"kitchen","object":"apple"}` | navigate to `places.yaml[kitchen]` (e.g. x=10, y=15) → scan → center on `/vision_lite3/target/apple` |
| `find apple in kitchen and room` | `{"cmd":"FIND","places":["kitchen","room"],"object":"apple"}` | same, place by place |
| `UAV-GO:RED:GREEN` | `{"cmd":"PICK_DROP","pick":"red","drop":"green"}` | center on `/vision_lite3/target/red` (grab), then on `/vision_lite3/target/green` (drop). Same grammar as `~/robotX`. |
| `stop` | `{"cmd":"STOP"}` | cancel nav goal, zero `/cmd_vel`, `IDLE` |

1. If the text matches `UAV-GO:<A>:<B>` (regex, case-insensitive) → parse locally, **no LLM call**.
2. Otherwise call Groq with a system prompt holding the **known places** (`places.yaml`) and **known classes** (`class_names`),
   `temperature: 0`, JSON output, and the examples above. Call the HTTPS endpoint with libcurl + `nlohmann_json`.
3. Validate in code: `place` must exist in `places.yaml`, `object` must be a known class. Unknown → reject and say why in the GUI
   chat. The LLM never invents coordinates; they always come from `places.yaml`.
4. Groq unreachable / timeout → keyword fallback (`go to <place>`, `find <object>`) so the demo still works.

`PICK_DROP`: the Lite3 has no gripper, so "grab/drop" is **centering + signal** only unless an arm is added. **(TBD.)**

---

## 10. Interfaces cheat sheet

| Topic / action | Type | Direction |
|---|---|---|
| `/gui/command` | `std_msgs/String` | GUI → `llm_parser` |
| `/gui/reply` | `std_msgs/String` | `llm_parser` → GUI chat |
| `/mission/goal` | `lite3_msgs/MissionGoal` | `llm_parser` → `mission_fsm` |
| `/mission/state` | `std_msgs/String` | `mission_fsm` → GUI |
| `/mission/result` | `lite3_msgs/SearchResult` | `mission_fsm` → GUI, bag |
| `/vision_lite3/target/<class>` | `geometry_msgs/PoseStamped` | `vision_lite3` → `mission_fsm` |
| `/vision_lite3/detections`, `/vision_lite3/image` | `vision_msgs/Detection2DArray`, `sensor_msgs/Image` | `vision_lite3` → GUI |
| `navigate_to_pose` | `nav2_msgs/action/NavigateToPose` | `mission_fsm` → nav2 |
| `/cmd_vel` | `geometry_msgs/Twist` | `mission_fsm` / nav2 → Lite3 **(TBD)** |
| `/map`, `/amcl_pose`, `/scan` | `OccupancyGrid`, `PoseWithCovarianceStamped`, `LaserScan` | → GUI / nav2 |

**Rosbag of the full run:**
```bash
ros2 bag record -o bags/demo /map /amcl_pose /tf /tf_static /cmd_vel /scan \
  /mission/state /mission/result /vision_lite3/detections /vision_lite3/image <camera topic>
```
(Foxy bags are `.db3`; the camera image topic is large, consider the compressed one.)

---

## 11. Repo layout

```
LITE-3-CONTROL/
├── README.md
├── ref/ASSIGN.pdf
├── maps/                 arena.pgm, arena.yaml          (deliverable)
├── config/               places.yaml (waypoints file), mission.yaml, vision_lite3.yaml, camera.yaml
├── models/               YOLO weights
├── bags/                 demo bag                        (deliverable)
├── report/               state diagram, results, failure analysis
└── src/                  lite3_msgs, lite3_vision, lite3_mission, lite3_llm, lite3_gui, lite3_bringup, (lite3_driver)
```

Build: `source /opt/ros/foxy/setup.bash && colcon build --symlink-install && source install/setup.bash`

---

## 12. Phases and stages

Deadline: the PDF says **Fri 11 Dec 2026, 12:00 AM**, which is the end of Thu 10 Dec. Today is 9 Dec, so time is very short.
Robot time slots are limited, so work that does not need the robot (vision on recorded video, FSM against a fake nav2) is
done **off-robot** first. Phases 0-3 and 5-6 are required by the assignment. Phase 4 (GUI + LLM) is our own extra and is built
**only after** the required path works.

| Phase | Goal | Needs robot? | Required? |
|---|---|---|---|
| 0 | Bring-up and interfaces | yes | yes |
| 1 | Mapping and navigation | yes | yes |
| 2 | Vision (`vision_lite3`) | partly | yes |
| 3 | Mission FSM (search, center, signal, result) | partly | yes |
| 4 | Web GUI and LLM | no | extra |
| 5 | Integration, demo run, rosbag | yes | yes |
| 6 | Deliverables | no | yes |

Phases 1 and 2 can run in parallel (two sub-teams). Phase 3 starts on a fake nav2 while phase 1 is still going.

### Phase 0: Bring-up and interfaces
| Stage | Task | Done when |
|---|---|---|
| 0.1 | Workspace + repo, `colcon build` on Foxy, package skeletons | repo builds clean |
| 0.2 | Connect laptop to the Lite3: domain ID, DDS, `ros2 topic list` | robot topics visible |
| 0.3 | Find velocity, odom, LiDAR, camera topics; test `/cmd_vel` at low speed | robot moves, odom and scan seen in RViz |
| 0.4 | Write `lite3_driver` **only if** `/cmd_vel` is not accepted | `/cmd_vel` works |
| 0.5 | Check what can signal (LED, motion, sound); check `apt` packages for Foxy | decision written in §13 |

### Code layout rule (all packages)

```
src/<pkg>/
├── include/<pkg>/*.hpp   declarations only
├── utils/*.cpp           every function and class implementation
├── src/<node>.cpp        main() only: init, then a short sequence of calls into utils, then shutdown
├── launch/  config/  params/
```

Each package builds `<pkg>_utils` (static library) and every executable in `src/` links it, same pattern as `~/robotX/src/vision_geo`.
New nodes (vision, mission, llm) follow the same rule.

### Phase 0 status (built on this machine)

Built and tested on **ROS 2 Humble** here (Ubuntu 22.04). The robot runs **Foxy**, so the code sticks to Foxy-safe
features (C++14, `rclcpp`, `ament_cmake`). Re-run `script/build.sh` on the robot.

| Item | Path |
|---|---|
| Build (forces system Python; the PlatformIO venv `python3` breaks `rosidl`) | `script/build.sh` |
| Environment (`ROS_DOMAIN_ID`, RMW) | `. script/env.sh` (set `ROS_DOMAIN_ID` to the robot's) |
| Stage 0.2/0.3: list nodes, topics, rates | `script/check_robot.sh [topic ...]` |
| Stage 0.3/0.4: C++ velocity gate (limits + 0.5 s watchdog), `/cmd_vel` → `/lite3/cmd_vel` | `src/lite3_driver`, `config/driver.yaml` |
| Launch the gate | `script/launch_bringup.sh` |
| Keyboard teleop | `script/teleop.sh` |
| Messages for later phases | `src/lite3_msgs` |

Tested: a `/cmd_vel` of 2.0 m/s comes out as 0.4 m/s, and the output goes to zero after commands stop.
Still to do on the robot: set `output_topic` in `driver.yaml` and the names in `lite3_bringup/config/robot.yaml`.

### Phase 1: Mapping and navigation
| Stage | Task | Done when |
|---|---|---|
| 1.1 | `slam_toolbox` online mapping, teleop around the arena | clean map in RViz |
| 1.2 | Save `maps/arena.pgm` + `.yaml` | map reloads in `map_server` |
| 1.3 | nav2 (Foxy params) + `amcl`, set initial pose, send a goal from RViz | robot reaches a goal and avoids a person |
| 1.4 | Measure 3+ floor places, save `config/places.yaml` | robot reaches all places 3 times in a row |
| 1.5 | Tune: speeds, tolerances, recovery, costmap inflation | no stuck or oscillating runs |

### Phase 1 status (built, smoke-tested on a fake robot only)

| Stage | What exists | Command |
|---|---|---|
| 1.1 mapping | `slam_toolbox` online async, config `src/lite3_nav/config/slam.yaml` | `script/launch_mapping.sh`, then `script/teleop.sh` |
| 1.2 save map | nav2 `map_saver_cli` into `maps/` | `script/save_map.sh arena` |
| 1.3 navigation | nav2 + `amcl` on the saved map. Params per distro: `params/nav2_humble.yaml`, `params/nav2_foxy.yaml` (picked from `$ROS_DISTRO`) | `script/launch_nav.sh map:=maps/arena.yaml` |
| 1.4 places | C++ tools in `lite3_nav`: `set_initial_pose`, `save_place` (map→`base_link` TF into `config/places.yaml`), `go_to_place` (sends `NavigateToPose`, prints result and time, `repeat`, timeout) | `script/place.sh init`, `save <name>`, `go <name>...` |
| 1.5 tune | edit the params: speeds, footprint, goal tolerance, inflation | |

The launch scripts also start the velocity gate: nav2 publishes `/cmd_vel`, the gate limits it and sends it to `/lite3/cmd_vel`.

Smoke test (Humble, fake robot that integrates `/lite3/cmd_vel` and publishes odom, TF and an empty `/scan`, 10 m square map):
`go_to_place` reached places `a` and `b`; a third goal timed out at 60 s about 0.7 m short and succeeded on the next try.
So the chain works end to end here, but tuning (1.5) needs the real robot and LiDAR.

**Not verified:**
- `nav2_foxy.yaml` was written from my knowledge of Foxy-era nav2 and never run. If a node fails to configure on the robot, compare it with `/opt/ros/foxy/share/nav2_bringup/params/nav2_params.yaml`.
- The real `base_link` / `odom` / `scan` frame names, the footprint (0.66 x 0.34 m guess), the LiDAR range.
- That the robot publishes the `odom → base_link` and `base_link → laser` TF.
- `slam_toolbox` mapping was not run at all (no real scan data here).

### Phase 2: Vision (`vision_lite3`)
| Stage | Task | Done when |
|---|---|---|
| 2.1 | Record a short camera bag of the target + distractors | bag in `bags/` for offline tests |
| 2.2 | YOLO node: detections on the bag, `/vision_lite3/detections`, annotated image | boxes show correctly |
| 2.3 | Camera calibration, set `object_size_m` | intrinsics saved in `camera.yaml` |
| 2.4 | solvePnP + one `/vision_lite3/target/<class>` per class (closest, zeros = none) | `z` within a few cm of a tape measure at 1.5 m |
| 2.5 | N-of-M confirmation helper (5 of 8) | distractors and empty frames give no confirmed detection |

### Phase 3: Mission FSM
| Stage | Task | Done when |
|---|---|---|
| 3.1 | FSM skeleton, all states and timeouts, `config/mission.yaml`, `/mission/state` | transitions logged correctly against a fake nav action |
| 3.2 | `NAVIGATE`: real `NavigateToPose` client, timeout, cancel, `NAV_FAILED` | unreachable goal is recorded and the next place runs |
| 3.3 | `SCAN`: 360° spin with yaw tracking, stop on confirmation | stops on the target, ends with `NOT_FOUND` when absent |
| 3.4 | `CENTER`: servo to `|x|` small and `z <= 1.5 m`, lost handling | stable centering, no oscillation |
| 3.5 | `SIGNAL` + `lite3_msgs/SearchResult` on `/mission/result` | one result per place with class, place, confidence |
| 3.6 | Multi-place loop from a hard-coded list | full mission with no GUI and no LLM |

### Phase 4: Web GUI and LLM (extra)
| Stage | Task | Done when |
|---|---|---|
| 4.1 | `rosbridge` + `web_video_server`; page shows camera and map | live view in the browser |
| 4.2 | Click map to name a place, write `places.yaml` | places saved from the GUI |
| 4.3 | Chat box, `/gui/command`, state and result log | typed text arrives in ROS |
| 4.4 | `llm_parser`: `UAV-GO:A:B` regex, keyword fallback | works with no network |
| 4.5 | Groq call with places/classes in the prompt, JSON validation | `go to kitchen and find apple` starts the mission |

### Phase 5: Integration and demo
| Stage | Task | Done when |
|---|---|---|
| 5.1 | Full run on the robot with the target in one place | found, centered, signaled, result published |
| 5.2 | Run with one place **empty** and distractors present | `NOT_FOUND` reported, no false alarm |
| 5.3 | Failure tests: blocked path, target removed mid-approach, Groq offline | each is recorded and the mission continues |
| 5.4 | Record the final run: `ros2 bag` + screen/phone video | bag and video saved |

### Phase 6: Deliverables
| Stage | Task | Done when |
|---|---|---|
| 6.1 | Repo cleanup, README run instructions tested from a clean checkout | someone else can launch it |
| 6.2 | `maps/`, `config/places.yaml`, demo video, bag | all in the repo or the submission link |
| 6.3 | Report per student (max 6 pages): architecture + state diagram, search strategy and why, results (reached / found / missed / false), failure analysis | submitted |

### Cut line if time runs out
Keep: phases 0, 1, 2, 3, then 5 and 6. Drop in this order: Groq call (keep regex and keyword parser), then the web GUI
(use RViz and a terminal), then the `PICK_DROP` command. The assignment is graded on mapping and navigation (30%), search
and detection (30%), state machine and failure handling (15%) and the report (25%). The GUI and LLM carry no marks of their own.

---

## 13. Open questions

- How does the Lite3 take velocity commands and publish odom / LiDAR / camera over ROS 2 (topic names, `/cmd_vel` or vendor API)?
- ROS domain ID and network setup between the robot and our laptop; where does YOLO run (robot computer or laptop)?
- LED eyes / sound / motion: which one is controllable?
- Which YOLO classes for the demo target (decided at demo time)? Suggest a general model (COCO `apple`, `bottle`, `cup`) plus `object_size_m` per class.
- `PICK_DROP` without a gripper: only center + signal?
- Foxy availability of `rosbridge_suite`, `web_video_server`, `slam_toolbox`, `vision_msgs` via `apt` on the robot/laptop (verify with `apt-cache policy`).
