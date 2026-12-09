# LITE-3-CONTROL — Search Mission with the Deep Robotics Lite3

ROS 1 workspace for the Lite3 robot dog (LiDAR + camera). Course assignment: *Robot Bergerak (A)*, see `ref/ASSIGN.pdf`
(due **11 Dec 2026**, demo in Tower 2).

The operator types one sentence in a web GUI (`go to kitchen and find apple`). A small LLM (Groq) turns it into a
command. The robot navigates to the place, spins to look for the object, centers on it using the same
solvePnP vision as `~/robotX/src/vision_geo`, and signals.

> Status: **plan only**. Nothing below is built yet. Items marked **(TBD)** need a check on the real robot.

---

## 1. What the assignment requires (checklist)

| # | Requirement | Where we cover it |
|---|---|---|
| 1 | SLAM map saved as `.pgm` + `.yaml` | §5 step 1 → `maps/arena.{pgm,yaml}` |
| 2 | Navigate (ROS nav stack) to **≥ 3 places**, poses stored in a waypoints file | §5 step 2 → `config/places.yaml` |
| 3 | Object search at each place (YOLO or other), strategy explained | §7 spin-in-place scan |
| 4 | Signal when found **and** publish `(class, place, confidence)` on a topic | §8 |
| 5 | Fully autonomous, **explicit state machine** | §6 (own FSM, or SMACH) |
| 6 | Failure handling: unreachable / timeout → record it, go to next place | §6 |
| 7 | No false alarms: confirm over several frames | §7 (N-of-M confirmation) |
| 8 | At least one place has **no** target → must report "not found" | §6 `NOT_FOUND` result |
| 9 | Record a rosbag of the full run | §10 |
| 10 | Deliverables: repo + README, map + waypoints, video + rosbag, report (≤ 6 pages each) | §11 |

The "go to X and find Y" chat input is our own user interface on top of this. The mission FSM must also run **without**
the LLM (a fixed list of places) so the demo cannot fail because of the network.

---

## 2. Tech stack 

| Part | Choice | Why |
|---|---|---|
| ROS | **ROS 1 Noetic** (what the Lite3 runs) **(TBD: confirm distro)** | given |
| Language | **Python 3** (`rospy`) for everything | fastest to write; vision_geo logic is easy to port |
| SLAM | `gmapping` (2D LiDAR) **(TBD: Lite3 LiDAR topic, maybe 3D → `pointcloud_to_laserscan` + `hdl`/`LIO` instead)** | simple, gives an occupancy grid |
| Navigation | `map_server` + `amcl` + `move_base` (publishes `/cmd_vel`) | standard ROS 1 nav stack |
| Vision | YOLO (Ultralytics, `.pt` or ONNX) + OpenCV `solvePnP` | same as `vision_geo` |
| LLM | **Groq API**, chat completions, JSON output, small fast model (e.g. `llama-3.3-70b-versatile` or `llama-3.1-8b-instant`; **check current model list**) | text → command, low latency |
| GUI | Static web page: `roslibjs` + `ros2djs`/`nav2djs` + `web_video_server` (MJPEG) | no build step |
| Bridge | `rosbridge_server` (WebSocket, port 9090) | GUI ↔ ROS |
| FSM | own small class, or `smach` | assignment wants it explicit |

The Groq API key lives in an env var (`GROQ_API_KEY`), never in the repo.

---

## 3. Architecture

```
 ┌──────────────────────────── Browser (Web GUI) ────────────────────────────┐
 │  camera + boxes │ SLAM map + place markers │ chat box │ mission state/log  │
 └───────────────────────────────┬────────────────────────────────────────────┘
                     roslibjs (WebSocket :9090)   +  web_video_server (:8080)
                                 │
 ┌───────────────────────────────▼───────────────────────────────────────────┐
 │                          ROS 1 (on the Lite3 / laptop)                      │
 │                                                                             │
 │  /gui/command (String) ─► llm_parser ──► /mission/goal (MissionGoal)        │
 │                          (Groq + regex fallback)                            │
 │                                                                             │
 │  /mission/goal ─► mission_fsm ──► move_base (goal in map frame)             │
 │                       │  ▲                                                  │
 │                       │  └── /vision_lite3/target/<class> (PoseStamped)     │
 │                       ├────► /cmd_vel   (spin scan, centering)              │
 │                       ├────► /mission/state, /mission/result                │
 │                       └────► signal node (LEDs / motion / sound)  (TBD)     │
 │                                                                             │
 │  camera ─► vision_lite3 ──► /vision_lite3/detections, /vision_lite3/image   │
 │                         └─► /vision_lite3/target/<class>  (one per class)   │
 │                                                                             │
 │  LiDAR ─► gmapping (mapping run)  /  amcl + map_server + move_base (mission)│
 └─────────────────────────────────────────────────────────────────────────────┘
```

### Packages (`src/`)

| Package | Job |
|---|---|
| `lite3_vision` | `vision_lite3` node: YOLO + solvePnP, one target topic per class |
| `lite3_mission` | `mission_fsm` (state machine), centering controller, scan controller, signal |
| `lite3_llm` | `llm_parser` node: Groq call + local regex fallback |
| `lite3_msgs` | `MissionGoal.msg`, `SearchResult.msg` |
| `lite3_gui` | static web page (`index.html`, `app.js`), launch for rosbridge + web_video_server |
| `lite3_bringup` | launch files (`mapping.launch`, `mission.launch`), `config/`, `maps/` |

---

## 4. Vision — `vision_lite3` 

Same idea as `~/robotX/src/vision_geo` (C++/ROS 2), rewritten in Python/ROS 1 and without the GPS/buoy-map parts.

Per frame:
1. Undistort/read the camera with our calibration (`config/camera.yaml`, `camera_matrix` + `distortion_coeffs`).
2. Run YOLO → boxes with class + confidence (`conf_threshold`, NMS).
3. For each box, build the 4 image points of the box and the 4 model points of a flat object of known size
   (`object_size_m` per class, same idea as `vision_geo.yaml`), then `cv2.solvePnP` → `x, y, z`.
4. For each class keep the **closest** detection and publish it.

**Topics** (one per class, exactly like `/vision_geo/target/<class>`):

| Topic | Type | Content |
|---|---|---|
| `/vision_lite3/target/<class>` e.g. `/vision_lite3/target/apple` | `geometry_msgs/PoseStamped` | camera frame, meters: `x` right of image center, `y` down, `z` distance. **All zeros = not detected.** Closest object if 2+ visible. |
| `/vision_lite3/detections` | `vision_msgs/Detection2DArray` | raw boxes, class, confidence (debug + GUI overlay + confirmation) |
| `/vision_lite3/image` | `sensor_msgs/Image` | camera frame with boxes drawn → `web_video_server` |

Config (`config/vision_lite3.yaml`): `model_path`, `class_names`, `object_size_m` (same order as `class_names`),
`conf_threshold`, `camera_matrix`, `distortion_coeffs`, camera topic.

Note: `vision_geo` uses a **downward** drone camera. The Lite3 camera is **forward-facing**, so `z` is the forward distance
and `x` is the sideways error. The centering code below uses that. **(TBD: camera topic, mount, calibrate again.)**

---

## 5. Run order (operator flow)

1. **Map (SLAM).** `roslaunch lite3_bringup mapping.launch` → drive the dog around (teleop) → `rosrun map_server map_saver -f maps/arena`.
   Deliverable: `arena.pgm` + `arena.yaml`.
2. **Mark places.** `roslaunch lite3_bringup mission.launch` loads the saved map. In the GUI, click a spot on the map and
   type a name (`kitchen`, `room`, …). It stores `x, y, yaw` in the map frame in `config/places.yaml`:
   ```yaml
   places:
     kitchen: {x: 10.0, y: 15.0, yaw: 0.0}
     room:    {x: 2.5,  y: 4.0,  yaw: 1.57}
     hall:    {x: 6.0,  y: 1.0,  yaw: 3.14}
   ```
   (The assignment's floor-marked places are measured the same way: drive there, read `amcl_pose`, save.)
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
| `NAVIGATE` | send `move_base` goal for the place | `SUCCEEDED` → `SCAN`; `ABORTED` or `nav_timeout_s` → `NAV_FAILED` |
| `SCAN` | rotate in place (§7) | target confirmed → `CENTER`; 360° done → `NOT_FOUND`; `scan_timeout_s` → `NOT_FOUND` |
| `CENTER` | visual servoing on `/vision_lite3/target/<class>` (§7) | centered and `z ≤ 1.5 m` → `SIGNAL`; target lost > N s or `center_timeout_s` → back to `SCAN` once, then `NOT_FOUND` |
| `SIGNAL` | blink/sound/motion + publish result | done → `FOUND` |
| `FOUND` / `NOT_FOUND` / `NAV_FAILED` | write one `SearchResult` per place, log it | next place, or `DONE` → `IDLE` |

Failure rule: every place ends in exactly one result (`FOUND`, `NOT_FOUND`, `NAV_FAILED`) and the mission **always
continues** with the next place. All timeouts are in `config/mission.yaml`.

---

## 7. Search + centering strategy

**Scan (at the waypoint):** rotate in place at a slow `angular.z` (≈ 0.3–0.5 rad/s) for one full 360° (yaw tracked from
`amcl_pose`/odom). Why: the camera is forward-facing with a narrow field of view, so a full turn covers the whole place
from one known pose; it is cheap, repeatable, and needs no extra navigation.
Stop as soon as the target is confirmed.

**No false alarms (confirmation):** a detection counts only if the wanted class is seen with `confidence ≥ conf_min`
in **at least `N` of the last `M` frames** (start with 5 of 8) and the solvePnP `z` is plausible (e.g. `0.3–6 m`).
One frame is never enough.

**Centering (visual servoing):** read `/vision_lite3/target/<class>` (`x`, `z`):
```
yaw_rate = -k_yaw * x                      # turn until the object is in the middle
vx       =  k_fwd * (z - 1.5)  (clamped)   # approach until z ≈ 1.5 m
done when |x| < center_tol_m  and  z <= 1.5 m   (held for ~1 s)
```
All-zero pose for longer than `lost_timeout_s` = lost → back to `SCAN` once.
Gains, tolerance and speed limits go in `config/mission.yaml`; all velocity goes to `/cmd_vel` with limits.

---

## 8. Signal + result

- **Result topic (required):** `/mission/result` (`lite3_msgs/SearchResult`): `place`, `class`, `confidence`, `status`
  (`FOUND | NOT_FOUND | NAV_FAILED`), `pose` (target in map frame if available), `stamp`.
- **Signal on the robot:** blink LED eyes if the Lite3 API allows it, else a body motion (e.g. sit/stand, nod), else a
  sound. **(TBD: check what the Lite3 SDK exposes.)** Keep one function `signal(kind)` so the method can change.
- **GUI:** the state, last result and a log line are shown live.

---

## 9. LLM command layer (Groq)

Input is free text from the GUI chat box. Output is a **strict JSON** command; the FSM never sees raw text.

**Supported commands**

| User text | Parsed command | What the robot does |
|---|---|---|
| `go to kitchen and find apple` | `{"cmd":"FIND","place":"kitchen","object":"apple"}` | navigate to `places.yaml[kitchen]` (e.g. x=10, y=15) → scan → center on `/vision_lite3/target/apple` |
| `find apple in kitchen and room` | `{"cmd":"FIND","places":["kitchen","room"],"object":"apple"}` | same, place by place |
| `UAV-GO:RED:GREEN` | `{"cmd":"PICK_DROP","pick":"red","drop":"green"}` | center on `/vision_lite3/target/red` (grab), then center on `/vision_lite3/target/green` (drop). Same grammar as `~/robotX`. |
| `stop` | `{"cmd":"STOP"}` | cancel goal, zero `/cmd_vel`, `IDLE` |

**How it is made safe and simple**
1. If the text already matches `UAV-GO:<A>:<B>` (regex, case-insensitive) → parse locally, **no LLM call**.
2. Otherwise call Groq with a system prompt that contains the **list of known places** (from `places.yaml`) and the **list
   of known classes** (from `class_names`), `temperature: 0`, JSON output mode, and the examples above.
3. Validate the JSON in code: `place` must exist in `places.yaml`, `object` must be a known class. Unknown →
   reject and show the reason in the GUI chat (the LLM can never invent coordinates; coordinates always come from
   `places.yaml`).
4. If Groq is unreachable/times out → simple keyword fallback (`go to <place>`, `find <object>`) so the demo still works.

`PICK_DROP`: the Lite3 has no gripper, so "grab/drop" is **centering + signal** only unless an arm is added. **(TBD: confirm with the group.)**

---

## 10. Interfaces cheat sheet

| Topic / action | Type | Direction |
|---|---|---|
| `/gui/command` | `std_msgs/String` | GUI → `llm_parser` |
| `/gui/reply` | `std_msgs/String` | `llm_parser` → GUI chat |
| `/mission/goal` | `lite3_msgs/MissionGoal` | `llm_parser` → `mission_fsm` |
| `/mission/state` | `std_msgs/String` | `mission_fsm` → GUI |
| `/mission/result` | `lite3_msgs/SearchResult` | `mission_fsm` → GUI, rosbag |
| `/vision_lite3/target/<class>` | `geometry_msgs/PoseStamped` | `vision_lite3` → `mission_fsm` |
| `/vision_lite3/detections`, `/vision_lite3/image` | `Detection2DArray`, `Image` | `vision_lite3` → GUI |
| `/move_base` | `MoveBaseAction` | `mission_fsm` → nav stack |
| `/cmd_vel` | `geometry_msgs/Twist` | `mission_fsm` / `move_base` → Lite3 **(TBD: Lite3 velocity topic)** |
| `/map`, `/amcl_pose` | `OccupancyGrid`, `PoseWithCovarianceStamped` | → GUI |

**Rosbag of the full run:**
```bash
rosbag record -o demo /map /amcl_pose /tf /tf_static /cmd_vel /mission/state /mission/result \
  /vision_lite3/detections /vision_lite3/image /scan <camera topic>
```

---

## 11. Repo layout

```
LITE-3-CONTROL/
├── README.md
├── ref/ASSIGN.pdf
├── maps/                 arena.pgm, arena.yaml          (deliverable)
├── config/               places.yaml (waypoints file), mission.yaml, vision_lite3.yaml, camera.yaml
├── models/               YOLO weights
├── bags/                 demo rosbag                     (deliverable)
├── report/               state diagram, results, failure analysis
└── src/                  lite3_msgs, lite3_vision, lite3_mission, lite3_llm, lite3_gui, lite3_bringup
```

---

## 12. Build order 

| Step | Task | Done when |
|---|---|---|
| 1 | Connect to the Lite3, find LiDAR / camera / `cmd_vel` topics, check ROS distro | topics listed in §10 are real |
| 2 | SLAM + save map | `arena.pgm/.yaml` loads in `map_server` |
| 3 | `amcl` + `move_base`, drive to 3 floor places, save `places.yaml` | robot reaches all 3 |
| 4 | `vision_lite3`: YOLO + solvePnP + per-class topics, calibrate camera | `z` within a few cm of tape measure at 1.5 m |
| 5 | `mission_fsm` with a hard-coded place list, scan, confirm, center, result topic, signal | full run without LLM/GUI |
| 6 | Web GUI: video, map, place marking, state | works over rosbridge |
| 7 | `llm_parser` (Groq + fallback) | `go to kitchen and find apple` runs the whole flow |
| 8 | Robot time-slot test: one place without the target, distractors, failures, rosbag | "not found" reported correctly |
| 9 | Report (≤ 6 pages each), demo video | submitted |

---

## 13. Open questions

- Lite3 ROS distro, exact LiDAR and camera topics, and the velocity command topic (§10).
- LED eyes / sound / motion: which one is controllable through the SDK?
- Which YOLO classes do we train or use for the demo target (target is decided at demo time)? Use a general model
  (e.g. COCO `apple`, `bottle`, `cup`) plus `object_size_m` per class.
- `PICK_DROP` without a gripper: only center + signal?
- Run vision on the robot's computer or on a laptop over the network?
