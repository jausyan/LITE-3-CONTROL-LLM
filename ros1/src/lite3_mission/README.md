# lite3_mission — autonomous search FSM (ROS 1 Noetic)

![FSM](docs/fsm.png)

One node, one explicit state machine: visit the marked places, look for the
target object at each place, publish a result, signal when found, and always
continue with the next place.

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

Every place ends with **exactly one** `lite3_msgs/SearchResult`
(`FOUND | NOT_FOUND | NAV_FAILED`) and the mission never stops early.

## Why this search strategy

* The Lite3 camera is forward-facing with a narrow field of view, so at a place
  the robot turns in place one full circle (~0.35 rad/s, ~18 s). This covers the
  place from one known, repeatable pose and needs no extra navigation.
* The robot stops and signals as soon as the target is confirmed; it does not
  drive to the object. The assignment only requires detecting and reporting, and
  approaching would add collision risk and time for no extra marks.
* **No false alarms:** the trigger is `vision_lite3`'s n-of-m confirmer (5 of the
  last 8 frames) *and* the target must then stay confirmed for
  `confirm_hold_s` (default 1 s) *and* keep `confidence >= min_confidence`.
  A single frame can never trigger a FOUND.
* **Not found is cheap:** a full turn without confirmation is a definitive
  `NOT_FOUND` for that place, which is exactly what the demo needs.

## Build

The package is part of the `ros1/` catkin workspace on the robot:

```bash
source ros1/script/env.sh
ros1/script/build.sh          # catkin_make, lands in ~/lite3_ws
```

No dependencies beyond the packages already in the workspace
(`rospy`, `actionlib`, `move_base_msgs`, `tf2_ros`, `lite3_msgs`).

## Run

```bash
# 1. simulation: no robot, no motion, fake navigation and fake detections.
#    It also works with no places.yaml at all (names are simulated at 0,0,0):
ros1/script/mission.sh sim places:=place1,place2,place3 \
  sim_found:=place2 sim_nav_fail:=place3

# 2. real run (robot MOVES; stand it up, clear the area, hold the e-stop)
ros1/script/mission.sh execute

# 3. real run with explicit target and place order
ros1/script/mission.sh execute target:=bottle places:=place1,place2,place3

# 4. record the bag before starting the mission (deliverable)
ros1/script/record_bag.sh demo
```

The default `places: []` means "visit every place from `config/places.yaml`".
Places are saved with the existing `ros1/script/place.sh save <name>`.

`execute:=false` is the default on purpose: starting the node never moves the
robot until you say `execute`.

## Configuration (`config/mission.yaml`)

| Param | Default | Meaning |
|---|---|---|
| `target_class` | `apple` | must match an entry of `class_names` in `vision_lite3.yaml` |
| `places` | `[]` | names in visiting order; empty = all from the places file |
| `nav_timeout_s` | 90 | move_base goal timeout → `NAV_FAILED` |
| `scan_speed` | 0.35 | rad/s while turning in place |
| `scan_min_angle_deg` | 350 | stop the scan after this much rotation |
| `scan_timeout_s` | 40 | hard scan limit |
| `confirm_hold_s` | 1.0 | extra confirmation time on top of n-of-m |
| `min_confidence` | 0.5 | minimum YOLO confidence |
| `cmd_topic` | `/cmd_vel` | use `/lite3/cmd_vel_in` if `lite3_driver` gate runs |
| `signal/*` | | body wiggle angle/speed, pause, beep command |
| `sim/*` | | fake navigation time, fake scan time, places with target, places that fail |
| `results_file` | `""` | optional CSV, one row per place (for the report) |

## Interfaces

| Topic / action | Type | Direction |
|---|---|---|
| `/vision_lite3/confirmed/<class>` | `std_msgs/Bool` | in (n-of-m confirmer) |
| `/vision_lite3/detections` | `lite3_msgs/DetectionArray` | in (confidence, distractors) |
| `/mission/stop` | `std_msgs/Empty` | in (emergency stop of the mission) |
| `/mission/state` | `std_msgs/String` (latched) | out: `NAVIGATE:place1`, `SCAN:place1`, `SIGNAL:place1`, `DONE` |
| `/mission/result` | `lite3_msgs/SearchResult` | out: place, class, confidence, status, pose |
| `move_base` | `move_base_msgs/MoveBaseAction` | action client |
| `<cmd_topic>` | `geometry_msgs/Twist` | out: rotation for SCAN and SIGNAL |

The signal is a body wiggle (left 20°, right 40°, left 20°, ending at the start
heading) plus a beep (`aplay`/`espeak`, non-fatal if missing) plus the required
`/mission/result`. LED "eyes" can be added in `beep()`/`do_signal()` if the
robot exposes a command for them.

## Failure handling

| Failure | What happens |
|---|---|
| place missing from the file | `NAV_FAILED`, next place |
| move_base aborts/rejects | `NAV_FAILED`, next place |
| move_base timeout | goal cancelled, `NAV_FAILED`, next place |
| no target after a full circle | `NOT_FOUND`, next place |
| one frame detection / distractor | ignored (n-of-m + hold + confidence) |
| vision node not running | all places `NOT_FOUND` + a warning in the log |
| `/mission/stop` or Ctrl-C | zero velocity, goal cancelled, `STOPPED` |

## Before the demo (checklist)

1. `places.yaml` has ≥3 places, all reachable (`place.sh go ... _repeat:=3`).
2. `vision_lite3` runs with the target class in `class_names` and a model that
   contains it; `rostopic echo /vision_lite3/confirmed/<class>` reacts to the
   object and stays quiet on distractors.
3. `script/mission.sh sim ...` completes and prints the expected summary.
4. One real run with the target present, one with the place empty.
5. Bag + phone video of the final run.
