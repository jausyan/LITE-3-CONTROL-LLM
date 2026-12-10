# Search mission with the Deep Robotics Lite3 — report

> One report per student, **max 6 pages**. Replace every `<...>` and delete the
> hints. Keep the FSM diagram and the result tables; they carry most of the marks.

| | |
|---|---|
| Student | `<name>` |
| Group | 2 |
| Individual task | `<route navigation / forward + 90° / vision / ...>` |
| Date | `<date>` |

## 1. Task

`<2–3 sentences: the robot must map the arena, reach at least three marked
places, find a requested object at each place, signal when it is found, report
"not found" when it is absent, and never stop on a single failure.>`

## 2. System architecture

`<One paragraph + the package table from README §2. Say what runs on the robot
(ROS 1 Noetic) and what is optional (web GUI).>`

```
camera -> vision_lite3 -> /vision_lite3/confirmed/<class>
LiDAR  -> hdl_localization -> move_base -> /cmd_vel
mission_fsm -> move_base goal per place, /mission/result, wiggle + beep
```

## 3. State machine and failure handling

![FSM](../ros1/src/lite3_mission/docs/fsm.png)

`<Explain IDLE -> NAVIGATE -> SCAN -> SIGNAL -> NEXT -> DONE and the two failure
states NAV_FAILED / NOT_FOUND. Mention timeouts and /mission/stop.>`

| Failure | Detection | Reaction |
|---|---|---|
| goal aborted / rejected | `move_base` result | `NAV_FAILED`, next place |
| goal timeout | `nav_timeout_s` | cancel goal, `NAV_FAILED`, next place |
| object absent | full turn without confirmation | `NOT_FOUND`, next place |
| false alarm | n-of-m + 1 s hold + confidence | no `FOUND` |
| operator stop | `/mission/stop` | zero velocity, cancel goal |

## 4. Search and detection strategy (why)

`<Explain the one-full-turn scan: forward-facing narrow camera, one known pose,
repeatable, no extra navigation. Explain n-of-m (5 of 8), 1 s hold and
min_confidence: a single frame or a distractor cannot trigger FOUND. Mention
that the robot signals from the scan pose and does not approach the object.>`

## 5. Individual control programs

### 5.1 Route navigation

`<Describe lite3_nav/navigate_route: reads config/route.yaml, sends one
move_base goal per place, prints status/time per goal, continues after a
failure, refuses unknown place names. Include the command and a sample output.>`

### 5.2 Forward + 90°

`<Describe lite3_sequence/forward_turn: moveForward(distance) then
rotateByDegree(90), dry-run by default, abort on timeout / lost odometry /
moving away. Include the command and the state log.>`

## 6. Results

Environment: `<arena, map name, date, robot id>`.

| Place | Target present? | Reach status | Result | Confidence | Time |
|---|---|---|---|---|---|
| place1 | yes / no | reached / failed | FOUND / NOT_FOUND / NAV_FAILED | 0.00 | 00 s |
| place2 | | | | | |
| place3 | | | | | |

Summary: `<places reached / total, found / places with target, false positives,
average navigation time, average scan time.>`

`<Attach 1–2 screenshots: RViz/map with the robot, and the camera view with the
detected target. Reference the bag and the video.>`

## 7. Failure analysis

`<What went wrong in the test runs (localization drift, a goal that timed out, a
distractor, a missed detection), what the cause was, and what was changed or
would be changed. Honest numbers are better than a perfect table.>`

## 8. Conclusion

`<Did the robot meet the assignment? What is still missing / next step?>`

## Appendix — how to reproduce

```bash
export SSHPASS='<password>'
ros1/script/sync_robot.sh build
# on the robot:
script/place.sh save place1   # at each floor mark
script/launch_vision.sh
script/record_bag.sh demo
script/mission.sh execute target:=apple places:=place1,place2,place3
```

Deliverables: map in `maps/<name>/`, waypoints in `config/places.yaml`, route in
`config/route.yaml`, bag in `bags/demo.bag`, video link: `<link>`.
