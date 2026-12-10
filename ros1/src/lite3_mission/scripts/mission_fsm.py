#!/usr/bin/env python3
"""Autonomous search mission for the Deep Robotics Lite3 (ROS 1 Noetic).

The mission is one explicit state machine.  Every place ends with exactly one
SearchResult and the mission always continues with the next place:

    IDLE --> NAVIGATE --> SCAN --> SIGNAL --> NEXT --> (next place) --> DONE
               |            |
               | timeout    | 360 deg, no confirmed target
               v            v
          NAV_FAILED     NOT_FOUND
               \\            /
                +--> NEXT -+

* NAVIGATE : move_base goal for the place from places.yaml (timeout -> NAV_FAILED).
* SCAN     : turn in place one full circle, stop when the target class is
             confirmed over several frames (vision_lite3 does n-of-m) and stays
             confirmed for `confirm_hold_s` seconds -> SIGNAL, else NOT_FOUND.
* SIGNAL   : publish /mission/result, wiggle the body, beep, pause.
* NEXT     : next place or DONE.

Safety: `execute` defaults to false.  In that mode nothing is sent to the robot,
navigation is simulated and `sim/found` / `sim/nav_fail` let the whole FSM be
tested off-robot (e.g. a rehearsal before the demo).

Topics
  in  /vision_lite3/confirmed/<class>  std_msgs/Bool
  in  /vision_lite3/detections         lite3_msgs/DetectionArray
  in  /mission/stop                    std_msgs/Empty
  out /mission/state                   std_msgs/String (latched)
  out /mission/result                  lite3_msgs/SearchResult
  out <cmd_topic>                      geometry_msgs/Twist   (/cmd_vel by default)
  act move_base                        move_base_msgs/MoveBaseAction

Parameters: see config/mission.yaml.  Run: script/mission.sh (simulation) or
script/mission.sh execute target:=apple.
"""

import math
import os
import subprocess
import sys
import time
from enum import Enum

import actionlib
import rospy
import tf2_ros
import yaml
from actionlib_msgs.msg import GoalStatus
from geometry_msgs.msg import Pose, Twist
from lite3_msgs.msg import DetectionArray, SearchResult
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from std_msgs.msg import Bool, Empty, String


def normalize_angle(a):
    """Wrap an angle to (-pi, pi]."""
    while a > math.pi:
        a -= 2.0 * math.pi
    while a <= -math.pi:
        a += 2.0 * math.pi
    return a


def clamp(v, lim):
    return max(-lim, min(lim, v))


def as_list(value, sep=','):
    """Accept a YAML list, a comma separated string or an empty value."""
    if value is None:
        return []
    if isinstance(value, (list, tuple)):
        return [str(v) for v in value if str(v)]
    text = str(value).strip()
    if not text:
        return []
    return [p.strip() for p in text.split(sep) if p.strip()]


class State(Enum):
    IDLE = 'IDLE'
    NAVIGATE = 'NAVIGATE'
    SCAN = 'SCAN'
    SIGNAL = 'SIGNAL'
    NEXT = 'NEXT'
    DONE = 'DONE'


class MissionFSM(object):
    def __init__(self):
        rospy.init_node('mission_fsm')

        # ---------------------------------------------------------------- params
        self.frame_id = rospy.get_param('~frame_id', 'map')
        self.base_frame = rospy.get_param('~base_frame', 'base_link')
        self.execute = bool(rospy.get_param('~execute', False))

        self.places = as_list(rospy.get_param('~places', []))
        self.places_file = os.path.expanduser(
            rospy.get_param('~places_file', 'config/places.yaml'))
        self.target_class = str(rospy.get_param('~target_class', 'apple'))

        self.nav_timeout_s = float(rospy.get_param('~nav_timeout_s', 90.0))
        self.nav_server_wait_s = float(rospy.get_param('~nav_server_wait_s', 20.0))

        self.scan_speed = float(rospy.get_param('~scan_speed', 0.35))
        self.scan_timeout_s = float(rospy.get_param('~scan_timeout_s', 40.0))
        self.scan_min_angle_deg = float(rospy.get_param('~scan_min_angle_deg', 350.0))
        self.confirm_hold_s = float(rospy.get_param('~confirm_hold_s', 1.0))
        self.min_confidence = float(rospy.get_param('~min_confidence', 0.5))

        self.cmd_topic = str(rospy.get_param('~cmd_topic', '/cmd_vel'))

        self.start_delay_s = float(rospy.get_param('~start_delay_s', 2.0))
        self.stop_on_signal = bool(rospy.get_param('~stop_on_signal', False))

        self.wiggle_delta_deg = float(rospy.get_param('~signal/wiggle_delta_deg', 20.0))
        self.wiggle_speed = float(rospy.get_param('~signal/wiggle_speed', 0.5))
        self.signal_pause_s = float(rospy.get_param('~signal/pause_s', 2.0))
        self.sound_cmd = str(rospy.get_param('~signal/sound_cmd', ''))

        self.sim_nav_s = float(rospy.get_param('~sim/nav_s', 1.0))
        self.sim_scan_s = float(rospy.get_param('~sim/scan_s', 1.5))
        self.sim_found = as_list(rospy.get_param('~sim/found', []))
        self.sim_nav_fail = as_list(rospy.get_param('~sim/nav_fail', []))

        self.results_file = os.path.expanduser(rospy.get_param('~results_file', ''))

        # ------------------------------------------------------------ waypoints
        self.place_db = self._load_places(self.places_file)
        if not self.places:
            self.places = sorted(self.place_db.keys())
            rospy.loginfo("no ~places given: visiting all %d places from %s",
                          len(self.places), self.places_file)

        # ------------------------------------------------------------- runtime
        self.rate = rospy.Rate(20.0)
        self.index = 0
        self.stop_requested = False

        self.confirmed = False
        self.confirmed_since = None
        self.conf_stamp = None
        self.target_conf = 0.0
        self.det_stamp = None
        self.det_msgs = 0
        self.seen_classes = {}
        self.scanning = False
        self.scan_warned = False

        self.results = []
        self.nav = None
        self.nav_ready = False

        # --------------------------------------------------------------- TF
        self.tf_buffer = tf2_ros.Buffer(cache_time=rospy.Duration(10.0))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)

        # --------------------------------------------------------- interfaces
        self.cmd_pub = rospy.Publisher(self.cmd_topic, Twist, queue_size=1)
        self.state_pub = rospy.Publisher('/mission/state', String, queue_size=1,
                                         latch=True)
        self.result_pub = rospy.Publisher('/mission/result', SearchResult, queue_size=10)
        rospy.Subscriber('/mission/stop', Empty, self.on_stop, queue_size=1)

        confirmed_topic = '/vision_lite3/confirmed/' + self.target_class.replace(' ', '_')
        rospy.Subscriber(confirmed_topic, Bool, self.on_confirmed, queue_size=1)
        rospy.Subscriber('/vision_lite3/detections', DetectionArray,
                         self.on_detections, queue_size=1)

        rospy.on_shutdown(self.on_shutdown)

        rospy.loginfo("lite3_mission: %d places %s, target '%s', execute=%s, cmd=%s",
                      len(self.places), self.places, self.target_class,
                      self.execute, self.cmd_topic)

    # ================================================================ config
    @staticmethod
    def _load_places(path):
        try:
            with open(path) as f:
                doc = yaml.safe_load(f) or {}
            places = doc.get('places') or {}
            return {str(k): v for k, v in places.items()}
        except Exception as e:                                # noqa: BLE001
            rospy.logwarn("cannot read places file %s: %s", path, e)
            return {}

    # ================================================================ vision
    def on_confirmed(self, msg):
        now = rospy.Time.now()
        self.confirmed = bool(msg.data)
        self.conf_stamp = now
        if self.confirmed:
            if self.confirmed_since is None:
                self.confirmed_since = now
        else:
            self.confirmed_since = None

    def on_detections(self, msg):
        self.det_msgs += 1
        self.det_stamp = rospy.Time.now()
        best = 0.0
        seen = self.seen_classes.setdefault(self.current_place(), set())
        for d in msg.detections:
            if self.scanning and d.confidence >= self.min_confidence:
                seen.add(d.class_name)
            if d.class_name == self.target_class:
                best = max(best, float(d.confidence))
        self.target_conf = best

    def confirmed_now(self):
        """The target is confirmed right now, recently, and with enough confidence."""
        if not self.confirmed or self.conf_stamp is None:
            return False
        if (rospy.Time.now() - self.conf_stamp).toSec() > 1.0:
            return False
        if self.det_stamp is None:
            return True                      # confirmed implies recent detections
        if (rospy.Time.now() - self.det_stamp).toSec() > 1.0:
            return False
        return self.target_conf >= self.min_confidence

    # ============================================================== helpers
    def current_place(self):
        if 0 <= self.index < len(self.places):
            return self.places[self.index]
        return ''

    def set_state(self, text):
        self.state_pub.publish(String(data=text))
        rospy.loginfo("[mission] %s", text)

    def pose(self):
        """(x, y, yaw) of base_frame in the map frame, or None."""
        try:
            tr = self.tf_buffer.lookup_transform(
                self.frame_id, self.base_frame, rospy.Time(0), rospy.Duration(0.1))
        except Exception:                                     # noqa: BLE001
            return None
        t = tr.transform.translation
        q = tr.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return t.x, t.y, yaw

    def yaw(self):
        p = self.pose()
        return None if p is None else p[2]

    def send_vel(self, vx=0.0, vy=0.0, wz=0.0):
        if not self.execute:
            return
        t = Twist()
        t.linear.x = vx
        t.linear.y = vy
        t.angular.z = wz
        self.cmd_pub.publish(t)

    def stop_robot(self):
        self.send_vel(0.0, 0.0, 0.0)

    def sleep(self, seconds):
        end = time.time() + max(0.0, float(seconds))
        while time.time() < end and not rospy.is_shutdown() and not self.stop_requested:
            self.rate.sleep()

    def on_stop(self, _msg):
        rospy.logwarn("STOP requested on /mission/stop")
        self.stop_requested = True
        self.stop_robot()
        if self.nav is not None:
            self.nav.cancel_all_goals()

    def on_shutdown(self):
        self.stop_robot()
        if self.nav is not None:
            self.nav.cancel_all_goals()

    def rotate_rel(self, degrees, speed):
        """Turn by `degrees` in place (positive = left), using TF yaw when possible."""
        if not self.execute:
            return
        target = math.radians(degrees)
        start = self.pose()
        if start is None:                       # no TF: fall back to timed rotation
            sign = 1.0 if target >= 0 else -1.0
            end = time.time() + abs(target) / max(0.05, speed)
            while time.time() < end and not rospy.is_shutdown():
                self.send_vel(0.0, 0.0, sign * speed)
                self.rate.sleep()
            self.stop_robot()
            return

        goal = normalize_angle(start[2] + target)
        deadline = time.time() + abs(target) / max(0.05, speed) + 3.0
        while (time.time() < deadline and not rospy.is_shutdown()
               and not self.stop_requested):
            cur = self.pose()
            if cur is None:
                break
            err = normalize_angle(goal - cur[2])
            if abs(err) < math.radians(3.0):
                break
            wz = clamp(1.5 * err, speed)
            if abs(wz) < 0.12:
                wz = math.copysign(0.12, err)
            self.send_vel(0.0, 0.0, wz)
            self.rate.sleep()
        self.stop_robot()

    def beep(self):
        cmd = self.sound_cmd.strip()
        if not cmd or not self.execute:
            return
        try:
            subprocess.Popen(cmd, shell=True, stdout=subprocess.DEVNULL,
                             stderr=subprocess.DEVNULL)
        except Exception as e:                                # noqa: BLE001
            rospy.logwarn("signal sound failed: %s", e)

    # ============================================================== results
    def publish_result(self, place, status, confidence):
        r = SearchResult()
        r.stamp = rospy.Time.now()
        r.place = place
        r.object_class = self.target_class
        r.confidence = float(confidence)
        r.status = status
        p = self.pose()
        if p is not None:
            r.pose = Pose()
            r.pose.position.x = p[0]
            r.pose.position.y = p[1]
            r.pose.position.z = 0.0
            r.pose.orientation.z = math.sin(p[2] / 2.0)
            r.pose.orientation.w = math.cos(p[2] / 2.0)
        self.result_pub.publish(r)
        self.results.append((place, status, float(confidence)))
        rospy.loginfo("[result] place=%s class=%s confidence=%.2f status=%s "
                      "seen=%s", place, r.object_class, r.confidence, status,
                      sorted(self.seen_classes.get(place, set())))
        self._append_csv(r)

    def _append_csv(self, r):
        if not self.results_file:
            return
        try:
            new = not os.path.exists(self.results_file)
            parent = os.path.dirname(self.results_file)
            if parent:
                os.makedirs(parent, exist_ok=True)
            with open(self.results_file, 'a') as f:
                if new:
                    f.write('stamp,place,object_class,confidence,status,x,y,yaw\n')
                p = self.pose()
                x, y, yaw = (p if p else ('', '', ''))
                f.write('%s,%s,%s,%.3f,%s,%s,%s,%s\n' % (
                    r.stamp.to_sec(), r.place, r.object_class, r.confidence,
                    r.status, x, y, yaw))
        except Exception as e:                                # noqa: BLE001
            rospy.logwarn("cannot write results CSV: %s", e)

    # ================================================================ states
    def do_idle(self):
        self.set_state('IDLE')
        if not self.places:
            rospy.logerr("no places: fill %s or pass places:=a,b,c", self.places_file)
            self.set_state('DONE')
            return State.DONE
        self.sleep(self.start_delay_s)
        return State.NAVIGATE if not self.stop_requested else State.DONE

    def ensure_nav(self):
        if self.nav_ready:
            return True
        if self.nav is None:
            self.nav = actionlib.SimpleActionClient('move_base', MoveBaseAction)
        self.nav_ready = self.nav.wait_for_server(
            rospy.Duration(self.nav_server_wait_s))
        if not self.nav_ready:
            rospy.logerr("move_base action server is not available")
        return self.nav_ready

    def do_navigate(self):
        place = self.current_place()
        self.set_state('NAVIGATE:' + place)
        target = self.place_db.get(place)
        if target is None:
            if self.execute:
                rospy.logerr("place '%s' is not in %s", place, self.places_file)
                self.publish_result(place, 'NAV_FAILED', 0.0)
                return State.NEXT
            # Simulation must work off-robot, before any map/places file exists.
            rospy.logwarn("[sim] place '%s' is not in %s - simulating it at 0,0,0",
                          place, self.places_file)
            target = {}

        if not self.execute:                      # simulation
            if place in self.sim_nav_fail:
                rospy.logwarn("[sim] navigation to %s fails", place)
                self.publish_result(place, 'NAV_FAILED', 0.0)
                return State.NEXT
            rospy.loginfo("[sim] reaching %s (x=%.2f y=%.2f yaw=%.2f) in %.1fs",
                          place, float(target.get('x', 0.0)),
                          float(target.get('y', 0.0)), float(target.get('yaw', 0.0)),
                          self.sim_nav_s)
            self.sleep(self.sim_nav_s)
            return State.SCAN

        if not self.ensure_nav():
            self.publish_result(place, 'NAV_FAILED', 0.0)
            return State.NEXT

        goal = MoveBaseGoal()
        goal.target_pose.header.frame_id = self.frame_id
        goal.target_pose.header.stamp = rospy.Time.now()
        goal.target_pose.pose.position.x = float(target.get('x', 0.0))
        goal.target_pose.pose.position.y = float(target.get('y', 0.0))
        goal.target_pose.pose.position.z = 0.0
        yaw = float(target.get('yaw', 0.0))
        goal.target_pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.target_pose.pose.orientation.w = math.cos(yaw / 2.0)

        rospy.loginfo("sending move_base goal for %s", place)
        self.nav.send_goal(goal)
        t0 = rospy.Time.now()
        while not rospy.is_shutdown() and not self.stop_requested:
            st = self.nav.get_state()
            if st == GoalStatus.SUCCEEDED:
                rospy.loginfo("reached %s in %.1fs", place,
                              (rospy.Time.now() - t0).toSec())
                self.stop_robot()
                return State.SCAN
            if st in (GoalStatus.ABORTED, GoalStatus.REJECTED,
                      GoalStatus.PREEMPTED, GoalStatus.RECALLED, GoalStatus.LOST):
                rospy.logwarn("navigation to %s ended with state %d", place, st)
                self.nav.cancel_goal()
                self.stop_robot()
                self.publish_result(place, 'NAV_FAILED', 0.0)
                return State.NEXT
            if (rospy.Time.now() - t0).toSec() > self.nav_timeout_s:
                rospy.logwarn("navigation to %s timed out after %.0fs",
                              place, self.nav_timeout_s)
                self.nav.cancel_goal()
                self.stop_robot()
                self.publish_result(place, 'NAV_FAILED', 0.0)
                return State.NEXT
            self.rate.sleep()

        self.nav.cancel_goal()
        self.stop_robot()
        return State.DONE

    def do_scan(self):
        place = self.current_place()
        self.set_state('SCAN:' + place)

        # fresh confirmation window for this place
        self.confirmed = False
        self.confirmed_since = None
        self.conf_stamp = None
        self.target_conf = 0.0
        self.det_stamp = None
        self.seen_classes.setdefault(place, set())
        self.scanning = True

        t0 = rospy.Time.now()
        prev_yaw = self.yaw()
        have_tf = prev_yaw is not None
        turned = 0.0
        self.scan_warned = False
        min_angle = math.radians(self.scan_min_angle_deg)

        while not rospy.is_shutdown() and not self.stop_requested:
            elapsed = (rospy.Time.now() - t0).toSec()

            if not self.execute:                  # simulation
                self.sleep(0.1)
                if place in self.sim_found and elapsed >= self.sim_scan_s * 0.5:
                    self.target_conf = 0.9
                    self.scanning = False
                    rospy.loginfo("[sim] target '%s' found at %s",
                                  self.target_class, place)
                    return State.SIGNAL
                if elapsed >= self.sim_scan_s:
                    break
                continue

            self.send_vel(0.0, 0.0, self.scan_speed)

            cur = self.yaw()
            if cur is not None:
                have_tf = True
                if prev_yaw is not None:
                    turned += normalize_angle(cur - prev_yaw)
                prev_yaw = cur
                if abs(turned) >= min_angle:
                    rospy.loginfo("scan of %s: full circle done", place)
                    break
            elif elapsed >= self.scan_timeout_s:
                break

            if elapsed > 5.0 and have_tf and abs(turned) < 0.05 and not self.scan_warned:
                self.scan_warned = True
                rospy.logerr("scan: the robot is not turning - check cmd_topic (%s) "
                             "and that the velocity gate / base accepts it",
                             self.cmd_topic)

            if self.confirmed_now():
                self.stop_robot()
                held = 0.0
                if self.confirmed_since is not None:
                    held = (rospy.Time.now() - self.confirmed_since).toSec()
                if held >= self.confirm_hold_s:
                    rospy.loginfo("%s confirmed at %s for %.1fs", self.target_class,
                                  place, held)
                    self.scanning = False
                    return State.SIGNAL
            else:
                self.confirmed_since = None

            if elapsed > self.scan_timeout_s:
                rospy.logwarn("scan of %s timed out", place)
                break
            self.rate.sleep()

        self.scanning = False
        self.stop_robot()
        if self.stop_requested:
            return State.DONE
        if self.det_msgs == 0 and self.execute:
            rospy.logwarn("no DetectionArray messages received: is vision running?")
        self.publish_result(place, 'NOT_FOUND', 0.0)
        return State.NEXT

    def do_signal(self):
        place = self.current_place()
        self.set_state('SIGNAL:' + place)
        self.publish_result(place, 'FOUND', self.target_conf)

        if self.execute:
            rospy.loginfo("SIGNAL at %s: body wiggle + sound", place)
            d = self.wiggle_delta_deg
            for step in (d, -2.0 * d, d):         # left, right, back to start
                if rospy.is_shutdown() or self.stop_requested:
                    break
                self.rotate_rel(step, self.wiggle_speed)
            self.beep()
        self.sleep(self.signal_pause_s)

        if self.stop_on_signal:
            self.stop_requested = True
        return State.NEXT

    def do_next(self):
        self.index += 1
        if self.index >= len(self.places):
            self.set_state('DONE')
            rospy.loginfo("mission summary: %s", self.results)
            return State.DONE
        return State.NAVIGATE

    def do_done(self):
        return State.DONE

    # ================================================================== run
    def run(self):
        handlers = {
            State.IDLE: self.do_idle,
            State.NAVIGATE: self.do_navigate,
            State.SCAN: self.do_scan,
            State.SIGNAL: self.do_signal,
            State.NEXT: self.do_next,
            State.DONE: self.do_done,
        }
        state = State.IDLE
        try:
            while not rospy.is_shutdown() and state != State.DONE:
                if self.stop_requested:
                    self.set_state('STOPPED')
                    break
                nxt = handlers[state]()
                if nxt != state:
                    rospy.loginfo("FSM %s -> %s", state.value, nxt.value)
                state = nxt
        except rospy.ROSInterruptException:
            pass
        finally:
            self.stop_robot()
            if self.nav is not None:
                self.nav.cancel_all_goals()
        # An empty place list is a configuration error, not a successful run.
        return 1 if not self.places else 0


if __name__ == '__main__':
    sys.exit(MissionFSM().run())
