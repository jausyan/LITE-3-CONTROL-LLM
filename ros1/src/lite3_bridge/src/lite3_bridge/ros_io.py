"""The real backend: rospy + tf. Runs on the robot (ROS 1 Noetic)."""
import math
import threading
import time

import numpy as np
import rosnode
import rospy
import tf
from actionlib_msgs.msg import GoalID, GoalStatusArray
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import LaserScan, PointCloud2

from .backend import Backend
from .codec import encode_cloud, encode_grid, thin, yaw_from_quat

GOAL_STATUS = ['PENDING', 'ACTIVE', 'PREEMPTED', 'SUCCEEDED', 'ABORTED', 'REJECTED',
               'PREEMPTING', 'RECALLING', 'RECALLED', 'LOST']


class RosBackend(Backend):
    def __init__(self, map_frame='map', base_frame='base_link', slam_topic='/projected_map',
                 static_topic='/map', scan_topic='/scan', scan_max_points=360, rate_hz=5.0,
                 cloud_topic_slam='/hdl_graph_slam/map_points', cloud_topic_static='/globalmap'):
        self.map_frame, self.base_frame = map_frame, base_frame
        self.scan_max = scan_max_points
        self.rate = rate_hz
        self.lock = threading.Lock()
        self.raw = {'slam': None, 'static': None}
        self.cache = {'slam': (None, None), 'static': (None, None)}   # (stamp key, payload)
        self.pose = None
        self.pose_t = 0.0
        self.points = []
        self.scan_t = 0.0
        self.odom_t = 0.0
        self.goal = {'status': 'NONE', 'text': '', 'id': ''}
        self.nodes_t, self.nodes = 0.0, []
        self.cloud_raw = {'slam': None, 'static': None}
        self.cloud_cache = {'slam': (None, None), 'static': (None, None)}

        self.tf = tf.TransformListener()
        rospy.Subscriber(slam_topic, OccupancyGrid, lambda m: self._on_grid('slam', m), queue_size=1)
        rospy.Subscriber(static_topic, OccupancyGrid, lambda m: self._on_grid('static', m), queue_size=1)
        rospy.Subscriber(cloud_topic_slam, PointCloud2, lambda m: self._on_cloud('slam', m), queue_size=1, buff_size=2 ** 26)
        rospy.Subscriber(cloud_topic_static, PointCloud2, lambda m: self._on_cloud('static', m), queue_size=1, buff_size=2 ** 26)
        rospy.Subscriber(scan_topic, LaserScan, self._on_scan, queue_size=1)
        rospy.Subscriber('/odom', Odometry, lambda m: setattr(self, 'odom_t', time.time()), queue_size=1)
        rospy.Subscriber('/move_base/status', GoalStatusArray, self._on_status, queue_size=1)
        self.goal_pub = rospy.Publisher('/move_base_simple/goal', PoseStamped, queue_size=1)
        self.cancel_pub = rospy.Publisher('/move_base/cancel', GoalID, queue_size=1)
        self.init_pub = rospy.Publisher('/initialpose', PoseWithCovarianceStamped, queue_size=1)

    def start(self):
        rospy.Timer(rospy.Duration(1.0 / self.rate), self._tick)

    # ----- callbacks
    def _on_grid(self, kind, msg):
        with self.lock:
            self.raw[kind] = msg

    def _on_cloud(self, kind, msg):
        with self.lock:
            self.cloud_raw[kind] = msg

    def _xyz(self, msg):
        off = {f.name: f.offset for f in msg.fields if f.datatype == 7}      # FLOAT32
        if not all(k in off for k in 'xyz'):
            return np.zeros((0, 3), np.float32)
        n = msg.width * msg.height
        buf = np.frombuffer(msg.data, dtype=np.uint8, count=n * msg.point_step).reshape(n, msg.point_step)
        return np.stack([buf[:, off[k]:off[k] + 4].copy().view('<f4')[:, 0] for k in 'xyz'], axis=1)

    def cloud(self, kind):
        with self.lock:
            m = self.cloud_raw.get(kind)
            if m is None:
                return None
            key = (m.header.stamp.secs, m.header.stamp.nsecs, m.width * m.height)
            if self.cloud_cache[kind][0] == key:
                return self.cloud_cache[kind][1]
        payload = encode_cloud(self._xyz(m), '%d.%09d.%d' % key)
        with self.lock:
            self.cloud_cache[kind] = (key, payload)
        return payload

    def _on_scan(self, msg):
        try:
            trans, rot = self.tf.lookupTransform(self.map_frame, msg.header.frame_id, rospy.Time(0))
        except Exception:
            return
        ang = msg.angle_min + np.arange(len(msg.ranges)) * msg.angle_increment
        r = np.asarray(msg.ranges, dtype=np.float64)
        ok = np.isfinite(r) & (r > msg.range_min) & (r < msg.range_max)
        yaw = yaw_from_quat(*rot)
        lx, ly = r[ok] * np.cos(ang[ok]), r[ok] * np.sin(ang[ok])
        mx = trans[0] + lx * math.cos(yaw) - ly * math.sin(yaw)
        my = trans[1] + lx * math.sin(yaw) + ly * math.cos(yaw)
        pts = [[round(float(a), 2), round(float(b), 2)] for a, b in zip(mx, my)]
        with self.lock:
            self.points = thin(pts, self.scan_max)
            self.scan_t = time.time()

    def _on_status(self, msg):
        if msg.status_list:
            s = msg.status_list[-1]
            with self.lock:
                self.goal = {'status': GOAL_STATUS[s.status] if s.status < len(GOAL_STATUS) else str(s.status),
                             'text': s.text, 'id': s.goal_id.id}

    def _tick(self, _):
        try:
            trans, rot = self.tf.lookupTransform(self.map_frame, self.base_frame, rospy.Time(0))
        except Exception:
            return
        with self.lock:
            self.pose = {'x': round(trans[0], 3), 'y': round(trans[1], 3),
                         'yaw': round(yaw_from_quat(*rot), 3)}
            self.pose_t = time.time()

    # ----- Backend
    def state(self):
        now = time.time()
        with self.lock:
            stamps = {}
            for k in ('slam', 'static'):
                m = self.raw[k]
                stamps[k] = None if m is None else '%d.%09d' % (m.header.stamp.secs, m.header.stamp.nsecs)
            return {
                'pose': self.pose if now - self.pose_t < 2.0 else None,
                'pose_age': round(now - self.pose_t, 2) if self.pose_t else None,
                'lidar_age': round(now - self.scan_t, 2) if self.scan_t else None,
                'odom_age': round(now - self.odom_t, 2) if self.odom_t else None,
                'goal': dict(self.goal),
                'map_stamp': stamps,
            }

    def grid(self, kind):
        with self.lock:
            m = self.raw.get(kind)
            if m is None:
                return None
            key = (m.header.stamp.secs, m.header.stamp.nsecs, m.info.width, m.info.height)
            if self.cache[kind][0] == key:
                return self.cache[kind][1]
        o = m.info.origin
        payload = encode_grid(m.info.width, m.info.height, m.info.resolution,
                              o.position.x, o.position.y,
                              yaw_from_quat(o.orientation.x, o.orientation.y, o.orientation.z, o.orientation.w),
                              m.data, '%d.%09d' % key[:2])
        with self.lock:
            self.cache[kind] = (key, payload)
        return payload

    def scan(self):
        with self.lock:
            return list(self.points) if time.time() - self.scan_t < 2.0 else []

    def _pose_msg(self, cls, x, y, yaw):
        m = cls()
        m.header.frame_id = self.map_frame
        m.header.stamp = rospy.Time.now()
        return m

    def send_goal(self, x, y, yaw):
        m = PoseStamped()
        m.header.frame_id = self.map_frame
        m.header.stamp = rospy.Time.now()
        m.pose.position.x, m.pose.position.y = x, y
        m.pose.orientation.z, m.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.goal_pub.publish(m)

    def cancel_goal(self):
        self.cancel_pub.publish(GoalID())

    def set_initial_pose(self, x, y, yaw):
        m = PoseWithCovarianceStamped()
        m.header.frame_id = self.map_frame
        m.header.stamp = rospy.Time.now()
        m.pose.pose.position.x, m.pose.pose.position.y = x, y
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        m.pose.covariance[0] = m.pose.covariance[7] = 0.25
        m.pose.covariance[35] = 0.07
        self.init_pub.publish(m)

    def node_exists(self, name):
        if time.time() - self.nodes_t > 2.0:
            try:
                self.nodes = rosnode.get_node_names()
            except Exception:
                self.nodes = []
            self.nodes_t = time.time()
        return name in self.nodes
