"""A pretend robot for developing the GUI on a laptop (no ROS). Mapping reveals the room around the robot."""
import math
import random
import threading
import time

from .backend import Backend
from .codec import encode_grid

W = H = 160            # cells
RES = 0.05             # 8 m x 8 m
OX = OY = -4.0


def _walls():
    g = [0] * (W * H)
    def rect(x0, y0, x1, y1):
        for j in range(H):
            for i in range(W):
                x, y = OX + i * RES, OY + j * RES
                if x0 <= x <= x1 and y0 <= y <= y1:
                    g[j * W + i] = 100
    rect(-4, -4, 4, -3.9); rect(-4, 3.9, 4, 4); rect(-4, -4, -3.9, 4); rect(3.9, -4, 4, 4)
    rect(-1.0, -4, -0.9, 0.5); rect(1.0, -0.5, 1.1, 4); rect(-3.0, 1.5, -1.5, 1.6)
    return g


class FakeBackend(Backend):
    def __init__(self):
        self.truth = _walls()
        self.seen = [False] * (W * H)
        self.x, self.y, self.yaw = -3.0, -3.0, 0.0
        self.target = None
        self.mapping = False
        self.goal = {'status': 'NONE', 'text': '', 'id': ''}
        self.nodes = set()
        self.lock = threading.Lock()
        self.t = time.time()

    def start(self):
        threading.Thread(target=self._loop, daemon=True).start()

    def _loop(self):
        while True:
            time.sleep(0.1)
            with self.lock:
                if self.target:
                    tx, ty = self.target
                    d = math.hypot(tx - self.x, ty - self.y)
                    if d < 0.1:
                        self.target = None
                        self.goal = {'status': 'SUCCEEDED', 'text': 'Goal reached.', 'id': '1'}
                    else:
                        self.yaw = math.atan2(ty - self.y, tx - self.x)
                        self.x += 0.03 * (tx - self.x) / d
                        self.y += 0.03 * (ty - self.y) / d
                if self.mapping:
                    ci, cj = int((self.x - OX) / RES), int((self.y - OY) / RES)
                    r = int(3.0 / RES)
                    for j in range(max(0, cj - r), min(H, cj + r)):
                        for i in range(max(0, ci - r), min(W, ci + r)):
                            if (i - ci) ** 2 + (j - cj) ** 2 < r * r:
                                self.seen[j * W + i] = True

    def state(self):
        with self.lock:
            return {'pose': {'x': round(self.x, 3), 'y': round(self.y, 3), 'yaw': round(self.yaw, 3)},
                    'pose_age': 0.1, 'lidar_age': 0.2, 'odom_age': 0.2, 'goal': dict(self.goal),
                    'map_stamp': {'slam': str(int(time.time() / 2)), 'static': '1'}}

    def grid(self, kind):
        with self.lock:
            if kind == 'slam':
                data = [(v if s else -1) for v, s in zip(self.truth, self.seen)]
            else:
                data = list(self.truth)
        return encode_grid(W, H, RES, OX, OY, 0.0, data, '1' if kind == 'static' else str(int(time.time() / 2)))

    def cloud(self, kind):
        import numpy as np
        from .codec import encode_cloud
        with self.lock:
            seen = list(self.seen)
        pts = []
        for j in range(H):
            for i in range(W):
                if self.truth[j * W + i] == 100 and (kind == 'static' or seen[j * W + i]):
                    for z in (0.0, 0.2, 0.4, 0.6, 0.8, 1.0, 1.2):
                        pts.append((OX + i * RES, OY + j * RES, z))
        floor = [(OX + i * 0.2, OY + j * 0.2, -0.15) for j in range(40) for i in range(40)]
        return encode_cloud(np.array(pts + floor), str(len(pts)))

    def scan(self):
        with self.lock:
            x, y, yaw = self.x, self.y, self.yaw
        pts = []
        for k in range(180):
            a = yaw + k * 2 * math.pi / 180
            for r in [i * 0.05 for i in range(1, 160)]:
                px, py = x + r * math.cos(a), y + r * math.sin(a)
                i, j = int((px - OX) / RES), int((py - OY) / RES)
                if not (0 <= i < W and 0 <= j < H) or self.truth[j * W + i] == 100:
                    pts.append([round(px, 2), round(py, 2)])
                    break
        return pts

    def send_goal(self, x, y, yaw):
        with self.lock:
            self.target = (x, y)
            self.goal = {'status': 'ACTIVE', 'text': 'moving', 'id': '1'}

    def cancel_goal(self):
        with self.lock:
            self.target = None
            self.goal = {'status': 'PREEMPTED', 'text': 'cancelled', 'id': '1'}

    def set_initial_pose(self, x, y, yaw):
        with self.lock:
            self.x, self.y, self.yaw = x, y, yaw

    def node_exists(self, name):
        return False

    # the fake process manager does not run ROS: mirror its state here
    def set_mapping(self, on):
        self.mapping = on
