"""Waypoint file, same format as lite3_nav places.yaml: places: {name: {x, y, yaw}}."""
import math
import os
import re
import threading

import yaml

NAME_RE = re.compile(r'^[A-Za-z0-9_-]{1,32}$')


class WaypointStore:
    def __init__(self, path):
        self.path = os.path.expanduser(path)
        self.lock = threading.Lock()

    def _load(self):
        if not os.path.exists(self.path):
            return {}
        with open(self.path) as f:
            doc = yaml.safe_load(f) or {}
        return doc.get('places') or {}

    def _save(self, places):
        os.makedirs(os.path.dirname(self.path), exist_ok=True)
        tmp = self.path + '.tmp'
        with open(tmp, 'w') as f:
            yaml.safe_dump({'places': places}, f, default_flow_style=None)
        os.replace(tmp, self.path)

    def list(self):
        with self.lock:
            return {k: dict(v) for k, v in self._load().items()}

    def get(self, name):
        return self.list().get(name)

    def put(self, name, x, y, yaw):
        if not NAME_RE.match(str(name)):
            raise ValueError('name must be 1-32 chars of letters, digits, _ or -')
        vals = [float(x), float(y), float(yaw)]
        if not all(math.isfinite(v) for v in vals):
            raise ValueError('x, y, yaw must be finite numbers')
        with self.lock:
            places = self._load()
            places[name] = {'x': round(vals[0], 3), 'y': round(vals[1], 3), 'yaw': round(vals[2], 3)}
            self._save(places)
        return places[name]

    def delete(self, name):
        with self.lock:
            places = self._load()
            if name not in places:
                return False
            del places[name]
            self._save(places)
            return True
