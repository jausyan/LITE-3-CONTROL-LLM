import json
import os
import sys
import tempfile
import threading
import unittest
import urllib.request
import urllib.error

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))

from lite3_bridge import codec
from lite3_bridge.api import App, serve
from lite3_bridge.fake import FakeBackend
from lite3_bridge.procs import ProcessManager
from lite3_bridge.waypoints import WaypointStore


class CodecTest(unittest.TestCase):
    def test_roundtrip_and_unknown(self):
        p = codec.encode_grid(3, 2, 0.05, -1.0, -2.0, 0.0, [-1, 0, 100, 50, 0, 120], '1')
        self.assertEqual(list(codec.decode_grid(p)), [255, 0, 100, 50, 0, 100])
        self.assertEqual(p['width'], 3)

    def test_size_mismatch(self):
        with self.assertRaises(ValueError):
            codec.encode_grid(3, 3, 0.05, 0, 0, 0, [0, 1], '1')

    def test_cloud_roundtrip(self):
        import numpy as np
        pts = np.array([[1.0, 2.0, 0.5], [1.01, 2.01, 0.51], [5.0, -3.0, 1.2], [float('nan'), 0, 0]])
        p = codec.encode_cloud(pts, 's')
        out = codec.decode_cloud(p)
        self.assertEqual(p['count'], 2)                     # nan dropped, near points share a voxel
        self.assertAlmostEqual(float(out[-1][1]), -3.0, places=2)

    def test_thin(self):
        self.assertEqual(len(codec.thin(list(range(1000)), 100)), 100)
        self.assertEqual(codec.thin([1, 2], 100), [1, 2])

    def test_yaw(self):
        self.assertAlmostEqual(codec.yaw_from_quat(0, 0, 0.7071068, 0.7071068), 1.5708, places=3)


class GridCleanTest(unittest.TestCase):
    def test_speckles_removed_walls_kept(self):
        import numpy as np
        from lite3_bridge import gridclean as g
        img = np.full((40, 40), g.FREE, np.uint8)
        img[10, 10] = g.OCC; img[20:22, 5:7] = g.OCC           # speckles
        img[30, 3:37] = g.OCC                                   # a wall
        img[15, 15] = g.UNK                                     # hole in free space
        out, st = g.clean(img)
        self.assertTrue((out[30, 3:37] == g.OCC).all())
        self.assertEqual(int((out[:25] < 100).sum()), 0)
        self.assertEqual(out[15, 15], g.FREE)
        self.assertEqual(st['removed_blobs'], 2)

    def test_file_roundtrip_keeps_raw(self):
        import numpy as np
        from lite3_bridge import gridclean as g
        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, 'm.pgm')
            img = np.full((20, 20), g.FREE, np.uint8); img[5, 5] = g.OCC
            g.write_pgm(p, img)
            st = g.clean_file(p)
            self.assertEqual((st['occupied_before'], st['occupied_after']), (1, 0))
            self.assertTrue(os.path.exists(os.path.join(d, 'm.raw.pgm')))
            self.assertEqual(g.read_pgm(p)[0].shape, (20, 20))


class WaypointTest(unittest.TestCase):
    def test_put_list_delete(self):
        with tempfile.TemporaryDirectory() as d:
            s = WaypointStore(os.path.join(d, 'config', 'wp.yaml'))
            s.put('kitchen', 1.23456, 2, 0.5)
            self.assertEqual(s.list()['kitchen'], {'x': 1.235, 'y': 2.0, 'yaw': 0.5})
            self.assertTrue(s.delete('kitchen'))
            self.assertFalse(s.delete('kitchen'))

    def test_bad_input(self):
        with tempfile.TemporaryDirectory() as d:
            s = WaypointStore(os.path.join(d, 'wp.yaml'))
            for bad in ('', 'a b', '../x', 'x' * 40):
                with self.assertRaises(ValueError):
                    s.put(bad, 0, 0, 0)
            with self.assertRaises(ValueError):
                s.put('ok', float('nan'), 0, 0)


class ApiTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory()
        cls.backend = FakeBackend()
        cls.procs = ProcessManager(cls.tmp.name, '.', fake=True)
        cls.app = App(cls.backend, WaypointStore(os.path.join(cls.tmp.name, 'wp.yaml')), cls.procs)
        cls.srv = serve(cls.app, '127.0.0.1', 0)
        cls.base = 'http://127.0.0.1:%d' % cls.srv.server_address[1]

    @classmethod
    def tearDownClass(cls):
        cls.procs.stop_all()
        cls.srv.shutdown()
        cls.tmp.cleanup()

    def call(self, method, path, body=None):
        req = urllib.request.Request(self.base + path, method=method,
                                     data=json.dumps(body).encode() if body is not None else None,
                                     headers={'Content-Type': 'application/json'})
        try:
            with urllib.request.urlopen(req, timeout=5) as r:
                return r.status, json.loads(r.read().decode())
        except urllib.error.HTTPError as e:
            return e.code, json.loads(e.read().decode())

    def test_01_state_and_idle(self):
        code, s = self.call('GET', '/api/state')
        self.assertEqual(code, 200)
        self.assertEqual(s['mode'], 'idle')
        self.assertIn('pose', s)

    def test_02_goal_refused_when_idle(self):
        code, r = self.call('POST', '/api/goal', {'x': 1, 'y': 1})
        self.assertEqual(code, 409)

    def test_03_waypoints(self):
        self.assertEqual(self.call('POST', '/api/waypoints', {'name': 'room', 'x': 1, 'y': 2, 'yaw': 0.3})[0], 200)
        self.assertEqual(self.call('GET', '/api/waypoints')[1]['room']['x'], 1.0)
        self.assertEqual(self.call('POST', '/api/waypoints', {'name': 'bad name', 'x': 1, 'y': 2})[0], 400)
        self.assertTrue(self.call('DELETE', '/api/waypoints/room')[1]['deleted'])

    def test_04_slam_cycle_and_save(self):
        self.assertEqual(self.call('POST', '/api/slam/start')[0], 200)
        self.assertEqual(self.call('GET', '/api/state')[1]['mode'], 'mapping')
        self.assertEqual(self.call('POST', '/api/slam/start')[1].get('note'), 'already running')
        self.assertEqual(self.call('POST', '/api/localization/start', {'map': 'x'})[0], 409)
        code, m = self.call('GET', '/api/map')
        self.assertEqual((code, m['source']), (200, 'slam'))
        self.assertEqual(len(codec.decode_grid(m)), m['width'] * m['height'])
        self.assertEqual(self.call('POST', '/api/slam/save', {'name': '../evil'})[0], 400)
        self.assertEqual(self.call('POST', '/api/slam/save', {'name': 'lab'})[0], 200)
        self.call('POST', '/api/slam/stop')
        self.assertEqual(self.call('GET', '/api/state')[1]['mode'], 'idle')
        self.assertIn('lab', self.call('GET', '/api/maps')[1])

    def test_05_localization_goal_cancel(self):
        self.call('POST', '/api/waypoints', {'name': 'spot', 'x': -2.0, 'y': -3.0, 'yaw': 0})
        self.assertEqual(self.call('POST', '/api/localization/start', {'map': 'lab'})[0], 200)
        self.assertEqual(self.call('GET', '/api/state')[1]['mode'], 'localization')
        self.assertEqual(self.call('GET', '/api/map')[1]['source'], 'static')
        self.assertEqual(self.call('POST', '/api/goal', {'name': 'spot'})[0], 200)
        self.assertEqual(self.call('POST', '/api/goal', {'name': 'nope'})[0], 400)
        self.assertEqual(self.call('POST', '/api/cancel')[0], 200)
        self.call('POST', '/api/localization/stop')

    def test_06a_clean(self):
        self.call('POST', '/api/slam/start'); self.call('POST', '/api/slam/save', {'name': 'cm'}); self.call('POST', '/api/slam/stop')
        self.assertEqual(self.call('POST', '/api/maps/clean', {'map': 'cm'})[0], 200)
        self.assertEqual(self.call('POST', '/api/maps/clean', {'map': '../x'})[0], 400)

    def test_06_unknown_map_and_route(self):
        self.assertEqual(self.call('POST', '/api/localization/start', {'map': 'a/b'})[0], 400)
        self.assertEqual(self.call('GET', '/api/nothing')[0], 404)

    def test_06b_cloud(self):
        code, c = self.call('GET', '/api/cloud')
        self.assertEqual(code, 200)
        self.assertGreater(c['count'], 100)
        self.assertEqual(self.call('GET', '/api/cloud?since=' + c['stamp'])[1].get('unchanged'), True)

    def test_07_cors_preflight(self):
        req = urllib.request.Request(self.base + '/api/goal', method='OPTIONS')
        with urllib.request.urlopen(req, timeout=5) as r:
            self.assertEqual(r.status, 204)
            self.assertEqual(r.headers['Access-Control-Allow-Origin'], '*')


class TokenTest(unittest.TestCase):
    def test_token_required(self):
        with tempfile.TemporaryDirectory() as d:
            app = App(FakeBackend(), WaypointStore(os.path.join(d, 'w.yaml')),
                      ProcessManager(d, '.', fake=True), token='s3cret')
            srv = serve(app, '127.0.0.1', 0)
            url = 'http://127.0.0.1:%d/api/state' % srv.server_address[1]
            with self.assertRaises(urllib.error.HTTPError) as e:
                urllib.request.urlopen(url, timeout=5)
            self.assertEqual(e.exception.code, 401)
            req = urllib.request.Request(url, headers={'X-Token': 's3cret'})
            self.assertEqual(urllib.request.urlopen(req, timeout=5).status, 200)
            srv.shutdown()


if __name__ == '__main__':
    unittest.main()
