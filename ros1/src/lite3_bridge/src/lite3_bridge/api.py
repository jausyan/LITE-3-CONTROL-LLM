"""HTTP routes, server-sent events, CORS. Stdlib only."""
import json
import re
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

from .procs import NAME_RE

EXTERNAL_NODE = '/velodyne_nodelet_manager'     # present when SLAM or localization is running (ours or not)


class App:
    def __init__(self, backend, waypoints, procs, token=''):
        self.backend = backend
        self.waypoints = waypoints
        self.procs = procs
        self.token = token
        self.clients = []
        self.lock = threading.Lock()
        self.t0 = time.time()

    # ----- derived state
    def mode(self):
        st = self.procs.status()
        if st['slam']['running']:
            return 'mapping'
        if st['localization']['running']:
            return 'localization'
        return 'external' if self.backend.node_exists(EXTERNAL_NODE) else 'idle'

    def state(self):
        s = self.backend.state()
        s['mode'] = self.mode()
        s['procs'] = self.procs.status()
        s['maps'] = self.procs.list_maps()
        s['uptime'] = round(time.time() - self.t0, 1)
        return s

    # ----- actions
    def start_slam(self):
        if self.procs.running('slam'):
            return self.procs.start('slam')              # idempotent: already running
        m = self.mode()
        if m != 'idle':
            raise ConflictError("cannot start SLAM while mode is '%s'%s" % (
                m, ' (another SLAM/localization is running on the robot)' if m == 'external' else ''))
        return self.procs.start('slam')

    def start_localization(self, name):
        if self.procs.running('localization'):
            return self.procs.start('localization', name)
        m = self.mode()
        if m != 'idle':
            raise ConflictError("cannot start localization while mode is '%s'%s" % (
                m, ' (another SLAM/localization is running on the robot)' if m == 'external' else ''))
        return self.procs.start('localization', name)

    def goal(self, body):
        if self.mode() not in ('localization', 'external'):
            raise ConflictError('goals need localization running (mode is %s)' % self.mode())
        if 'name' in body:
            wp = self.waypoints.get(body['name'])
            if wp is None:
                raise KeyError("unknown waypoint '%s'" % body['name'])
            x, y, yaw = wp['x'], wp['y'], wp['yaw']
        else:
            x, y, yaw = float(body['x']), float(body['y']), float(body.get('yaw', 0.0))
        self.backend.send_goal(x, y, yaw)
        return {'x': x, 'y': y, 'yaw': yaw}

    # ----- events (server-sent)
    def push(self, event, data):
        msg = ('event: %s\ndata: %s\n\n' % (event, json.dumps(data))).encode()
        with self.lock:
            for c in list(self.clients):
                try:
                    c.write(msg)
                    c.flush()
                except Exception:
                    self.clients.remove(c)


class ConflictError(Exception):
    pass


def make_handler(app):
    class Handler(BaseHTTPRequestHandler):
        protocol_version = 'HTTP/1.1'

        def log_message(self, *a):
            pass

        # ----- plumbing
        def _cors(self):
            self.send_header('Access-Control-Allow-Origin', '*')
            self.send_header('Access-Control-Allow-Methods', 'GET, POST, DELETE, OPTIONS')
            self.send_header('Access-Control-Allow-Headers', 'Content-Type, X-Token')
            self.send_header('Access-Control-Allow-Private-Network', 'true')

        def _send(self, code, obj):
            body = json.dumps(obj).encode()
            self.send_response(code)
            self._cors()
            self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def _body(self):
            n = int(self.headers.get('Content-Length') or 0)
            if n == 0:
                return {}
            return json.loads(self.rfile.read(n).decode() or '{}')

        def _authorized(self):
            return not app.token or self.headers.get('X-Token') == app.token

        def do_OPTIONS(self):
            self.send_response(204)
            self._cors()
            self.send_header('Content-Length', '0')
            self.end_headers()

        def _dispatch(self, method):
            u = urlparse(self.path)
            path, q = u.path.rstrip('/') or '/', parse_qs(u.query)
            if not self._authorized() and not (path == '/api/events' and q.get('token') == [app.token]):
                return self._send(401, {'error': 'bad token'})
            try:
                if method == 'GET':
                    return self._get(path, q)
                if method == 'POST':
                    return self._post(path)
                return self._delete(path)
            except ConflictError as e:
                self._send(409, {'error': str(e)})
            except (ValueError, KeyError, TypeError) as e:
                self._send(400, {'error': str(e)})
            except Exception as e:           # keep the server alive, tell the client
                self._send(500, {'error': '%s: %s' % (type(e).__name__, e)})

        def do_GET(self):
            self._dispatch('GET')

        def do_POST(self):
            self._dispatch('POST')

        def do_DELETE(self):
            self._dispatch('DELETE')

        # ----- routes
        def _get(self, path, q):
            if path == '/api/health':
                return self._send(200, {'ok': True})
            if path == '/api/state':
                return self._send(200, app.state())
            if path == '/api/map':
                kind = 'slam' if app.mode() == 'mapping' else 'static'
                g = app.backend.grid(kind)
                if g is None:
                    return self._send(404, {'error': 'no %s map yet' % kind})
                g = dict(g, source=kind)
                return self._send(200, g)
            if path == '/api/cloud':
                kind = 'slam' if app.mode() == 'mapping' else 'static'
                c = app.backend.cloud(kind)
                if c is None:
                    return self._send(404, {'error': 'no %s cloud yet' % kind})
                if q.get('since', [''])[0] == c['stamp']:
                    return self._send(200, {'unchanged': True, 'stamp': c['stamp']})
                return self._send(200, dict(c, source=kind))
            if path == '/api/scan':
                return self._send(200, {'points': app.backend.scan()})
            if path == '/api/waypoints':
                return self._send(200, app.waypoints.list())
            if path == '/api/maps':
                return self._send(200, app.procs.list_maps())
            m = re.match(r'^/api/log/(slam|localization)$', path)
            if m:
                return self._send(200, {'log': app.procs.log_tail(m.group(1))})
            if path == '/api/events':
                return self._events()
            self._send(404, {'error': 'not found'})

        def _post(self, path):
            b = self._body()
            if path == '/api/slam/start':
                return self._send(200, app.start_slam())
            if path == '/api/slam/stop':
                return self._send(200, app.procs.stop('slam'))
            if path == '/api/slam/save':
                if app.mode() != 'mapping':
                    raise ConflictError('SLAM is not running')
                return self._send(200, {'saved': app.procs.save_map(str(b.get('name', '')))})
            if path == '/api/maps/clean':
                if app.mode() == 'localization':
                    raise ConflictError('stop localization first: it is using the map')
                return self._send(200, {'result': app.procs.clean_map(str(b.get('map', '')))})
            if path == '/api/localization/start':
                return self._send(200, app.start_localization(str(b.get('map', ''))))
            if path == '/api/localization/stop':
                return self._send(200, app.procs.stop('localization'))
            if path == '/api/waypoints':
                return self._send(200, app.waypoints.put(b['name'], b['x'], b['y'], b.get('yaw', 0.0)))
            if path == '/api/goal':
                return self._send(200, app.goal(b))
            if path == '/api/cancel':
                app.backend.cancel_goal()
                return self._send(200, {'cancelled': True})
            if path == '/api/initialpose':
                app.backend.set_initial_pose(float(b['x']), float(b['y']), float(b.get('yaw', 0.0)))
                return self._send(200, {'ok': True})
            self._send(404, {'error': 'not found'})

        def _delete(self, path):
            m = re.match(r'^/api/waypoints/([A-Za-z0-9_-]+)$', path)
            if m:
                return self._send(200, {'deleted': app.waypoints.delete(m.group(1))})
            self._send(404, {'error': 'not found'})

        def _events(self):
            self.send_response(200)
            self._cors()
            self.send_header('Content-Type', 'text/event-stream')
            self.send_header('Cache-Control', 'no-cache')
            self.send_header('Connection', 'keep-alive')
            self.end_headers()
            self.wfile.write(b'event: hello\ndata: {}\n\n')
            self.wfile.flush()
            with app.lock:
                app.clients.append(self.wfile)
            try:                              # the broadcaster writes; this thread just waits for the socket to close
                while True:
                    time.sleep(1.0)
                    with app.lock:
                        if self.wfile not in app.clients:
                            break
            except Exception:
                pass

    return Handler


def serve(app, host, port):
    srv = ThreadingHTTPServer((host, port), make_handler(app))
    srv.daemon_threads = True
    t = threading.Thread(target=srv.serve_forever, daemon=True)
    t.start()
    return srv
