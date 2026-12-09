"""Starts and stops the heavy ROS launches (mapping, localization) as child processes.
Only fixed commands are ever run; the only user input is a validated map name."""
import os
import re
import signal
import subprocess
import threading
import time

NAME_RE = re.compile(r'^[A-Za-z0-9_-]{1,32}$')


class ProcessManager:
    def __init__(self, ws, script_dir, fake=False):
        self.ws = os.path.expanduser(ws)
        self.script_dir = script_dir
        self.fake = fake
        self.log_dir = os.path.join(self.ws, 'log')
        self.maps_dir = os.path.join(self.ws, 'maps')
        self.procs = {}
        self.lock = threading.Lock()

    # ----- commands
    def _command(self, kind, arg=None):
        if self.fake:
            return ['sleep', '100000']
        s = self.script_dir
        if kind == 'slam':
            return [os.path.join(s, 'run_mapping.sh')]
        if kind == 'localization':
            return [os.path.join(s, 'run_localization.sh'), os.path.join(self.maps_dir, arg), arg]
        raise ValueError(kind)

    # ----- control
    def running(self, kind):
        p = self.procs.get(kind)
        return p is not None and p.poll() is None

    def start(self, kind, arg=None):
        if kind == 'localization':
            if not arg or not NAME_RE.match(arg):
                raise ValueError('bad map name')
            if not self.fake and not os.path.exists(os.path.join(self.maps_dir, arg, arg + '.pcd')):
                raise ValueError("map '%s' has no .pcd in %s" % (arg, self.maps_dir))
        with self.lock:
            if self.running(kind):
                return {'running': True, 'pid': self.procs[kind].pid, 'note': 'already running'}
            os.makedirs(self.log_dir, exist_ok=True)
            log = open(os.path.join(self.log_dir, kind + '.log'), 'w')
            p = subprocess.Popen(self._command(kind, arg), stdout=log, stderr=subprocess.STDOUT,
                                 stdin=subprocess.DEVNULL, preexec_fn=os.setsid)
            self.procs[kind] = p
            return {'running': True, 'pid': p.pid}

    def stop(self, kind, timeout=10.0):
        with self.lock:
            p = self.procs.get(kind)
            if p is None or p.poll() is not None:
                return {'running': False, 'note': 'not running'}
            if self.fake:
                timeout = 1.0
            # roslaunch shuts its nodes down cleanly on SIGINT; escalate if it does not
            for sig, wait in ((signal.SIGINT, timeout), (signal.SIGTERM, 3.0), (signal.SIGKILL, 2.0)):
                try:
                    os.killpg(p.pid, sig)
                except ProcessLookupError:
                    break
                end = time.time() + wait
                while p.poll() is None and time.time() < end:
                    time.sleep(0.2)
                if p.poll() is not None:
                    break
            return {'running': False}

    def stop_all(self):
        for k in list(self.procs):
            self.stop(k, timeout=5.0)

    def status(self):
        out = {}
        for k in ('slam', 'localization'):
            p = self.procs.get(k)
            out[k] = {'running': self.running(k), 'pid': p.pid if p else None,
                      'exit_code': p.poll() if p and p.poll() is not None else None}
        return out

    def log_tail(self, kind, n=60):
        path = os.path.join(self.log_dir, kind + '.log')
        if not os.path.exists(path):
            return ''
        with open(path, errors='replace') as f:
            return ''.join(f.readlines()[-n:])

    # ----- maps
    def list_maps(self):
        out = []
        if os.path.isdir(self.maps_dir):
            for d in sorted(os.listdir(self.maps_dir)):
                base = os.path.join(self.maps_dir, d, d)
                if os.path.exists(base + '.pcd') and os.path.exists(base + '.yaml'):
                    out.append(d)
        return out

    def clean_map(self, name):
        if not NAME_RE.match(name or ''):
            raise ValueError('bad map name')
        pgm = os.path.join(self.maps_dir, name, name + '.pgm')
        if not os.path.exists(pgm):
            raise ValueError('unknown map')
        if self.fake:
            return 'fake cleaned'
        r = subprocess.run([os.path.join(self.script_dir, 'clean_map.sh'), pgm], stdout=subprocess.PIPE,
                           stderr=subprocess.STDOUT, timeout=120, universal_newlines=True)
        if r.returncode != 0:
            raise RuntimeError('clean failed: ' + r.stdout[-300:])
        return r.stdout.strip()

    def save_map(self, name, timeout=180):
        if not NAME_RE.match(name or ''):
            raise ValueError('bad map name')
        out_dir = os.path.join(self.maps_dir, name)
        if self.fake:
            os.makedirs(out_dir, exist_ok=True)
            for ext in ('pcd', 'yaml', 'pgm'):
                open(os.path.join(out_dir, '%s.%s' % (name, ext)), 'w').write('fake')
            return 'fake map saved to ' + out_dir
        r = subprocess.run([os.path.join(self.script_dir, 'save_map.sh'), out_dir, name],
                           stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=timeout,
                           universal_newlines=True)
        if r.returncode != 0:
            raise RuntimeError('save failed: ' + r.stdout[-400:])
        return r.stdout[-400:]
