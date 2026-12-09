'use strict';
// Minimal WebGL point-cloud viewer: orbit (drag), pan (shift/right drag), zoom (wheel). No libraries.
const V3 = (() => {
  const cv = document.getElementById('cv3');
  const gl = cv.getContext('webgl', { antialias: true });
  if (!gl) return { ok: false };
  const VS = `attribute vec3 p; attribute vec3 c; uniform mat4 m; uniform float s; varying vec3 vc;
    void main(){ gl_Position = m * vec4(p, 1.0); gl_PointSize = s; vc = c; }`;
  const FS = `precision mediump float; varying vec3 vc; void main(){ gl_FragColor = vec4(vc, 1.0); }`;
  const sh = (t, src) => { const o = gl.createShader(t); gl.shaderSource(o, src); gl.compileShader(o); return o; };
  const pr = gl.createProgram();
  gl.attachShader(pr, sh(gl.VERTEX_SHADER, VS)); gl.attachShader(pr, sh(gl.FRAGMENT_SHADER, FS)); gl.linkProgram(pr); gl.useProgram(pr);
  const loc = { p: gl.getAttribLocation(pr, 'p'), c: gl.getAttribLocation(pr, 'c'), m: gl.getUniformLocation(pr, 'm'), s: gl.getUniformLocation(pr, 's') };
  gl.enableVertexAttribArray(loc.p); gl.enableVertexAttribArray(loc.c);
  const cloudBuf = gl.createBuffer(), lineBuf = gl.createBuffer();
  let planeZ = 0, pending = null, tool = 'pan';
  let nCloud = 0, nLine = 0, center = [0, 0, 0], extent = 10, zmin = -0.3, zmax = 2;
  const cam = { yaw: -0.8, pitch: 0.9, dist: 18, tx: 0, ty: 0, tz: 0 };
  let pose = null, wps = {}, scan = [];

  const ramp = (t) => {                      // blue -> cyan -> green -> yellow -> red
    t = Math.max(0, Math.min(1, t));
    const k = [[0.2, 0.3, 0.9], [0.1, 0.8, 0.9], [0.2, 0.85, 0.3], [0.95, 0.85, 0.2], [0.9, 0.2, 0.15]];
    const f = t * 4, i = Math.min(3, Math.floor(f)), u = f - i;
    return k[i].map((v, n) => v + (k[i + 1][n] - v) * u);
  };

  function setCloud(c) {
    const bin = atob(c.data), raw = new Uint8Array(bin.length);
    for (let i = 0; i < bin.length; i++) raw[i] = bin.charCodeAt(i);
    new Response(new Blob([raw]).stream().pipeThrough(new DecompressionStream('gzip'))).arrayBuffer().then((ab) => {
      const q = new Int16Array(ab), n = q.length / 3, out = new Float32Array(n * 6);
      let lo = [1e9, 1e9, 1e9], hi = [-1e9, -1e9, -1e9];
      for (let i = 0; i < n; i++) for (let a = 0; a < 3; a++) { const v = q[i * 3 + a] * c.unit; lo[a] = Math.min(lo[a], v); hi[a] = Math.max(hi[a], v); }
      const zs = new Float32Array(n); for (let i = 0; i < n; i++) zs[i] = q[i * 3 + 2] * c.unit;
      zs.sort(); planeZ = n ? zs[Math.floor(n * 0.05)] : 0;
      zmin = lo[2]; zmax = Math.max(hi[2], lo[2] + 0.5);
      for (let i = 0; i < n; i++) {
        const z = q[i * 3 + 2] * c.unit, col = ramp((z - zmin) / (zmax - zmin));
        out[i * 6] = q[i * 3] * c.unit; out[i * 6 + 1] = q[i * 3 + 1] * c.unit; out[i * 6 + 2] = z;
        out[i * 6 + 3] = col[0]; out[i * 6 + 4] = col[1]; out[i * 6 + 5] = col[2];
      }
      gl.bindBuffer(gl.ARRAY_BUFFER, cloudBuf); gl.bufferData(gl.ARRAY_BUFFER, out, gl.DYNAMIC_DRAW); nCloud = n;
      if (n && !setCloud.fitted) {
        center = [(lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, (lo[2] + hi[2]) / 2];
        extent = Math.max(hi[0] - lo[0], hi[1] - lo[1], 4);
        cam.tx = center[0]; cam.ty = center[1]; cam.tz = center[2]; cam.dist = extent * 1.3; setCloud.fitted = true;
      }
      draw();
    });
  }

  function buildLines() {
    const v = [];
    const L = (a, b, col) => v.push(a[0], a[1], a[2], ...col, b[0], b[1], b[2], ...col);
    for (const p of Object.values(wps)) {                        // waypoints: blue pole + heading
      const z = planeZ; L([p.x, p.y, z], [p.x, p.y, z + 1.5], [0.3, 0.65, 1]);
      L([p.x, p.y, z + 1.5], [p.x + 0.5 * Math.cos(p.yaw), p.y + 0.5 * Math.sin(p.yaw), z + 1.5], [0.3, 0.65, 1]);
    }
    if (pending) {
      const z = planeZ, c = pending.kind === 'goal' ? [1, 0.85, 0.3] : [1, 0.6, 0.25], h = pending.yaw;
      L([pending.x, pending.y, z], [pending.x, pending.y, z + 1.2], c);
      const tip = [pending.x + 0.7 * Math.cos(h), pending.y + 0.7 * Math.sin(h), z + 0.05];
      L([pending.x, pending.y, z + 0.05], tip, c);
      L(tip, [tip[0] - 0.25 * Math.cos(h - 0.5), tip[1] - 0.25 * Math.sin(h - 0.5), z + 0.05], c);
      L(tip, [tip[0] - 0.25 * Math.cos(h + 0.5), tip[1] - 0.25 * Math.sin(h + 0.5), z + 0.05], c);
    }
    if (pose) {                                                  // robot: green pole + heading arrow
      const z = zmin + 0.3, c = [0.25, 0.9, 0.5], h = pose.yaw;
      L([pose.x, pose.y, zmin], [pose.x, pose.y, z + 1.0], c);
      const tip = [pose.x + 0.7 * Math.cos(h), pose.y + 0.7 * Math.sin(h), z];
      L([pose.x, pose.y, z], tip, c);
      L(tip, [tip[0] - 0.25 * Math.cos(h - 0.5), tip[1] - 0.25 * Math.sin(h - 0.5), z], c);
      L(tip, [tip[0] - 0.25 * Math.cos(h + 0.5), tip[1] - 0.25 * Math.sin(h + 0.5), z], c);
    }
    L([center[0], center[1], zmin], [center[0] + 1, center[1], zmin], [1, 0.3, 0.3]);     // axes at the cloud centre
    L([center[0], center[1], zmin], [center[0], center[1] + 1, zmin], [0.3, 1, 0.3]);
    L([center[0], center[1], zmin], [center[0], center[1], zmin + 1], [0.4, 0.5, 1]);
    gl.bindBuffer(gl.ARRAY_BUFFER, lineBuf); gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(v), gl.DYNAMIC_DRAW); nLine = v.length / 6;
  }

  function basis() {
    const cy = Math.cos(cam.yaw), sy = Math.sin(cam.yaw), cp = Math.cos(cam.pitch), sp = Math.sin(cam.pitch);
    const eye = [cam.tx + cam.dist * cp * cy, cam.ty + cam.dist * cp * sy, cam.tz + cam.dist * sp];
    let z = [eye[0] - cam.tx, eye[1] - cam.ty, eye[2] - cam.tz]; const zl = Math.hypot(...z); z = z.map((v) => v / zl);
    let x = [-z[1], z[0], 0]; const xl = Math.hypot(...x) || 1; x = x.map((v) => v / xl);
    const y = [z[1] * x[2] - z[2] * x[1], z[2] * x[0] - z[0] * x[2], z[0] * x[1] - z[1] * x[0]];
    return { eye, x, y, z };
  }

  // screen point (px relative to canvas) -> [x, y] on the floor plane, or null if the ray misses it
  function pick(sx, sy) {
    const r = cv.getBoundingClientRect(), b = basis(), t = Math.tan(0.4), asp = r.width / r.height;
    const nx = (sx / r.width) * 2 - 1, ny = 1 - (sy / r.height) * 2;
    const d = [0, 1, 2].map((i) => -b.z[i] + nx * asp * t * b.x[i] + ny * t * b.y[i]);
    if (Math.abs(d[2]) < 1e-4) return null;
    const k = (planeZ - b.eye[2]) / d[2];
    if (k <= 0) return null;
    return [b.eye[0] + k * d[0], b.eye[1] + k * d[1]];
  }

  function mat() {                                              // perspective * lookAt, column-major
    const r = cv.width / Math.max(1, cv.height), f = 1 / Math.tan(0.4), n = 0.05, fa = 2000;
    const cy = Math.cos(cam.yaw), sy = Math.sin(cam.yaw), cp = Math.cos(cam.pitch), sp = Math.sin(cam.pitch);
    const eye = [cam.tx + cam.dist * cp * cy, cam.ty + cam.dist * cp * sy, cam.tz + cam.dist * sp];
    let z = [eye[0] - cam.tx, eye[1] - cam.ty, eye[2] - cam.tz]; const zl = Math.hypot(...z); z = z.map((v) => v / zl);
    let x = [-z[1], z[0], 0]; const xl = Math.hypot(...x) || 1; x = x.map((v) => v / xl);
    const y = [z[1] * x[2] - z[2] * x[1], z[2] * x[0] - z[0] * x[2], z[0] * x[1] - z[1] * x[0]];
    const d = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    const view = [x[0], y[0], z[0], 0, x[1], y[1], z[1], 0, x[2], y[2], z[2], 0, -d(x, eye), -d(y, eye), -d(z, eye), 1];
    const P = [f / r, 0, 0, 0, 0, f, 0, 0, 0, 0, (fa + n) / (n - fa), -1, 0, 0, 2 * fa * n / (n - fa), 0];
    const o = new Array(16).fill(0);
    for (let c = 0; c < 4; c++) for (let rr = 0; rr < 4; rr++) for (let k = 0; k < 4; k++) o[c * 4 + rr] += P[k * 4 + rr] * view[c * 4 + k];
    return new Float32Array(o);
  }

  function draw() {
    if (cv.offsetParent === null) return;
    const r = cv.getBoundingClientRect(), d = window.devicePixelRatio || 1;
    if (cv.width !== Math.round(r.width * d)) { cv.width = Math.round(r.width * d); cv.height = Math.round(r.height * d); }
    gl.viewport(0, 0, cv.width, cv.height); gl.clearColor(0.05, 0.06, 0.08, 1); gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
    gl.enable(gl.DEPTH_TEST); gl.uniformMatrix4fv(loc.m, false, mat());
    buildLines();
    gl.bindBuffer(gl.ARRAY_BUFFER, cloudBuf); gl.vertexAttribPointer(loc.p, 3, gl.FLOAT, false, 24, 0); gl.vertexAttribPointer(loc.c, 3, gl.FLOAT, false, 24, 12);
    gl.uniform1f(loc.s, Math.max(1.5, 2.5 * d)); gl.drawArrays(gl.POINTS, 0, nCloud);
    gl.bindBuffer(gl.ARRAY_BUFFER, lineBuf); gl.vertexAttribPointer(loc.p, 3, gl.FLOAT, false, 24, 0); gl.vertexAttribPointer(loc.c, 3, gl.FLOAT, false, 24, 12);
    gl.drawArrays(gl.LINES, 0, nLine);
  }

  let drag = null;
  cv.addEventListener('contextmenu', (e) => e.preventDefault());
  cv.addEventListener('mousedown', (e) => {
    const pan = e.shiftKey || e.button !== 0;
    if (tool !== 'pan' && !pan) return;                         // a map tool owns the left button
    drag = { x: e.clientX, y: e.clientY, pan };
  });
  window.addEventListener('mouseup', () => { drag = null; });
  window.addEventListener('mousemove', (e) => {
    if (!drag) return;
    const dx = e.clientX - drag.x, dy = e.clientY - drag.y; drag.x = e.clientX; drag.y = e.clientY;
    if (drag.pan) {
      const k = cam.dist * 0.0015, c = Math.cos(cam.yaw), s = Math.sin(cam.yaw);
      cam.tx += (s * dx - c * dy * Math.sin(cam.pitch)) * k; cam.ty += (-c * dx - s * dy * Math.sin(cam.pitch)) * k;
    } else { cam.yaw -= dx * 0.006; cam.pitch = Math.max(-1.5, Math.min(1.5, cam.pitch + dy * 0.006)); }
    draw();
  });
  cv.addEventListener('wheel', (e) => { e.preventDefault(); cam.dist = Math.max(0.5, Math.min(500, cam.dist * (e.deltaY < 0 ? 0.88 : 1.14))); draw(); }, { passive: false });
  window.addEventListener('resize', draw);

  return {
    ok: true, draw, setCloud,
    pick, setPose(p) { pose = p; }, setPending(p) { pending = p; }, setTool(t) { tool = t; }, setWaypoints(w) { wps = w; },
    reset() { setCloud.fitted = false; nCloud = 0; },
  };
})();
