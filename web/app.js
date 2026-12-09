'use strict';
// Lite3 SLAM web GUI. Talks to the lite3_bridge HTTP API (no rosbridge, no build step).
const $ = (id) => document.getElementById(id);
const cv = $('cv'), ctx = cv.getContext('2d');

const S = {
  api: '', token: '', es: null, poll: null,
  mode: 'offline', state: null, grid: null, gridKey: '', gridImg: null,
  mode3d: false, cloudStamp: '', scan: [], waypoints: {}, tool: 'pan', pending: null,   // pending: {x,y,yaw,kind}
  view: { cx: 0, cy: 0, scale: 40 }, fitted: false, drag: null,
};

// ------------------------------------------------------------------ api
async function call(method, path, body) {
  const headers = { 'Content-Type': 'application/json' };
  if (S.token) headers['X-Token'] = S.token;
  const r = await fetch(S.api + path, { method, headers, body: body === undefined ? undefined : JSON.stringify(body) });
  const j = await r.json().catch(() => ({}));
  if (!r.ok) throw new Error(j.error || r.statusText);
  return j;
}
function toast(msg, ms = 4000) { $('toast').textContent = msg; clearTimeout(toast.t); toast.t = setTimeout(() => $('toast').textContent = '', ms); }
const act = (fn) => async () => { try { await fn(); } catch (e) { toast(e.message); } };

// ------------------------------------------------------------------ connect
function connect() {
  S.api = $('api').value.trim().replace(/\/$/, '');
  S.token = $('token').value.trim();
  localStorage.setItem('lite3.api', S.api);
  if (S.es) S.es.close();
  clearInterval(S.poll);
  if (!S.api) return;
  const q = S.token ? '?token=' + encodeURIComponent(S.token) : '';
  S.es = new EventSource(S.api + '/api/events' + q);
  S.es.addEventListener('state', (e) => onState(JSON.parse(e.data)));
  S.es.addEventListener('scan', (e) => { S.scan = JSON.parse(e.data).points; draw(); });
  S.es.onopen = () => setConn(true);
  S.es.onerror = () => setConn(false);
  refreshWaypoints();
  call('GET', '/api/state').then(onState).catch((e) => toast(e.message));
  S.poll = setInterval(() => { if (!S.es || S.es.readyState !== 1) call('GET', '/api/state').then(onState).catch(() => {}); }, 2000);
}
function setConn(on) { $('dot').className = 'dot ' + (on ? 'on' : 'off'); if (!on) setMode('offline'); }

// ------------------------------------------------------------------ state
function setMode(m) { S.mode = m; const b = $('mode'); b.textContent = m; b.className = 'badge ' + m; }
function onState(s) {
  S.state = s;
  setConn(true);
  setMode(s.mode);
  const p = s.pose;
  $('pose').textContent = p ? `${p.x.toFixed(2)}, ${p.y.toFixed(2)}, ${(p.yaw * 57.2958).toFixed(0)}°` : 'no pose';
  $('lidar').textContent = s.lidar_age == null ? 'no data' : (s.lidar_age < 1.5 ? 'ok ' : 'stale ') + s.lidar_age + ' s';
  $('goal').textContent = s.goal.status + (s.goal.text ? ' · ' + s.goal.text : '');
  const src = s.mode === 'mapping' ? 'slam' : 'static';
  const stamp = s.map_stamp && s.map_stamp[src];
  $('mapinfo').textContent = S.grid ? `${S.grid.width}x${S.grid.height} @ ${S.grid.resolution} m (${S.grid.source})` : '-';
  if (stamp && S.gridKey !== src + stamp) loadMap(src + stamp);
  fillMaps(s.maps);
  $('slamStart').disabled = s.mode !== 'idle';
  $('slamStop').disabled = s.mode !== 'mapping';
  $('slamSave').disabled = s.mode !== 'mapping';
  $('locStart').disabled = s.mode !== 'idle' || !s.maps.length;
  $('locStop').disabled = s.mode !== 'localization';
  $('cleanMap').disabled = s.mode === 'localization' || !s.maps.length;
  const canGo = s.mode === 'localization' || s.mode === 'external';
  document.querySelectorAll('button.go').forEach((b) => { b.disabled = !canGo; b.title = canGo ? '' : 'start localization first (step 2)'; });
  $('cancel').disabled = !canGo;
  if (!canGo && (S.tool === 'goal' || S.tool === 'init')) $('hint').dataset.warn = '1'; else delete $('hint').dataset.warn;
  draw();
}
function fillMaps(maps) {
  const sel = $('mapSel');
  const key = maps.join(',');
  if (sel.dataset.key === key) return;
  sel.dataset.key = key;
  const keep = sel.value;
  sel.replaceChildren(...maps.map((m) => new Option(m, m)));
  if (maps.includes(keep)) sel.value = keep;
}

async function gunzip(bytes) {
  const ds = new DecompressionStream('gzip');
  const out = new Response(new Blob([bytes]).stream().pipeThrough(ds));
  return new Uint8Array(await out.arrayBuffer());
}
async function loadMap(key) {
  S.gridKey = key;                           // set first: do not start a second fetch for the same stamp
  try {
    const g = await call('GET', '/api/map');
    const raw = Uint8Array.from(atob(g.data), (c) => c.charCodeAt(0));
    const cells = await gunzip(raw);
    const img = new ImageData(g.width, g.height);
    for (let j = 0; j < g.height; j++) {
      for (let i = 0; i < g.width; i++) {
        const v = cells[j * g.width + i];
        const o = ((g.height - 1 - j) * g.width + i) * 4;       // grid row 0 is the bottom
        const c = v === 255 ? 70 : (v >= 65 ? 15 : 235 - v);   // unknown grey, occupied black, free light
        img.data[o] = img.data[o + 1] = img.data[o + 2] = c;
        img.data[o + 3] = 255;
      }
    }
    const off = document.createElement('canvas');
    off.width = g.width; off.height = g.height;
    off.getContext('2d').putImageData(img, 0, 0);
    S.grid = g; S.gridImg = off;
    if (!S.fitted) fit();
    draw();
  } catch (e) { S.gridKey = ''; toast('map: ' + e.message); }
}

// ------------------------------------------------------------------ view
function size() {
  const r = cv.getBoundingClientRect(), d = window.devicePixelRatio || 1;
  if (cv.width !== Math.round(r.width * d) || cv.height !== Math.round(r.height * d)) { cv.width = Math.round(r.width * d); cv.height = Math.round(r.height * d); }
  return { w: r.width, h: r.height, d };
}
function fit() {
  if (!S.grid) return;
  const { w, h } = size(), g = S.grid, mw = g.width * g.resolution, mh = g.height * g.resolution;
  S.view.scale = Math.min(w / mw, h / mh) * 0.9;
  S.view.cx = g.origin.x + mw / 2; S.view.cy = g.origin.y + mh / 2;
  S.fitted = true;
}
const w2s = (x, y) => { const { w, h } = size(); return [w / 2 + (x - S.view.cx) * S.view.scale, h / 2 - (y - S.view.cy) * S.view.scale]; };
const s2w = (sx, sy) => { const { w, h } = size(); return [S.view.cx + (sx - w / 2) / S.view.scale, S.view.cy - (sy - h / 2) / S.view.scale]; };

function arrow(x, y, yaw, color, len) {
  const [sx, sy] = w2s(x, y), a = -yaw;
  ctx.save(); ctx.translate(sx, sy); ctx.rotate(a);
  ctx.fillStyle = color; ctx.strokeStyle = '#000'; ctx.lineWidth = 1;
  ctx.beginPath(); ctx.moveTo(len, 0); ctx.lineTo(-len * 0.6, len * 0.55); ctx.lineTo(-len * 0.3, 0); ctx.lineTo(-len * 0.6, -len * 0.55); ctx.closePath();
  ctx.fill(); ctx.stroke(); ctx.restore();
}
function draw() {
  if (S.mode3d) { V3.setPose(S.state && S.state.pose); V3.setWaypoints(S.waypoints); V3.setPending(S.pending); V3.draw(); return; }
  const { w, h, d } = size();
  ctx.setTransform(d, 0, 0, d, 0, 0);
  ctx.clearRect(0, 0, w, h);
  if (S.gridImg) {
    const g = S.grid, [x0, y0] = w2s(g.origin.x, g.origin.y + g.height * g.resolution);
    ctx.imageSmoothingEnabled = false;
    ctx.drawImage(S.gridImg, x0, y0, g.width * g.resolution * S.view.scale, g.height * g.resolution * S.view.scale);
  }
  ctx.fillStyle = '#ff4d4d';
  for (const [x, y] of S.scan) { const [sx, sy] = w2s(x, y); ctx.fillRect(sx - 1, sy - 1, 2, 2); }
  ctx.font = '12px system-ui'; ctx.textBaseline = 'bottom';
  for (const [n, p] of Object.entries(S.waypoints)) {
    arrow(p.x, p.y, p.yaw, '#4da3ff', 9);
    const [sx, sy] = w2s(p.x, p.y); ctx.fillStyle = '#9cc8ff'; ctx.fillText(n, sx + 8, sy - 6);
  }
  if (S.state && S.state.pose) arrow(S.state.pose.x, S.state.pose.y, S.state.pose.yaw, '#3ddc84', 12);
  if (S.pending) arrow(S.pending.x, S.pending.y, S.pending.yaw, S.pending.kind === 'goal' ? '#ffd24a' : '#ff9f43', 11);
  const hints = { pan: 'drag to pan, wheel to zoom', init: 'click where the robot is, drag for its heading', wp: 'click, drag for heading, then name it', goal: 'click where to go, drag for heading' };
  const needLoc = S.state && S.state.mode !== 'localization' && S.state.mode !== 'external';
  $('hint').textContent = (needLoc && (S.tool === 'goal' || S.tool === 'init') ? 'Start localization first (step 2). ' : '') + hints[S.tool];
}

// ------------------------------------------------------------------ mouse
cv.addEventListener('wheel', (e) => {
  e.preventDefault();
  const r = cv.getBoundingClientRect(), [wx, wy] = s2w(e.clientX - r.left, e.clientY - r.top);
  S.view.scale = Math.max(5, Math.min(400, S.view.scale * (e.deltaY < 0 ? 1.15 : 1 / 1.15)));
  const [nx, ny] = s2w(e.clientX - r.left, e.clientY - r.top);
  S.view.cx += wx - nx; S.view.cy += wy - ny; draw();
}, { passive: false });
cv.addEventListener('mousedown', (e) => {
  const r = cv.getBoundingClientRect(), sx = e.clientX - r.left, sy = e.clientY - r.top;
  if (S.tool === 'pan' || e.button !== 0) { S.drag = { pan: true, sx, sy, cx: S.view.cx, cy: S.view.cy }; return; }
  const [x, y] = s2w(sx, sy);
  S.pending = { x, y, yaw: 0, kind: S.tool };
  S.drag = { pan: false };
  draw();
});
$('cv3').addEventListener('mousedown', (e) => {
  if (S.tool === 'pan' || e.button !== 0 || e.shiftKey) return;
  const r = $('cv3').getBoundingClientRect(), p = V3.pick(e.clientX - r.left, e.clientY - r.top);
  if (!p) { toast('click on the floor'); return; }
  S.pending = { x: p[0], y: p[1], yaw: 0, kind: S.tool };
  S.drag = { pan: false, d3: true };
  draw();
});
window.addEventListener('mousemove', (e) => {
  if (!S.drag) return;
  if (S.drag.d3) {
    const r = $('cv3').getBoundingClientRect(), p = V3.pick(e.clientX - r.left, e.clientY - r.top);
    if (p && S.pending && Math.hypot(p[0] - S.pending.x, p[1] - S.pending.y) > 0.1) S.pending.yaw = Math.atan2(p[1] - S.pending.y, p[0] - S.pending.x);
    draw(); return;
  }
  const r = cv.getBoundingClientRect(), sx = e.clientX - r.left, sy = e.clientY - r.top;
  if (S.drag.pan) { S.view.cx = S.drag.cx - (sx - S.drag.sx) / S.view.scale; S.view.cy = S.drag.cy + (sy - S.drag.sy) / S.view.scale; }
  else if (S.pending) { const [x, y] = s2w(sx, sy); if (Math.hypot(x - S.pending.x, y - S.pending.y) > 0.05) S.pending.yaw = Math.atan2(y - S.pending.y, x - S.pending.x); }
  draw();
});
window.addEventListener('mouseup', act(async () => {
  if (!S.drag) return;
  const was = S.drag; S.drag = null;
  if (was.pan || !S.pending) return;
  const p = S.pending, round = (v) => Math.round(v * 1000) / 1000;
  if (p.kind === 'init') { S.pending = null; await call('POST', '/api/initialpose', { x: round(p.x), y: round(p.y), yaw: round(p.yaw) }); toast('initial pose sent'); }
  else if (p.kind === 'goal') { await call('POST', '/api/goal', { x: round(p.x), y: round(p.y), yaw: round(p.yaw) }); toast('goal sent'); S.pending = null; }
  else if (p.kind === 'wp') { $('wpForm').hidden = false; $('wpName').focus(); }
  draw();
}));

// ------------------------------------------------------------------ waypoints
async function refreshWaypoints() {
  try { S.waypoints = await call('GET', '/api/waypoints'); } catch (e) { return; }
  const ul = $('wpList'); ul.replaceChildren();
  for (const [n, p] of Object.entries(S.waypoints)) {
    const li = document.createElement('li');
    const name = document.createElement('b'); name.textContent = n;
    const pos = document.createElement('small'); pos.textContent = `${p.x.toFixed(1)}, ${p.y.toFixed(1)}`;
    const go = document.createElement('button'); go.textContent = 'Go'; go.className = 'go';
    go.onclick = act(async () => { await call('POST', '/api/goal', { name: n }); toast('going to ' + n); });
    const del = document.createElement('button'); del.textContent = '×'; del.className = 'warn';
    del.onclick = act(async () => { await call('DELETE', '/api/waypoints/' + encodeURIComponent(n)); refreshWaypoints(); });
    li.append(name, pos, go, del); ul.append(li);
  }
  draw();
}
$('wpSave').onclick = act(async () => {
  const p = S.pending, name = $('wpName').value.trim();
  if (!p || p.kind !== 'wp') return;
  await call('POST', '/api/waypoints', { name, x: p.x, y: p.y, yaw: p.yaw });
  $('wpForm').hidden = true; $('wpName').value = ''; S.pending = null; refreshWaypoints();
});
$('wpDiscard').onclick = () => { $('wpForm').hidden = true; S.pending = null; draw(); };

// ------------------------------------------------------------------ buttons
$('connect').onclick = connect;
$('slamStart').onclick = act(async () => { await call('POST', '/api/slam/start'); S.fitted = false; toast('SLAM starting...'); });
$('slamStop').onclick = act(async () => { await call('POST', '/api/slam/stop'); toast('SLAM stopped'); });
$('slamSave').onclick = act(async () => { toast('saving map (can take a minute)...', 60000); const r = await call('POST', '/api/slam/save', { name: $('saveName').value.trim() }); toast('map saved'); });
$('locStart').onclick = act(async () => { await call('POST', '/api/localization/start', { map: $('mapSel').value }); S.fitted = false; toast('localization starting...'); });
$('locStop').onclick = act(async () => { await call('POST', '/api/localization/stop'); toast('localization stopped'); });
$('cleanMap').onclick = act(async () => { const r = await call('POST', '/api/maps/clean', { map: $('mapSel').value }); toast('cleaned: ' + r.result, 8000); S.gridKey = ''; });
$('cancel').onclick = act(async () => { await call('POST', '/api/cancel'); toast('goal cancelled'); });
document.querySelectorAll('[data-tool]').forEach((b) => b.onclick = () => {
  S.tool = b.dataset.tool; S.pending = null; V3.setTool && V3.setTool(S.tool); $('wpForm').hidden = true;
  document.querySelectorAll('[data-tool]').forEach((x) => x.classList.toggle('on', x === b));
  draw();
});
document.querySelectorAll('[data-log]').forEach((b) => b.onclick = act(async () => { $('log').textContent = (await call('GET', '/api/log/' + b.dataset.log)).log || '(empty)'; }));
window.addEventListener('resize', draw);

// ------------------------------------------------------------------ start
const q = new URLSearchParams(location.search);
$('api').value = q.get('api') || localStorage.getItem('lite3.api') || 'http://192.168.200.42:8088';
if (q.get('api')) connect();
draw();

// ------------------------------------------------------------------ 3D view
function setView(is3d) {
  if (is3d && !V3.ok) { toast('WebGL not available in this browser'); return; }
  S.mode3d = is3d;
  $('cv').hidden = is3d; $('cv3').hidden = !is3d;
  $('v2d').classList.toggle('on', !is3d); $('v3d').classList.toggle('on', is3d);
  $('hint').textContent = is3d ? '3D: pick a tool then click the floor (drag = heading). Pan tool: drag = orbit, shift/right-drag = pan, wheel = zoom.' : '';
  S.cloudStamp = ''; V3.reset && V3.reset();
  if (is3d) pollCloud(); else draw();
}
async function pollCloud() {
  if (!S.mode3d) return;
  try {
    const c = await call('GET', '/api/cloud?since=' + encodeURIComponent(S.cloudStamp));
    if (!c.unchanged) { S.cloudStamp = c.stamp; V3.setCloud(c); }
  } catch (e) { /* no cloud yet */ }
  clearTimeout(pollCloud.t); pollCloud.t = setTimeout(pollCloud, S.mode === 'mapping' ? 3000 : 8000);
}
$('v2d').onclick = () => setView(false);
$('v3d').onclick = () => setView(true);
