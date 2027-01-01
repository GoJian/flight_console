// AeroMosaix flight console: browser side. The drone does all the work; this page only shows
// it and sends commands. It keeps working on a bad link: the server sends less (see the LINK
// badge), the page shows how old its data is, and it reconnects and catches up by itself.
'use strict';

const $ = (id) => document.getElementById(id);
const S = {
  v: {}, status: {}, system: {}, rates: {}, track: [], history: [], events: [], guardEvents: [], lastSeq: 0,
  level: null, rtt: null, lastTick: 0, connected: false, flightNo: null, streams: [], host: '',
};
const fmt = (x, d = 1, unit = '') => (x === null || x === undefined || Number.isNaN(x)) ? '--' : `${Number(x).toFixed(d)}${unit}`;
const esc = (s) => String(s ?? '').replace(/[&<>"']/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' }[c]));
// links built from server data: only http(s) or same-site paths (never javascript: and the like)
const safeUrl = (u) => { try { const x = new URL(String(u), location.href); return ['http:', 'https:'].includes(x.protocol) ? x.href : '#'; } catch (e) { return '#'; } };
const bytes = (b) => b === null || b === undefined ? '--' : b > 1e9 ? `${(b / 1e9).toFixed(2)} GB` : `${(b / 1e6).toFixed(0)} MB`;
const hhmmss = (t) => new Date(t * 1000).toLocaleTimeString([], { hour12: false });
const dur = (s) => s === null || s === undefined ? '--' : s < 60 ? `${Math.round(s)} s` : `${Math.floor(s / 60)}:${String(Math.round(s % 60)).padStart(2, '0')}`;

// ------------------------------------------------------------------ theme (same as the sites)
$('btn-theme').onclick = () => {
  const light = document.documentElement.dataset.theme !== 'light';
  document.documentElement.dataset.theme = light ? 'light' : '';
  try { localStorage.setItem('theme', light ? 'light' : 'dark'); } catch (e) { /* private mode */ }
  drawMap(); drawSpark();
};
const css = (name) => getComputedStyle(document.documentElement).getPropertyValue(name).trim();

// ------------------------------------------------------------------ the live channel
let ws = null, backoff = 500, img = null;
function connect() {
  const proto = location.protocol === 'https:' ? 'wss' : 'ws';
  ws = new WebSocket(`${proto}://${location.host}/ws`);
  ws.binaryType = 'blob';
  ws.onopen = () => {
    backoff = 500; S.connected = true;
    ws.send(JSON.stringify({ type: 'hello', last_seq: S.lastSeq }));
    ws.send(JSON.stringify({ type: 'video', streams: S.streams }));
    const pin = $('pin').value; if (pin) ws.send(JSON.stringify({ type: 'pin', level: pin }));
  };
  ws.onclose = () => {
    S.connected = false;
    setTimeout(connect, backoff);
    backoff = Math.min(backoff * 2, 5000);
  };
  ws.onerror = () => { try { ws.close(); } catch (e) { /* already closed */ } };
  ws.onmessage = (e) => {
    if (typeof e.data !== 'string') return onFrame(e.data);
    const m = JSON.parse(e.data);
    switch (m.type) {
      case 'ping': ws.send(JSON.stringify({ type: 'pong', id: m.id })); break;
      case 'snapshot': onSnapshot(m); break;
      case 'tick': S.v = { ...S.v, ...m.v }; if (m.progress !== undefined) S.progress = m.progress; S.level = m.level; S.rtt = m.rtt; S.lastTick = Date.now(); renderSoon(); break;
      case 'track': onTrack(m); break;
      case 'status': S.status = m; renderSoon('status'); break;
      case 'system': S.system = m.system; S.rates = m.rates; renderSoon('system'); break;
      case 'events': addEvents(m.events); break;
    }
  };
}

async function onFrame(blob) {
  // [1 byte name length][name][JPEG]; acknowledged at once so the next frame can come
  const head = new Uint8Array(await blob.slice(0, 1).arrayBuffer());
  const n = head[0];
  const name = new TextDecoder().decode(await blob.slice(1, 1 + n).arrayBuffer());
  if (ws && ws.readyState === 1) ws.send('{"type":"vack"}');
  if (!S.streams.includes(name)) return;
  const url = URL.createObjectURL(blob.slice(1 + n, blob.size, 'image/jpeg'));
  const el = $('cam');
  el.onload = () => { if (img) URL.revokeObjectURL(img); img = url; };
  el.src = url; el.hidden = false;
  S.lastFrame = Date.now();
}

function onSnapshot(m) {
  S.v = m.vehicle; S.status = m; S.system = m.system; S.host = m.host || '';
  S.track = m.track || []; S.history = m.history || []; S.level = m.level; S.lastTick = Date.now();
  S.flightNo = m.vehicle.flight_no;
  addEvents(m.events || []);
  $('host').textContent = S.host || 'drone';
  renderSoon('status'); renderSoon('system');
  loadSessions(); loadMissions();
}

function onTrack(m) {
  if (m.flight_no !== S.flightNo) { S.track = []; S.flightNo = m.flight_no; }
  S.track.push(...m.points);
  if (S.track.length > 20000) S.track.splice(0, S.track.length - 20000);
  if (S.v.alt !== undefined) {
    const last = S.history[S.history.length - 1];
    const now = Date.now() / 1000;
    if (!last || now - last[0] >= 1) S.history.push([now, S.v.alt, S.v.gs, S.v.climb, S.v.bat_v, S.v.bat_a]);
    if (S.history.length > 600) S.history.shift();
  }
  drawMap(); drawSpark();
}

// ------------------------------------------------------------------ commands (idempotent retries)
async function cmd(path, body = {}, method = 'POST') {
  const id = `${Date.now().toString(36)}-${Math.random().toString(36).slice(2, 8)}`;
  let lastErr;
  for (let i = 0; i < 3; i++) {
    try {
      const r = await fetch(`/api/${path}`, {
        method, headers: { 'Content-Type': 'application/json', 'X-Command-Id': id },
        body: method === 'POST' ? JSON.stringify(body) : undefined, signal: AbortSignal.timeout(15000),
      });
      const data = await r.json().catch(() => ({}));
      if (!r.ok) throw Object.assign(new Error(data.detail || data.error || `HTTP ${r.status}`), { http: true });
      return data;
    } catch (e) {
      lastErr = e;
      if (e.http) break;                         // the drone answered: do not retry
      await new Promise((res) => setTimeout(res, 800 * (i + 1)));
    }
  }
  toast(lastErr.message, 'error');
  throw lastErr;
}
const get = (path) => cmd(path, undefined, 'GET');

function toast(text, level = 'info') {
  addEvents([{ seq: 0, t: Date.now() / 1000, source: 'browser', level, text }]);
}

document.addEventListener('click', async (e) => {
  const b = e.target.closest('button');
  if (!b) return;
  if (b.dataset.cmd) { b.disabled = true; try { await cmd(b.dataset.cmd); } finally { b.disabled = false; } }
  if (b.dataset.rec) {
    const kind = b.dataset.kind === 'sel' ? $('r-kind').value : b.dataset.kind;
    const kinds = kind === 'both' ? ['camera', 'mavlink'] : [kind];
    b.disabled = true;
    try { S.status.recorder = await cmd(`recorder/${b.dataset.rec}`, { kinds }); renderSoon('status'); }
    finally { setTimeout(() => { b.disabled = false; }, 800); }
  }
  if (b.dataset.stream !== undefined) setStreams(b.dataset.stream ? [b.dataset.stream] : []);
  if (b.dataset.side) setSide(b.dataset.side);
});
$('r-auto').onchange = (e) => cmd('recorder/auto', { enabled: e.target.checked });
// Live Preview: one switch for the camera picture and the live 3D map on the page (shared by all pages,
// like the preview camera it also starts when the live map is not running). Off: no video is asked for
// (the drone stops encoding it) and the map view is not fetched or drawn.
$('c-preview').onclick = async (e) => {
  const on = e.currentTarget.getAttribute('aria-pressed') !== 'true';
  const st = await cmd('camera/preview', { on }); if (S.status) S.status.camera = st; setPreview(st.preview_on); renderSoon('status');
};
function setPreview(on) {
  on = !!on;
  if (S.live === on) return;
  S.live = on;
  const b = $('c-preview'); b.setAttribute('aria-pressed', on ? 'true' : 'false');
  b.innerHTML = on ? '&#9632; Live Preview on' : '&#9654; Live Preview';
  applyStreams();
  if (window.LiveMapPanel) window.LiveMapPanel.live(on);
}
$('pin').onchange = (e) => { if (ws && ws.readyState === 1) ws.send(JSON.stringify({ type: 'pin', level: e.target.value || null })); };

function setStreams(list) {        // the stream chosen; it is shown only while Live Preview is on
  S.choice = list;
  try { localStorage.setItem('streams', JSON.stringify(list)); } catch (e) { /* ignore */ }
  document.querySelectorAll('[data-stream]').forEach((x) => x.classList.toggle('on', (x.dataset.stream || '') === (list[0] || '')));
  applyStreams();
}
function setSide(side) {           // Front / Down: the same stream buttons, on the other camera
  S.side = side === 'down' ? 'down' : 'front';
  try { localStorage.setItem('camside', S.side); } catch (e) { /* ignore */ }
  document.querySelectorAll('[data-side]').forEach((x) => x.classList.toggle('on', x.dataset.side === S.side));
  const ir = document.querySelector('[data-stream="infra1"]');
  if (ir) { ir.disabled = S.side === 'down'; ir.title = S.side === 'down' ? 'The down camera has no IR stream' : ''; }
  applyStreams();
}
function sideStreams(list) {       // down: d_color / d_depth (IR falls back to depth)
  if (S.side !== 'down') return list;
  return [...new Set(list.map((s) => (s === 'color' ? 'd_color' : 'd_depth')))];
}
function applyStreams() {
  const list = S.live ? sideStreams(S.choice || []) : [];
  if (JSON.stringify(list) === JSON.stringify(S.streams)) return renderSoon();
  S.streams = list;
  if (ws && ws.readyState === 1) ws.send(JSON.stringify({ type: 'video', streams: list }));
  renderSoon();
}

// ------------------------------------------------------------------ rendering
let pending = null; const dirty = new Set();
function renderSoon(what = 'tick') { dirty.add(what); if (!pending) pending = requestAnimationFrame(render); }
function render() {
  pending = null;
  renderTick();
  if (dirty.has('status')) renderStatus();
  if (dirty.has('system')) renderSystem();
  dirty.clear();
}

function setVal(id, text, cls = '') { const el = $(id); el.textContent = text; el.className = `val ${el.classList.contains('num') ? 'num ' : ''}${el.classList.contains('small') ? 'small ' : ''}${cls}`; }
function badge(id, text, cls) { const el = $(id); el.textContent = text; el.className = `status-badge ${cls}`; }

function renderTick() {
  renderSensors();
  const v = S.v;
  const ok = v.link_ok;
  badge('b-fc', ok ? `${v.mode || '?'} · ${v.armed ? 'ARMED' : 'disarmed'}` : 'NO FC', !ok ? 'offline' : v.armed ? 'armed' : 'running');
  badge('b-bat', v.bat_v ? `${fmt(v.bat_v, 1, ' V')}${v.bat_pct !== null && v.bat_pct !== undefined ? ` · ${v.bat_pct}%` : ''}` : 'BAT --',
    v.bat_pct !== null && v.bat_pct !== undefined && v.bat_pct < 25 ? 'offline' : 'idle');
  const lvl = S.level || '--';
  badge('b-link', `LINK ${lvl}${S.rtt !== null && S.rtt !== undefined ? ` · ${S.rtt} ms` : ''}`,
    !S.connected ? 'offline' : lvl === 'full' ? 'running' : lvl === 'reduced' ? 'idle' : 'warn');
  renderTelemetry(v);
  const essential = S.level === 'critical';
  $('flight-grid').querySelectorAll('.telem-card').forEach((c) => c.classList.toggle('stale', essential && !c.querySelector('#t-mode, #t-armed, #t-alt, #t-battery, #t-gspeed, #t-hb, #t-ekf')));
  renderProgress(S.progress);

  // camera overlay
  const cam = S.status.camera;
  let over = '';
  if (!S.live) over = 'Live Preview off: press Live Preview to see the camera and the 3D map';
  else if (!S.streams.length) over = 'Camera off';
  else if (S.level === 'telemetry' || S.level === 'critical') over = `Video paused: the link is at "${S.level}", telemetry first.`;
  else if (!cam || !cam.bridge) over = 'Camera bridge not running (ROS 2)';
  else if (!cam.live) over = 'Waiting for the camera …';
  else if (S.side === 'down' && S.streams.every((s) => !(cam.hz || {})[s]))
    over = S.streams.includes('d_color') ? 'The down camera sends no colour (it streams depth only: live_map.yaml)'
      : 'The down camera is not streaming (live map: sensor camera_down)';
  else if (S.lastFrame && Date.now() - S.lastFrame > 4000) over = 'Waiting for frames …';
  $('cam-over').textContent = over; $('cam-over').hidden = !over;
  $('cam-hz').textContent = S.live && cam && cam.live ? Object.entries(cam.hz || {}).filter(([, h]) => h > 0).map(([k, h]) => `${k} ${h} Hz`).join(' · ') + (cam.source ? ` (${cam.source})` : '') : '';
}

// ---- Telemetry and Mission Progress: from mission_simulator telemetry.js and progress-panel.js
let attitudeCtx = null;
function renderTelemetry(v) {
  $('t-mode').textContent = v.mode || '--';
  const armed = $('t-armed');
  armed.textContent = v.armed ? `ON · ${dur(v.armed_for)}` : 'OFF';
  armed.className = v.armed ? 'val status-armed' : 'val status-disarmed';
  $('t-alt').textContent = fmt(v.alt, 1);
  $('t-gspeed').textContent = fmt(v.gs, 1);
  $('t-heading').textContent = fmt(v.hdg ?? v.yaw, 0);
  $('t-throttle').textContent = fmt(v.throttle, 0);
  const rpm = (v.rpm || []).filter((r) => r !== null && r !== undefined);
  const rpmOn = rpm.length && (v.age || {}).esc < 2;
  $('t-rpm').textContent = rpmOn ? `${Math.round(rpm.reduce((a, b) => a + b, 0) / rpm.length)} rpm` : '-- rpm';
  $('t-rpm').title = rpmOn ? `Each motor: ${rpm.join(' · ')} rpm` : 'No ESC telemetry from PX4 (ESC_STATUS)';
  $('t-vz').textContent = v.climb === undefined || v.climb === null ? 'vert --'
    : `vert ${v.climb > 0.05 ? '+' : ''}${fmt(v.climb, 1)}`;
  const age = v.age || {}, L = v.landing || {};
  $('t-agl').textContent = v.agl !== undefined && age.range < 2 ? fmt(v.agl, 2) : '--';
  const flow = v.flow_q !== undefined && age.flow < 2 ? `${v.flow_q} %` : '--';
  const spd = L.speed !== undefined && L.speed !== null ? `${fmt(L.speed, 2)} m/s · ` : '';
  const caution = L.state === 'CAUTION';
  $('t-flow').textContent = caution ? L.reasons[0] : L.active && L.descent !== null && L.descent !== undefined
    ? `↓${fmt(Math.max(0, L.descent), 2)} · ${spd}${flow}` : `${spd}${flow}`;
  $('t-agl-label').textContent = L.active ? `Landing ${L.state === 'CAUTION' ? '⚠' : 'OK'}` : 'Height AGL m';
  const card = $('t-agl').closest('.telem-card');
  card.classList.toggle('warncard', caution);
  card.title = `Landing monitor, ${L.profile || 'indoor'} profile${L.environment ? ` (lidar: ${L.environment})` : ''}. `
    + 'Height of the landing gear (rangefinder minus its standing reading); below it: flow ground speed · flow quality % (texture). '
    + 'Below the profile height: descent rate, drift, texture, surface. Advisory: nothing is sent to PX4.'
    + (L.reasons && L.reasons.length ? `\n${L.reasons.join('\n')}` : '');
  const fill = $('t-battery-fill');
  if (v.bat_pct !== null && v.bat_pct !== undefined) {
    const pct = Math.max(0, Math.min(100, v.bat_pct));
    $('t-battery').textContent = `${pct}%`;
    fill.style.width = `${pct}%`;
    fill.style.background = pct < 20 ? '#f87171' : pct < 50 ? '#fbbf24' : '#34d399';
  } else { $('t-battery').textContent = '--%'; fill.style.width = '0%'; }
  const amps = v.bat_a !== null && v.bat_a !== undefined;
  $('t-battery-time').textContent = v.bat_v
    ? `${fmt(v.bat_v, 1)} V${amps ? ` · ${fmt(v.bat_v * v.bat_a, 0)} W` : ''}` : 'no data';
  $('t-battery-time').title = v.bat_v ? `${fmt(v.bat_v, 2)} V · ${amps ? `${fmt(v.bat_a, 1)} A · ${fmt(v.bat_v * v.bat_a, 0)} W total`
    : 'no current reading (PX4 power module current not set up)'}` : '';
  const fix = v.gps_fix ?? 0, g = $('t-gps');
  g.textContent = v.gps_fix === undefined ? '--' : fix >= 2 ? `${v.sats ?? 0} satellites` : 'NO FIX';
  g.classList.toggle('status-disarmed', v.gps_fix !== undefined && fix < 2);
  $('t-pos').textContent = v.lat && v.lon && fix >= 2 ? `${v.lat.toFixed(6)}\n${v.lon.toFixed(6)}` : "no position";
  const r = v.roll ?? 0, p = v.pitch ?? 0;
  drawAttitude((r * Math.PI) / 180, (p * Math.PI) / 180);
  $('t-attitude-vals').textContent = `R ${fmt(v.roll, 0)}° P ${fmt(v.pitch, 0)}° Y ${fmt(v.yaw, 0)}°`;
  $('t-attitude-vals').title = `Roll ${fmt(v.roll, 1)}°, pitch ${fmt(v.pitch, 1)}°, yaw ${fmt(v.yaw, 1)}°`;
  setVal('t-ekf', v.ekf_ok === undefined ? '--' : v.ekf_ok ? (v.ekf_pos ? 'OK · position' : 'OK · attitude') : 'NOT OK', v.ekf_ok ? 'good' : 'bad');
  $('t-ekf').title = v.ekf_ok ? (v.ekf_pos ? 'Estimator healthy, with a position solution' : 'Estimator healthy for attitude only (no position solution)') : '';
  setVal('t-hb', v.hb_age === null || v.hb_age === undefined ? '--' : `${fmt(v.hb_age, 1)} s ago`, v.link_ok ? '' : 'bad');
  setVal('t-loss', v.loss_pct === null || v.loss_pct === undefined ? '--' : `${fmt(v.loss_pct, 2)} %`, v.loss_pct > 2 ? 'warnv' : '');
  const landed = ({ ON_GROUND: 'ground', IN_AIR: 'air', TAKEOFF: 'takeoff', LANDING: 'landing' })[v.landed]
    ?? (v.landed || '').replace('_', ' ').toLowerCase();
  setVal('t-flight', `${v.flight_no ? `#${v.flight_no}` : '–'}${landed ? ` · ${landed}` : ''}`);
  $('t-flight').title = `${v.flight_no ? `Flight #${v.flight_no}` : 'No flight yet'}${v.landed ? `; PX4: ${v.landed.replace('_', ' ').toLowerCase()}` : ''}`;
  const Ld = v.landing || {};
  $('t-env').textContent = Ld.environment ? Ld.environment : Ld.profile ? `lidar ? · ${Ld.profile}` : '--';
  $('t-env').title = Ld.environment ? `The live map's lidar says ${Ld.environment}; landing monitor profile: ${Ld.profile || '--'}`
    : `No answer from the lidar (undecided, or the live map is not running); landing monitor profile: ${Ld.profile || '--'}`;
  $('v-unhealthy').textContent = v.unhealthy && v.unhealthy.length ? `PX4 reports unhealthy: ${v.unhealthy.join(', ')}` : '';
}
function drawAttitude(roll, pitch) {
  if (!attitudeCtx) { const c = $('attitude-canvas'); if (!c) return; attitudeCtx = c.getContext('2d'); }
  const ctx = attitudeCtx, w = 200, h = 200, cx = w / 2, cy = h / 2, r = 90;
  ctx.clearRect(0, 0, w, h);
  ctx.save(); ctx.beginPath(); ctx.arc(cx, cy, r, 0, Math.PI * 2); ctx.clip();
  ctx.translate(cx, cy); ctx.rotate(-roll);
  const pitchPx = (pitch / (Math.PI / 2)) * r;
  ctx.fillStyle = '#3b82f6'; ctx.fillRect(-r * 2, -r * 2 + pitchPx, r * 4, r * 2);
  ctx.fillStyle = '#92400e'; ctx.fillRect(-r * 2, pitchPx, r * 4, r * 2);
  ctx.strokeStyle = '#fff'; ctx.lineWidth = 1.5; ctx.beginPath(); ctx.moveTo(-r, pitchPx); ctx.lineTo(r, pitchPx); ctx.stroke();
  for (let deg = -30; deg <= 30; deg += 10) {
    if (deg === 0) continue;
    const py = pitchPx - (deg / 90) * r * 2, lw = deg % 20 === 0 ? 30 : 15;
    ctx.beginPath(); ctx.moveTo(-lw, py); ctx.lineTo(lw, py); ctx.stroke();
    ctx.fillStyle = '#fff'; ctx.font = '9px sans-serif'; ctx.textAlign = 'right'; ctx.fillText(`${deg}`, -lw - 4, py + 3);
  }
  ctx.restore();
  ctx.strokeStyle = '#fbbf24'; ctx.lineWidth = 2.5;
  ctx.beginPath(); ctx.moveTo(cx - 40, cy); ctx.lineTo(cx - 15, cy); ctx.lineTo(cx - 10, cy + 8); ctx.stroke();
  ctx.beginPath(); ctx.moveTo(cx + 40, cy); ctx.lineTo(cx + 15, cy); ctx.lineTo(cx + 10, cy + 8); ctx.stroke();
  ctx.beginPath(); ctx.arc(cx, cy, 3, 0, Math.PI * 2); ctx.fillStyle = '#fbbf24'; ctx.fill();
  ctx.strokeStyle = '#555'; ctx.lineWidth = 2; ctx.beginPath(); ctx.arc(cx, cy, r, 0, Math.PI * 2); ctx.stroke();
}
const MP_STATE = { idle: 'Ready', flying: 'Flying mission', returning: 'Returning home', landing: 'Landing', complete: 'Mission complete' };
const fmtDist = (m) => (m === null || m === undefined || !Number.isFinite(m) ? '--' : m >= 1000 ? `${(m / 1000).toFixed(2)} km` : `${Math.round(m)} m`);
function fmtClock(s) {
  if (s === null || s === undefined || !Number.isFinite(s)) return '--';
  s = Math.max(0, Math.round(s));
  const h = Math.floor(s / 3600), m = Math.floor((s % 3600) / 60), sec = s % 60;
  return h ? `${h}:${String(m).padStart(2, '0')}:${String(sec).padStart(2, '0')}` : `${m}:${String(sec).padStart(2, '0')}`;
}
function renderProgress(p) {
  const state = $('mp-state');
  const bar = (pct) => { $('mp-bar-fill').style.width = `${Math.max(0, Math.min(100, pct))}%`; document.querySelector('.mp-bar').setAttribute('aria-valuenow', String(Math.round(pct))); };
  if (!p) {
    state.textContent = 'No mission'; state.className = 'mp-state';
    $('mp-target').textContent = ''; $('mp-percent').textContent = ''; bar(0);
    for (const id of ['mp-next-dist', 'mp-next-time', 'mp-rem-dist', 'mp-rem-time', 'mp-flight-time', 'mp-flown', 'mp-route']) $(id).textContent = '--';
    $('mp-mismatch').hidden = true;
    return;
  }
  state.textContent = MP_STATE[p.state] || p.state; state.className = `mp-state ${p.state}`;
  $('mp-target').textContent = p.state === 'idle' ? `${p.waypointCount} waypoints` : p.targetWaypoint ? `Waypoint ${p.targetWaypoint} of ${p.waypointCount}` : `All ${p.waypointCount} done`;
  $('mp-percent').textContent = `${Math.round(p.percent)}%`; bar(p.percent);
  const onRoute = p.targetWaypoint !== null && p.state !== 'idle';
  $('mp-next-dist').textContent = onRoute ? fmtDist(p.toNextM) : '--';
  $('mp-next-time').textContent = onRoute ? `ETA ${fmtClock(p.toNextS)}` : (p.state === 'idle' ? 'not started' : '--');
  $('mp-rem-dist').textContent = p.state === 'idle' ? fmtDist(p.routeM) : fmtDist(p.remainingM);
  $('mp-rem-time').textContent = onRoute ? `about ${fmtClock(p.remainingS)} to last waypoint` : p.state === 'idle' ? 'whole route' : 'route done';
  $('mp-flight-time').textContent = fmtClock(p.flightS);
  $('mp-flown').textContent = fmtDist(p.flownM);
  $('mp-route').textContent = `route ${fmtDist(p.routeM)}`;
  const mm = p.mismatch;
  $('mp-mismatch').hidden = !mm;
  if (mm) $('mp-mismatch').textContent = `PX4 holds a mission of ${mm.px4_items} items; the next flight's .plan has ${mm.plan_items}. Progress follows the .plan: upload it (Upload to PX4 \u2026 by the mission, or QGroundControl).`;
}

function renderSensors() {
  const cam = S.status && S.status.camera, v = S.v || {}, r = S.rates || {};
  const hz = (k) => (r[k] ? `${r[k]} Hz` : null);
  if (!cam) setVal('x-cam', 'not used (--no-camera)');
  else setVal('x-cam', cam.live ? `${cam.source === 'preview' ? 'preview' : cam.source === 'live map' ? 'live map' : 'recording'}${cam.res && cam.res.depth ? ` · ${cam.res.depth}` : ''}`
    : cam.bridge ? 'idle' : 'bridge down', cam.live ? 'good' : '');
  const hzs = ['color', 'depth', 'infra1'].filter((k) => (cam && cam.hz || {})[k] !== undefined);
  const hzs2 = hzs.concat(['d_color', 'd_depth'].filter((k) => (cam && cam.hz || {})[k] !== undefined));
  setVal('x-camhz', cam && cam.live ? hzs2.map((k) => `${{ color: 'colour', depth: 'depth', infra1: 'IR', d_color: 'down colour', d_depth: 'down depth' }[k]} ${Math.round(cam.hz[k] || 0)}`).join(' · ') + ' Hz' : '--');
  $('x-camhz').title = 'Frames per second. While nobody watches the camera only depth is counted (it costs CPU); the streams being watched are counted too.';
  setVal('x-imu', hz('HIGHRES_IMU') || hz('SCALED_IMU') || (Object.keys(r).length ? 'no IMU messages' : '--'), r.HIGHRES_IMU >= 40 ? 'good' : '');
  setVal('x-gps', v.gps_fix === undefined ? '--' : `fix ${v.gps_fix} · ${v.sats ?? 0} sats${v.eph ? ` · ${fmt(v.eph, 1)} m` : ''}`, v.gps_fix >= 3 ? 'good' : '');
  setVal('x-range', v.range !== undefined && v.range !== null ? fmt(v.range, 2, ' m') : (r.DISTANCE_SENSOR ? 'no downward sensor' : 'none reporting'));
}

const CMD_HELP = 'Cmd link: can the console\'s buttons (Arm, Hold, Return, Land, Start mission) reach PX4? fc_router watches '
  + 'its send path to TELEM2: ok = flowing, TX STUCK = a press would not arrive, direct = no router, the console only listens.\n';
function setCmd(text, cls, title) {
  $('t-cmd').textContent = text; $('t-cmd').className = cls; $('t-cmd-wrap').title = CMD_HELP + title;
}
function renderCmdLink(r) {
  if (!r) { setCmd('direct', '', 'No router: the console reads TELEM2 itself; nothing can command PX4 from this computer.'); return; }
  const stale = !r.fresh, st = r.state;
  const text = stale ? 'router ?' : st === 'tx_stuck' ? 'TX STUCK' : st === 'running' ? (r.stalls ? `ok (${r.stalls} stall${r.stalls > 1 ? 's' : ''})` : 'ok') : st;
  setCmd(text, stale || st === 'tx_stuck' ? 'bad' : (st !== 'running' || r.stalls) ? 'warnv' : 'good',
    st === 'tx_stuck' ? 'The UART to PX4 stopped transmitting: commands from QGroundControl over Tailscale do NOT reach PX4. Telemetry still arrives. Use the SiK radio or RC.'
      : `fc_router ${st}; ${r.stalls || 0} TX stalls since start; ${r.outq ?? '?'} bytes queued`);
}

function renderStatus() {
  setRulesLocked();
  const st = S.status;
  renderCmdLink(st && st.router);
  const rec = st.recorder;
  if (rec) {
    const on = rec.recording;
    badge('b-rec', on ? 'REC' : 'REC OFF', on ? 'rec' : 'idle');
    for (const k of ['camera', 'mavlink', 'lidar']) {
      const r = rec.kinds[k]; const el = $(`r-${k}`);
      if (!r || !el) continue;
      if (k === 'lidar') el.hidden = !r.running && !r.error && !r.file;
      const name = k === 'mavlink' ? 'MAVLink' : k;
      el.textContent = `${name} ${r.running ? r.state : (r.error ? 'failed' : r.state)}`;
      el.className = `recstat ${r.state === 'recording' ? 'on' : ''} ${r.error && !r.running ? 'err' : ''}`;
      el.title = [r.file, r.error || r.result, ...(r.tail || [])].filter(Boolean).join('\n');
    }
    $('r-auto').checked = rec.auto; $('r-after').textContent = rec.stop_after_disarm_s;
    $('r-session').textContent = rec.session ? rec.session.split('/').pop() : '';
    $('r-size').textContent = rec.bytes ? `${bytes(rec.bytes)}${rec.bytes_per_s ? ` · ${(rec.bytes_per_s / 1e6).toFixed(0)} MB/s` : ''}` : '';
  }
  const g = st.guard;
  if (g) {
    const hits = (g.active || []).length;
    badge('b-guard', !g.running ? 'GUARD OFF' : hits ? `GUARD ${hits} VIOLATION${hits > 1 ? 'S' : ''}` : 'GUARD OK',
      !g.running ? 'offline' : hits ? 'armed' : 'running');
    const win = g.window_s ? ` in the last ${g.window_s >= 120 ? `${Math.round(g.window_s / 60)} min` : `${Math.round(g.window_s)} s`}` : '';
    $('g-meta').textContent = g.running ? `${g.samples} samples${win} · ${fmt(g.eval_ms, 0)} ms/eval${g.age !== null ? ` · ${fmt(g.age, 0)} s ago` : ''}` : (g.error || 'stopped');
    if (g.rules && g.rules.length) {
      $('g-rules').innerHTML = g.rules.map((r) => {
        const cls = r.evaluated === false ? 'na' : r.violated_now ? 'hit' : '';
        const why = r.evaluated === false ? 'no data' : `${r.violation_count || 0}`;
        return `<li class="${cls}" title="${esc(r.tag ? `${r.tag}: samples in violation${win}` : 'not evaluated: no telemetry for it')}"><i></i><b>${esc(r.text)}${r.checks ? `<span class="chk">${esc(r.checks)}${r.tier === 'additional' ? ' · additional' : ''}</span>` : ''}</b><span class="cnt">${why}</span></li>`;
      }).join('');
    }
    $('g-enforce').textContent = g.enforcement === 'advisory'
      ? 'Advisory: vsa_guard reports, it sends nothing to PX4. Taking control will be a separate, explicitly enabled path (decision record, SITL tests, sign-off).'
      : `Enforcement: ${g.enforcement}`;
  }
  const cam = st.camera;
  if (cam) setPreview(cam.preview_on);
  renderSensors();
  renderSlam(st.slam);
  if (window.LiveMapPanel) { window.LiveMapPanel.service(st.live_map_service); window.LiveMapPanel.status(st.live_map); }
  renderEvents();
  renderStaged(st.mission);
}

function renderSystem() {
  renderSensors();
  const s = S.system; if (!s || s.cpu_pct === undefined) return;
  setVal('s-cpu', fmt(s.cpu_pct, 0, '%'), s.cpu_pct > 85 ? 'warnv' : '');
  setVal('s-gpu', fmt(s.gpu_pct, 0, '%'));
  setVal('s-mem', fmt(s.mem_pct, 0, '%'), s.mem_pct > 90 ? 'bad' : '');
  setVal('s-temp', fmt(s.temp_max, 0, ' °C'), s.temp_max > 85 ? 'bad' : s.temp_max > 75 ? 'warnv' : '');
  setVal('s-power', fmt(s.power_w, 1, ' W'));
  setVal('s-disk', `${fmt(s.disk_free_gb, 0, ' GB')} · ${fmt(s.record_minutes_left, 0)} min`, s.record_minutes_left < 15 ? 'bad' : '');
  $('r-disk').textContent = `disk ${fmt(s.record_minutes_left, 0)} min`;
  const w = s.wifi || {};
  setVal('s-net', `${w.ssid ? `Wi-Fi ${w.ssid} ` : ''}${w.signal_dbm ? `${w.signal_dbm} dBm` : 'no Wi-Fi'}${s.tailscale_ip ? ` · Tailscale ${s.tailscale_ip}` : ''}`,
    w.signal_dbm && w.signal_dbm < -75 ? 'warnv' : '');
  $('s-mode').textContent = `${s.power_mode || ''} · load ${(s.load || []).join(' ')}`;
  $('s-rates').textContent = Object.entries(S.rates || {}).map(([k, r]) => `${k} ${r}`).join(' · ') || 'no MAVLink';
}

// ------------------------------------------------------------------ banner: how stale is what we see
setInterval(() => {
  const age = (Date.now() - S.lastTick) / 1000;
  const b = $('banner');
  let text = '', warn = false;
  if (!S.connected || age > 3) {
    text = `No data from the drone for ${dur(age)}. Reconnecting … The drone carries on by itself: recording, the guard and the flight controller do not depend on this page.`;
  } else if (S.v && S.v.link_ok === false) {
    text = `The drone computer hears no heartbeat from PX4 (${S.v.hb_age ?? '?'} s). Check TELEM2.`; warn = true;
  } else if (S.level === 'telemetry' || S.level === 'critical') {
    text = `Weak link (${S.rtt ?? '?'} ms): sending ${S.level === 'critical' ? 'essential telemetry only' : 'telemetry only'}, video paused.`; warn = true;
  }
  b.hidden = !text; b.textContent = text; b.className = warn ? 'warn' : '';
  $('fl-age').textContent = S.connected ? `updated ${age < 1 ? 'now' : `${age.toFixed(0)} s ago`}` : 'offline';
  document.body.classList.toggle('offline', !S.connected);
}, 500);

// ------------------------------------------------------------------ events
// Three channels (Flight / Guard / System, as events.py classifies them). By default only the notable
// ones: notice and above, and every PX4 message; "all" adds the routine ones. Errors show in every tab.
// Guard: one line per rule (broken now or not, how many times, last time) instead of every change.
const EV = { tab: localStorage.getItem('evtab') || 'flight', all: localStorage.getItem('evall') === '1',
             cleared: (() => { try { return JSON.parse(localStorage.getItem('evcleared') || '{}'); } catch (e) { return {}; } })() };
const evKept = (e) => e.t > (EV.cleared[evCh(e)] || 0);     // Clear hides a tab's events up to then (this browser only)
const evCh = (e) => e.ch || (e.source === 'guard' ? 'guard' : ['px4', 'fc', 'command', 'flight'].includes(e.source) ? 'flight' : 'system');
const evNotable = (e) => e.level !== 'info' && e.level !== 'debug' || e.source === 'px4';
const evSerious = (e) => e.level === 'error' || e.level === 'critical';
function addEvents(list) {
  for (const e of list) {
    if (e.seq && e.seq <= S.lastSeq) continue;
    if (e.seq) S.lastSeq = e.seq;
    (evCh(e) === 'guard' ? S.guardEvents : S.events).push(e);
  }
  if (S.events.length > 600) S.events.splice(0, S.events.length - 600);
  if (S.guardEvents.length > 500) S.guardEvents.splice(0, S.guardEvents.length - 500);
  renderEvents();
  if (list.some((e) => ['recorder', 'aeroslam', 'missions'].includes(e.source))) { loadSessions(); }
  if (list.some((e) => e.source === 'missions')) loadMissions();
}

function guardRules() {
  // per rule: the guard's own status (text, violated now, count: as in the Guard panel), with the last
  // violation time from the events this page holds; rules only seen in events are added from those
  const last = new Map(), seen = new Map();
  for (const e of S.guardEvents) {
    if (!e.tag) continue;
    const on = e.text.startsWith('violation');
    if (on) last.set(e.tag, e.t);
    const r = seen.get(e.tag) || { text: e.text.replace(/^(violation|cleared): /, ''), n: 0 };
    if (on) r.n += 1;
    r.on = on; seen.set(e.tag, r);
  }
  const g = (S.status && S.status.guard) || {};
  if (g.rules && g.rules.length) {
    return g.rules.filter((r) => r.evaluated !== false).map((r) => ({
      text: r.text, tag: r.tag, on: !!r.violated_now, n: r.violation_count || 0, last: last.get(r.tag) || 0 }));
  }
  return [...seen.entries()].map(([tag, r]) => ({ ...r, tag, last: last.get(tag) || 0 }));
}
function evLine(e) {
  return `<li class="${esc(e.level)}"><span>${hhmmss(e.t)}</span><span class="src">${esc(e.source)}</span><span>${esc(e.text)}</span></li>`;
}
function renderEvents() {
  const rules = guardRules(), broken = rules.filter((r) => r.on).length;
  $('ev-n-guard').textContent = broken ? String(broken) : '';
  document.querySelectorAll('[data-evtab]').forEach((b) => {
    b.classList.toggle('on', b.dataset.evtab === EV.tab); b.setAttribute('aria-selected', b.dataset.evtab === EV.tab ? 'true' : 'false');
  });
  $('ev-all').checked = EV.all;
  const serious = (e) => evSerious(e) && evCh(e) !== EV.tab;
  let html = '';
  if (EV.tab === 'guard' && !EV.all) {
    html = rules.sort((a, b) => (b.on - a.on) || (b.last - a.last)).map((r) =>
      `<li class="rule ${r.on ? 'on' : 'off'}" title="${esc(r.tag)}: last broken at the time on the left; the number counts samples in violation in the guard's short window (a few seconds), as in the Guard panel">`
      + `<span>${r.last ? hhmmss(r.last) : ''}</span><span>${r.on ? '● ' : ''}${esc(r.text)}</span>`
      + `<span class="num">${r.n}${r.on ? ' · now' : ''}</span></li>`).join('');
    const other = S.guardEvents.filter((e) => !e.tag && evNotable(e)).concat(S.events.filter(serious)).filter(evKept);
    html += other.sort((a, b) => b.seq - a.seq).slice(0, 100).map(evLine).join('');
  } else {
    const pool = EV.tab === 'guard' ? S.guardEvents : S.events.filter((e) => evCh(e) === EV.tab);
    const shown = pool.filter((e) => EV.all || evNotable(e)).concat(EV.tab === 'guard' ? S.events.filter(serious) : S.guardEvents.filter(serious).concat(S.events.filter(serious)));
    html = shown.filter(evKept).sort((a, b) => b.seq - a.seq).slice(0, 200).map(evLine).join('');
  }
  $('events').innerHTML = html || `<li class="empty">${EV.all ? 'Nothing yet.' : 'Nothing notable. Tick "all" for the routine events.'}</li>`;
}
document.querySelectorAll('[data-evtab]').forEach((b) => b.addEventListener('click', () => {
  EV.tab = b.dataset.evtab; try { localStorage.setItem('evtab', EV.tab); } catch (e) { /* private mode */ }
  renderEvents();
}));
$('ev-clear').addEventListener('click', () => {
  EV.cleared[EV.tab] = Date.now() / 1000;
  try { localStorage.setItem('evcleared', JSON.stringify(EV.cleared)); } catch (e) { /* private mode */ }
  renderEvents();
});
$('ev-all').addEventListener('change', (e) => {
  EV.all = e.target.checked; try { localStorage.setItem('evall', EV.all ? '1' : '0'); } catch (x) { /* private mode */ }
  renderEvents();
});

// ------------------------------------------------------------------ map (local north/east, no tiles needed)
function drawMap() { if (typeof Planner !== 'undefined') Planner.drawOverlays(); }
window.addEventListener('resize', () => Planner.resize());
function drawSpark() {
  const c = $('spark'); if (!c) return; const dpr = window.devicePixelRatio || 1; const W = c.clientWidth, H = c.clientHeight; if (!W) return;
  c.width = W * dpr; c.height = H * dpr; const g = c.getContext('2d'); g.setTransform(dpr, 0, 0, dpr, 0, 0);
  const h = S.history.filter((x) => x[1] !== null && x[1] !== undefined);
  if (h.length < 2) return;
  const t0 = h[0][0], t1 = h[h.length - 1][0];
  const plot = (idx, color) => {
    const vals = h.map((x) => x[idx] ?? 0); const lo = Math.min(...vals, 0), hi = Math.max(...vals, 1);
    g.strokeStyle = color; g.lineWidth = 1.5; g.beginPath();
    h.forEach((x, i) => { const px = ((x[0] - t0) / Math.max(t1 - t0, 1)) * W, py = H - 3 - ((vals[i] - lo) / (hi - lo)) * (H - 18); i ? g.lineTo(px, py) : g.moveTo(px, py); });
    g.stroke();
  };
  plot(1, css('--accent')); plot(2, css('--green'));
  g.font = '10px sans-serif'; g.fillStyle = css('--accent'); g.fillText(`altitude ${fmt(h[h.length - 1][1], 1)} m`, 2, 10);
  g.fillStyle = css('--green'); g.fillText(`ground speed ${fmt(h[h.length - 1][2], 1)} m/s`, 100, 10);
  g.fillStyle = css('--text-dim'); g.fillText(`last ${Math.round((t1 - t0) / 60)} min`, W - 44, 10);
}

// ------------------------------------------------------------------ AeroSLAM (in the Sessions panel)
// Local = on the drone or on a field workstation (same AeroSLAM service as the server, on the local
// network); Remote = slam.aeromosaix.cloud. Each session shows its latest result per place.
const SLAM_NAME = { drone: 'Local (drone)', workstation: 'Local (workstation)', remote: 'Remote', process: 'Local (drone)', upload: 'Remote' };
function renderSlam(sl) {
  if (!sl) return;
  const prev = S.slam; S.slam = sl;
  const cur = sl.current;
  $('sl-meta').textContent = !sl.ready ? 'AeroSLAM not set up' : cur ? `${SLAM_NAME[cur.kind] || cur.kind}: working` : '';
  $('sl-meta').hidden = !$('sl-meta').textContent;
  if (document.activeElement !== $('sl-local')) $('sl-local').value = sl.local || 'drone';
  if (document.activeElement !== $('sl-ws')) $('sl-ws').value = sl.workstation_url || '';
  $('sl-ws').hidden = $('sl-local').value !== 'workstation';
  $('sl-why').textContent = !sl.ready ? sl.why : '';
  $('sl-current').innerHTML = cur ? `
    <div class="job ${cur.kind !== 'drone' && cur.kind !== 'process' ? 'uploading' : ''}"><div class="job-head"><div class="job-title"><b>${esc(SLAM_NAME[cur.kind] || cur.kind)}</b><span class="dim">${esc(cur.session)}</span></div>
    <button class="btn btn-sm" data-cmd="slam/cancel" type="button">Cancel</button></div>
    <div class="bar"><i></i></div><span class="small dim">${esc(cur.step || '')} ${esc(cur.message || '')}</span></div>` : '';
  const bar = $('sl-current').querySelector('.bar i');   // set through the DOM: CSP forbids style attributes
  if (bar && cur) bar.style.width = `${Math.max(2, Math.min(100, Number(cur.progress) || 0))}%`;
  const ended = (x) => (x && x.jobs || []).filter((j) => j.state !== 'running').map((j) => j.id).join();
  if (!prev || ended(prev) !== ended(sl)) loadSessions();     // a job ended: show its result on the session
}
function sesJobs(name) {
  const latest = {};
  for (const j of (S.slam && S.slam.jobs) || []) {
    const k = { process: 'drone', upload: 'remote' }[j.kind] || j.kind;
    if (j.session === name && j.state !== 'running' && !latest[k]) latest[k] = j;
  }
  return Object.entries(latest).map(([k, j]) => {
    const link = j.viewer ? `<a href="${esc(safeUrl(j.viewer))}" target="_blank" rel="noopener">3D map</a>`
      : j.result_url ? `<a href="${esc(safeUrl(j.result_url))}" target="_blank" rel="noopener">3D map</a>` : '';
    return `<span><span class="dim">${esc(SLAM_NAME[k] || k)}:</span> ${j.state === 'done' ? (link || 'done') : `<span class="error" title="${esc(j.message || '')}">${esc(j.state)}</span>`}</span>`;
  }).join('');
}
async function saveSlamSettings() {
  try { renderSlam(await cmd('slam/settings', { local: $('sl-local').value, workstation_url: $('sl-ws').value })); }
  catch (e) { /* shown as an event */ }
}
$('sl-local').onchange = () => { $('sl-ws').hidden = $('sl-local').value !== 'workstation'; if ($('sl-local').value === 'workstation' && !$('sl-ws').value) { $('sl-ws').focus(); return; } saveSlamSettings(); };
$('sl-ws').onchange = saveSlamSettings;

// ------------------------------------------------------------------ sessions and flight reports
let sesTimer = null;
let sesLimit = 3;
async function loadSessions() {
  clearTimeout(sesTimer);
  if (S.level === 'critical') { sesTimer = setTimeout(loadSessions, 30000); return; }
  try {
    const list = await get(`sessions?limit=${sesLimit + 1}`);
    $('ses-more').hidden = list.length <= sesLimit; list.length = Math.min(list.length, sesLimit);
    $('ses-list').innerHTML = list.length ? list.map((s) => `
      <div class="item"><div class="row spread"><span class="t">${esc(s.name)}</span><span class="dim">${bytes(s.bytes)}${s.recording.length ? ' · <b class="error">recording</b>' : ''}</span></div>
      <span class="dim">${s.camera.length || s.mavlink.length ? `${s.camera.length ? 'camera' : 'no camera'} · ${s.mavlink.length ? 'MAVLink' : 'no MAVLink'}${(s.lidar || []).length ? ' · lidar' : ''}`
        : s.other ? 'older recording format (not read here)' : 'empty folder'}</span>
      ${sesJobs(s.name) ? `<div class="sesjobs">${sesJobs(s.name)}</div>` : ''}
      <div class="acts">
        <button class="btn btn-sm" type="button" data-ses="${s.report ? 'report' : 'compare'}" data-name="${esc(s.name)}" ${s.report || (s.mavlink.length && !s.recording.length) ? '' : 'disabled'} title="${s.report ? 'Open the saved flight report' : 'Compare this flight with its mission and the simulator; saved on the drone'}">Flight report</button>
        <button class="btn btn-sm" type="button" data-ses="local" data-name="${esc(s.name)}" ${s.camera.length && s.mavlink.length && !s.recording.length ? '' : 'disabled'} title="3D map with AeroSLAM here in the field: on the drone or the workstation (setting above)">Local</button>
        <button class="btn btn-sm" type="button" data-ses="remote" data-name="${esc(s.name)}" ${s.camera.length && s.mavlink.length && !s.recording.length ? '' : 'disabled'} title="Publish on slam.aeromosaix.cloud (public 3D map hosting): the map made on the drone if there is one, else the recording (processed there)">Remote</button>
        <button class="btn btn-sm danger" type="button" data-ses="delete" data-name="${esc(s.name)}" data-bytes="${esc(s.bytes)}" ${s.recording.length ? 'disabled title="being recorded"' : 'title="Delete this session from the drone"'}>Delete</button>
      </div></div>`).join('') : '<span class="dim">No sessions yet.</span>';
  } catch (e) { /* shown as an event */ }
  sesTimer = setTimeout(loadSessions, S.level === 'full' ? 15000 : 30000);
}
$('ses-refresh').onclick = loadSessions;
$('ses-more').onclick = () => { sesLimit += 8; loadSessions(); };
document.addEventListener('click', (e) => { const x = e.target.closest('[data-close-item]'); if (x) x.closest('.item').remove(); });
document.addEventListener('click', async (e) => {
  const b = e.target.closest('[data-ses]'); if (!b) return;
  const name = b.dataset.name, act = b.dataset.ses;
  if (act === 'delete') {
    const size = bytes(Number(b.dataset.bytes) || 0);
    if (!confirm(`Delete session ${name} (${size}) from the drone?\n\nIts recordings (camera, MAVLink, lidar) and its flight report are removed for good. This cannot be undone.`)) return;
    b.disabled = true;
    try { await cmd(`sessions/${encodeURIComponent(name)}/delete`, { expect_bytes: Number(b.dataset.bytes) }); toast(`Session ${name} deleted (${size}).`); }
    catch (err) { b.disabled = false; } finally { loadSessions(); }
    return;
  }
  if (act === 'local' || act === 'remote') {
    const force = S.status.recorder && S.status.recorder.recording
      ? confirm('A recording is running. Run AeroSLAM anyway? It will compete with the recorder for CPU.') : false;
    if (S.status.recorder && S.status.recorder.recording && !force) return;
    await cmd(`slam/${act}`, { session: name, force });
  } else if (act === 'compare') {
    showReport(await cmd(`sessions/${encodeURIComponent(name)}/compare`, {}));
    loadSessions();                                   // its button now opens the saved report
  } else if (act === 'report') {
    showReport(await get(`reports/${encodeURIComponent(name)}`));
  } else if (act === 'refly') {
    showReport(await cmd(`reports/${encodeURIComponent(name)}/refly`));
  } else if (act === 'refresh') {
    showReport(await cmd(`reports/${encodeURIComponent(name)}/refresh`));
  }
});

function cmpTable(rows, a = 'sim', b = 'real') {
  return `<table class="cmp"><tr><th></th><th>${a}</th><th>${b}</th><th>Δ</th></tr>${rows.map((r) =>
    `<tr><td>${esc(r.field)}</td><td>${esc(r.sim ?? '--')}</td><td>${esc(r.real ?? '--')}</td><td>${esc(r.delta ?? '')}${r.delta_pct !== undefined && r.delta_pct !== null ? ` (${esc(r.delta_pct)}%)` : ''}</td></tr>`).join('')}</table>`;
}
function showReport(rep) {
  S.simTrack = rep.sim_track || [];
  if (rep.real && rep.real.track) { S.track = rep.real.track.map((p) => [p[0], p[1], p[2], p[3]]); S.flightNo = -1; }
  drawMap();
  const s = rep.real.summary;
  const te = rep.track_error;
  $('report').innerHTML = `<div class="item"><div class="row spread"><span class="t">Flight report · ${esc(rep.session)}</span>
    <button class="btn btn-sm linkish" type="button" data-close-item>close</button></div>
    <span class="dim">${rep.mission ? `mission: ${esc(rep.mission.name)}` : 'no mission staged for this flight: summary only'}</span>
    ${rep.sim_vs_real ? cmpTable(rep.sim_vs_real) : `<table class="cmp">${Object.entries(s).map(([k, v]) => `<tr><td>${esc(k)}</td><td>${esc(v ?? '--')}</td></tr>`).join('')}</table>`}
    ${te && te.points ? `<span class="small">track vs simulation: median ${esc(te.median_m)} m, 95% ${esc(te.p95_m)} m, max ${esc(te.max_m)} m</span>` : ''}
    ${rep.refly ? `<span class="small">re-fly in simulator: run ${esc(rep.refly.run_id)} · ${esc(rep.refly.status)}</span>` : ''}
    ${rep.refly_vs_real ? cmpTable(rep.refly_vs_real, 're-fly', 'real') : ''}
    <div class="acts"><button class="btn btn-sm" type="button" data-ses="compare" data-name="${esc(rep.session)}" title="Build the report again from the session's MAVLink log">Rebuild</button>
    ${rep.mission ? `<button class="btn btn-sm" type="button" data-ses="refly" data-name="${esc(rep.session)}">Re-fly in simulator</button>` : ''}
    ${rep.refly ? `<button class="btn btn-sm" type="button" data-ses="refresh" data-name="${esc(rep.session)}">Refresh re-fly</button>` : ''}</div>
    <span class="dim small">Saved on the drone in ~/Flight_Data/console/reports/${esc(rep.session)}.json: the sim-vs-real record for tuning the simulator.</span></div>`;
}

// ------------------------------------------------------------------ missions (sim -> real)
function renderStaged(m) {
  // the next flight's mission is shown on the map (its plan, and its simulated track once simulated)
  $('mi-meta').textContent = m ? `next flight: ${m.name}` : 'no mission for the next flight';
  $('mi-meta').title = $('mi-meta').textContent;
  if (S.status.sim_url && /^https?:\/\//.test(S.status.sim_url)) $('sim-link').href = S.status.sim_url;
  Planner.fromStatus(m);
  if (!m) { S.simTrack = []; S.stagedKey = null; drawMap(); return; }
  const key = `${m.id}:${m.summary ? 1 : 0}`;
  if (S.stagedKey !== key) {
    S.stagedKey = key;
    get(`missions/${encodeURIComponent(m.id)}`).then((full) => { S.simTrack = full.sim_track || []; drawMap(); }).catch(() => {});
  }
}

// ---- mission generator: a few numbers -> waypoints -> simulator -> next flight
const GEN = { d: null, limit: 4, keys: ['waypoints', 'radius_m', 'alt_m', 'speed_mps', 'alt_var_m', 'hold_s'] };
function genFill(g) {
  let saved = {}; try { saved = JSON.parse(localStorage.getItem('gen') || '{}'); } catch (e) { /* none */ }
  for (const k of GEN.keys) {
    const el = $(`gen-${k}`), lim = g.params[k];
    el.min = lim.min; el.max = lim.max; el.title = `${el.title ? `${el.title}. ` : ''}${lim.min} to ${lim.max}`;
    if (el.value === '') el.value = saved[k] ?? lim.default;
  }
  if (saved.path) $('gen-path').value = saved.path;
  const sel = $('gen-home'), cur = sel.value || saved.home;
  sel.innerHTML = g.homes.map((h) => `<option value="${esc(h.from)}">${esc(h.label)} · ${esc(h.lat.toFixed(5))}, ${esc(h.lon.toFixed(5))}</option>`).join('')
    + '<option value="entered">Enter coordinates …</option>';
  if ([...sel.options].some((o) => o.value === cur)) sel.value = cur;
  if (saved.lat !== undefined && $('gen-lat').value === '') { $('gen-lat').value = saved.lat; $('gen-lon').value = saved.lon; }
  genHome();
}
function genHome() { document.querySelectorAll('.genform .ll').forEach((l) => { l.hidden = $('gen-home').value !== 'entered'; }); }
$('gen-home').onchange = genHome;
$('gen-go').onclick = async () => {
  const params = { path: $('gen-path').value };
  for (const k of GEN.keys) {
    const el = $(`gen-${k}`);
    if (!el.checkValidity() || el.value === '') { el.focus(); $('gen-msg').textContent = `${el.parentElement.firstChild.textContent.trim()}: ${el.min} to ${el.max}`; return; }
    params[k] = Number(el.value);
  }
  if ($('gen-seed').value !== '') params.seed = Number($('gen-seed').value);
  const from = $('gen-home').value;
  const home = from === 'entered' ? { from, lat: Number($('gen-lat').value), lon: Number($('gen-lon').value) } : { from };
  localStorage.setItem('gen', JSON.stringify({ ...params, seed: undefined, home: from, lat: $('gen-lat').value, lon: $('gen-lon').value }));
  $('gen-go').disabled = true; $('gen-msg').textContent = 'Generating …';
  try {
    const g = await cmd('missions/generate', { params, home, preview: true });
    Planner.loadGenerated(g);
    $('gen-msg').textContent = `On the map (seed ${g.source.params.seed}): edit it there, then Simulate & use next.`;
    $('h-map').scrollIntoView({ block: 'nearest', behavior: 'smooth' });
  } catch (e) { $('gen-msg').textContent = e.message; } finally { $('gen-go').disabled = false; }
};
function simLine(m) {
  const s = m.sim || {}, sum = m.summary;
  if (sum && sum.flightTimeS) return `simulated: ${dur(sum.flightTimeS)} · ${fmt(sum.distanceFlownM, 0)} m · ${fmt(sum.energyUsedWh, 1)} Wh`;
  if (s.run_id && !['completed', 'failed', 'timeout', 'cancelled'].includes(s.status)) return `<span class="warn-text">simulating (${esc(s.status || 'queued')}) …</span>`;
  if (s.error) return `<span class="error">not simulated: ${esc(s.error)}</span>`;
  return m.source && m.source.kind === 'plan_file' ? 'imported .plan' : 'not simulated';
}
async function loadMissions() {
  try {
    const d = await get('missions');
    GEN.d = d; S.simKey = d.sim_key; S.keyFile = d.key_file;
    if (d.generator) genFill(d.generator);
    const all = d.missions.sort((a, b) => (b.created || 0) - (a.created || 0));
    $('mi-count').textContent = all.length ? `${all.length}` : '';
    $('mi-more').hidden = all.length <= GEN.limit;
    $('mi-list').innerHTML = all.slice(0, GEN.limit).map((m) => {
      const next = d.staged === m.id, simulable = !(m.summary && m.summary.flightTimeS) && !(m.sim && m.sim.run_id && !['failed', 'timeout', 'cancelled'].includes(m.sim.status));
      const when = m.created ? new Date(m.created * 1000).toLocaleString([], { month: 'short', day: 'numeric', hour: '2-digit', minute: '2-digit' }) : '';
      const src = m.source && m.source.kind === 'sim_run' ? 'simulator run' : m.source && m.source.kind === 'generated' ? `seed ${esc(m.source.params.seed)}` : '';
      return `<div class="item"><div class="row spread"><span class="t">${esc(m.name)}${next ? '<span class="tag next">next flight</span>' : ''}${S.px4Mission && S.px4Mission.id === m.id ? '<span class="tag next" title="Uploaded by the console and read back the same">on PX4 ✓</span>' : ''}${m.flown && m.flown.length ? `<span class="tag flown" title="${esc(m.flown.join(', '))}">flown ${m.flown.length}×</span>` : ''}</span>
        <span class="dim small">${esc(when)}</span></div>
        <span class="dim small">${simLine(m)}${src ? ` · ${src}` : ''}</span>
        <div class="acts">
          ${next ? '' : `<button class="btn btn-sm" type="button" data-mis="stage" data-id="${esc(m.id)}" title="Make it the next flight's mission (shown on the map, used by the flight report)">Use next</button>`}
          ${next && d.fc_upload ? `<button class="btn btn-sm" type="button" data-up="1" title="Through fc-command: checked, uploaded, read back (ADR 0003)">Upload to PX4 …</button>` : ''}
          ${next && CMD.st && CMD.st.fc_start && S.px4Mission && S.px4Mission.id === m.id ? `<button class="btn btn-sm btn-primary" type="button" data-start="1" title="Through fc-command: arm if needed and start this mission from the ground; the pilot's switches win (ADR 0005)">Start mission …</button>` : ''}
          <a class="btn btn-sm" href="/api/missions/${encodeURIComponent(m.id)}/plan" download title="For QGroundControl">.plan</a>
          ${simulable ? `<button class="btn btn-sm" type="button" data-mis="simulate" data-id="${esc(m.id)}">Simulate</button>` : ''}
          <button class="btn btn-sm danger" type="button" data-mis="delete" data-id="${esc(m.id)}" data-name="${esc(m.name)}">Delete</button>
        </div></div>`;
    }).join('') || '<span class="dim">None yet: generate one above.</span>';
    if (all.some((m) => m.sim && m.sim.run_id && !['completed', 'failed', 'timeout', 'cancelled'].includes(m.sim.status))) {
      clearTimeout(GEN.t); GEN.t = setTimeout(loadMissions, 10000);   // events also refresh it when the run ends
    }
  } catch (e) { /* event shown */ }
}
$('mi-more').onclick = () => { GEN.limit += 8; loadMissions(); };
$('mi-sim').addEventListener('toggle', async (e) => {
  if (!e.target.open) return;
  const el = $('mi-runs');
  if (S.simKey === false) { el.innerHTML = `<span class="warn-text small">No simulator API key on the drone. Put it in <code>${esc(S.keyFile)}</code> (mode 600).</span>`; return; }
  el.innerHTML = '<span class="dim">Loading …</span>';
  try {
    const runs = await get('sim/runs?limit=25');
    el.innerHTML = runs.length ? runs.map((r) => `<div class="item"><div class="row spread"><span class="t">${esc(r.name || r.id)}</span>
      <span class="dim">${r.summary ? `${dur(r.summary.flightTimeS)} · ${fmt(r.summary.distanceFlownM, 0)} m` : esc(r.status)}</span></div>
      <div class="acts"><button class="btn btn-sm btn-primary" type="button" data-mis="sim" data-id="${esc(r.id)}">Use as next mission</button></div></div>`).join('')
      : '<span class="dim">No completed runs.</span>';
  } catch (err) { el.innerHTML = `<span class="error">${esc(err.message)}</span>`; }
});
document.addEventListener('click', (e) => {
  const up = e.target.closest('[data-up]'), go = e.target.closest('[data-start]');
  if (!up && !go) return;
  openCmd(up ? 'upload' : 'start'); $('cmd-panel').scrollIntoView({ block: 'nearest', behavior: 'smooth' });
});
document.addEventListener('click', async (e) => {
  const b = e.target.closest('[data-mis]'); if (!b) return;
  b.disabled = true;
  try {
    if (b.dataset.mis === 'sim') { const m = await cmd('missions/from-sim', { run_id: b.dataset.id }); await cmd(`missions/${encodeURIComponent(m.id)}/stage`); }
    if (b.dataset.mis === 'stage') await cmd(`missions/${encodeURIComponent(b.dataset.id)}/stage`);
    if (b.dataset.mis === 'simulate') await cmd(`missions/${encodeURIComponent(b.dataset.id)}/simulate`);
    if (b.dataset.mis === 'delete') {
      if (!confirm(`Delete the mission "${b.dataset.name}" from the drone's records?\n\nFlight reports that used it keep their copy.`)) return;
      await cmd(`missions/${encodeURIComponent(b.dataset.id)}/delete`);
    }
    loadMissions();
  } finally { b.disabled = false; }
});
$('mi-file').onchange = async (e) => {
  const f = e.target.files[0]; if (!f) return;
  const m = await cmd('missions/import', { text: await f.text(), name: f.name.replace(/\.plan$/, '') });
  await cmd(`missions/${encodeURIComponent(m.id)}/stage`); loadMissions(); e.target.value = '';
};

// ------------------------------------------------------------------ start
try { setStreams(JSON.parse(localStorage.getItem('streams') || '["depth"]')); } catch (e) { setStreams(['depth']); }
try { setSide(localStorage.getItem('camside') || 'front'); } catch (e) { setSide('front'); }
Planner.init();
$('c-full').onclick = () => { const w = document.querySelector('.camwrap'); if (document.fullscreenElement) document.exitFullscreen(); else if (w.requestFullscreen) w.requestFullscreen(); };
connect();
drawMap();

// ------------------------------------------------------------------ guard rules editor
// The fields are what the guard checks; vsa_guard validates them on the drone before they apply.
const GE = { data: null };
const OPS = { turn: ['forbid'] };
const opsFor = (m) => OPS[m] || ['min', 'max'];
const OP_WORD = { min: 'at least', max: 'at most', forbid: 'forbid' };
function ruleText(m, op, v) {
  const t = {
    'altitude min': `Stay above ${v} m altitude`, 'altitude max': `Stay below ${v} m altitude`,
    'speed max': `Do not exceed ${v} m/s speed`, 'speed min': `Keep speed above ${v} m/s`,
    'turn forbid': `No ${v} turns`, 'dwell max': `Do not stay in one place for more than ${v} s`,
    'attitude max': `Keep pitch and roll within ${v} degrees`, 'obstacle_distance min': `Keep at least ${v} m from obstacles`,
  }[`${m} ${op}`];
  return t || `${m} ${op} ${v}`;
}
function ruleRow(r) {
  const sc = GE.data.schema;
  const d = document.createElement('div'); d.className = 'r';
  const opt = (vals, cur, label = (x) => x) => vals.map((x) => `<option value="${esc(x)}"${String(x) === String(cur) ? ' selected' : ''}>${esc(label(x))}</option>`).join('');
  d.innerHTML = `<div class="f">
      <select class="tier" title="absolute: must hold; additional: also checked">${opt(sc.tiers, r.tier)}</select>
      <select class="metric">${opt(sc.metrics, r.metric, (x) => x.replace('_', ' '))}</select>
      <select class="op"></select><span class="vwrap"></span><span class="unit dim small"></span>
      <button class="btn btn-sm linkish rm" type="button" title="Remove this rule">✕</button></div>
    <input type="text" class="txt" maxlength="200" placeholder="Description">
    <span class="chk"></span><span class="warn-text small stale" hidden>Check the description: it may no longer say what the rule checks.</span>`;
  const q = (c) => d.querySelector(c);
  q('.txt').value = r.text || '';
  q('.txt').dataset.auto = r.text === ruleText(r.metric, r.operator, r.value) ? '1' : '';
  const setOps = (keep) => {
    const m = q('.metric').value;
    q('.op').innerHTML = opt(opsFor(m), keep, (x) => OP_WORD[x] || x);
    const old = q('.val') ? q('.val').value : r.value;
    q('.vwrap').innerHTML = m === 'turn'
      ? `<select class="val">${opt(sc.turn_values, ['left', 'right'].includes(old) ? old : 'left', (x) => `${x} turns`)}</select>`
      : `<input class="val" type="number" step="any" inputmode="decimal" value="${esc(isNaN(parseFloat(old)) ? '' : parseFloat(old))}">`;
    q('.unit').textContent = sc.units[m] || '';
  };
  let last = { m: r.metric, op: r.operator, v: String(r.value) };
  const num = (x) => String(x).replace(/\.0+$/, '');
  const refresh = () => {
    const m = q('.metric').value, op = q('.op').value, v = q('.val').value;
    const auto = ruleText(m, op, v === '' ? '?' : v);
    const txt = q('.txt');
    if (txt.dataset.auto || !txt.value.trim()) { txt.value = auto; txt.dataset.auto = '1'; } else if (m !== last.m || op !== last.op || num(v) !== num(last.v)) {
      // a description written by hand: carry a changed number over ("above 2 meters" -> "above 3 meters"),
      // and flag it when the description cannot follow (other metric or limit, or no number to replace)
      const re = new RegExp(`(^|[^0-9.])${num(last.v).replace('.', '\\.')}(?![0-9.])`);
      const same = m === last.m && op === last.op;
      if (same && v !== '' && re.test(txt.value)) txt.value = txt.value.replace(re, `$1${num(v)}`);
      else txt.dataset.stale = '1';
    }
    q('.stale').hidden = !txt.dataset.stale;
    last = { m, op, v };
    q('.chk').textContent = `checks: ${m} ${op} ${v === '' ? '?' : v}${sc.units[m] ? ` ${sc.units[m]}` : ''}`;
    d.classList.remove('bad');
  };
  setOps(r.operator); refresh();
  q('.metric').onchange = () => { setOps(q('.op').value); refresh(); };
  d.addEventListener('input', (e) => {
    if (e.target.classList.contains('txt')) { e.target.dataset.auto = ''; e.target.dataset.stale = ''; q('.stale').hidden = true; } else refresh();
  });
  d.addEventListener('change', (e) => { if (!e.target.classList.contains('txt')) refresh(); });
  q('.rm').onclick = () => d.remove();
  return d;
}
function renderRulesEditor() {
  const g = GE.data;
  $('g-edit-ver').textContent = `version ${g.version || '?'}`;
  const rows = $('g-edit-rows'); rows.innerHTML = '';
  (g.rules || []).forEach((r) => rows.appendChild(ruleRow(r)));
  $('g-edit-msg').textContent = g.ok === false ? `The current file is not valid: ${g.error}` : '';
  setRulesLocked();
  $('g-edit-log').innerHTML = (g.changes || []).map((c) =>
    `<li><span class="dim">${new Date(c.t * 1000).toLocaleString()}</span> · ${esc(c.who)} · ${esc(c.action)}${c.summary && c.summary.length ? `: ${esc(c.summary.join('; '))}` : ''}${c.note ? ` <i>(${esc(c.note)})</i>` : ''}</li>`).join('') || '<li class="dim">No changes yet.</li>';
}
function setRulesLocked() {
  if ($('g-edit').hidden) return;
  const armed = !!(S.v && S.v.armed);
  $('g-edit-save').disabled = armed; $('g-edit-default').disabled = armed;
  $('g-edit-save').title = armed ? 'PX4 is armed: rules can be changed only while disarmed' : '';
  if (armed) $('g-edit-msg').textContent = 'PX4 is armed: the rules can be changed after disarming.';
}
async function openRulesEditor() {
  $('g-edit-msg').textContent = '';
  try { GE.data = await get('guard/rules'); } catch (e) { return; }
  $('g-edit').hidden = false; $('g-edit-open').hidden = true;
  renderRulesEditor();
}
function closeRulesEditor() { $('g-edit').hidden = true; $('g-edit-open').hidden = false; }
function collectRules() {
  return [...$('g-edit-rows').querySelectorAll('.r')].map((d) => {
    const m = d.querySelector('.metric').value, v = d.querySelector('.val').value;
    return { tier: d.querySelector('.tier').value, metric: m, operator: d.querySelector('.op').value,
      value: m === 'turn' ? v : (v === '' ? null : Number(v)), text: d.querySelector('.txt').value.trim() };
  });
}
async function saveRules(path, body) {
  const btns = ['g-edit-save', 'g-edit-default'].map($); btns.forEach((b) => { b.disabled = true; });
  try {
    GE.data = await cmd(path, body);
    $('g-edit-note').value = '';
    closeRulesEditor();
  } catch (e) {
    $('g-edit-msg').textContent = e.message;
    const m = /rule (\d+)/.exec(e.message); const rows = $('g-edit-rows').querySelectorAll('.r');
    if (m && rows[m[1] - 1]) rows[m[1] - 1].classList.add('bad');
  } finally { btns.forEach((b) => { b.disabled = false; }); setRulesLocked(); }
}
$('g-edit-open').onclick = openRulesEditor;
$('g-edit-cancel').onclick = closeRulesEditor;
$('g-edit-add').onclick = () => {
  const r = { tier: 'absolute', metric: 'altitude', operator: 'max', value: 30 };
  r.text = ruleText(r.metric, r.operator, r.value);
  $('g-edit-rows').appendChild(ruleRow(r));
};
$('g-edit-save').onclick = () => saveRules('guard/rules', { rules: collectRules(), base_version: GE.data.version, note: $('g-edit-note').value });
$('g-edit-default').onclick = () => {
  if (confirm('Replace the guard rules with vsa_guard\'s reviewed defaults?')) saveRules('guard/rules/default', { base_version: GE.data.version });
};

// ------------------------------------------------------------------ arm / disarm through fc-command (ADR 0002)
// One request per action, never retried (a token is single-use anyway). The page id lives in
// sessionStorage: each tab is its own page for "one controller at a time".
const CMD = { client: sessionStorage.getItem('consoleClient'), st: null, prep: null, timer: null, raf: null };
if (!CMD.client) {
  CMD.client = [...crypto.getRandomValues(new Uint8Array(12))].map((b) => b.toString(16).padStart(2, '0')).join('');
  sessionStorage.setItem('consoleClient', CMD.client);
}
async function ctl(path, body, method = 'POST', timeoutMs = 20000) {
  const r = await fetch(`/api/${path}`, {
    method, headers: { 'Content-Type': 'application/json', 'X-Console-Client': CMD.client },
    body: method === 'POST' ? JSON.stringify(body || {}) : undefined, signal: AbortSignal.timeout(timeoutMs),
  });
  const data = await r.json().catch(() => ({}));
  if (!r.ok) throw new Error(data.detail || data.error || `HTTP ${r.status}`);
  return data;
}
function cmdOp() { return S.v && S.v.armed ? 'disarm' : 'arm'; }
function renderCmd() {
  const st = CMD.st, op = cmdOp(), mine = !!(st && st.controller && st.controller.mine);
  const avail = !!(st && st.enabled && st.fc_enabled);
  const ctlBtn = $('btn-control'), armBtn = $('btn-arm');
  ctlBtn.disabled = !avail || (st.controller && !mine);
  ctlBtn.textContent = mine ? 'Release control' : 'Take control';
  ctlBtn.classList.toggle('mine', mine);
  armBtn.textContent = op === 'arm' ? 'Arm …' : 'Disarm …';
  armBtn.disabled = !avail || !mine;
  armBtn.classList.toggle('gated', !avail);
  const modes = avail && st.fc_modes;
  $('modebtns').hidden = !modes;
  for (const b of document.querySelectorAll('[data-mode]')) b.disabled = !modes || !mine || !(S.v && S.v.armed);
  const inHold = !!(st && st.px4_mode && st.px4_mode[0] === 4 && st.px4_mode[1] === 3);
  $('btn-continue').hidden = !(modes && st.fc_start && inHold && S.v && S.v.armed && S.v.landed === 'IN_AIR');
  $('btn-continue').disabled = !mine;
  const hadStart = CMD.hadStart; CMD.hadStart = !!(st && st.fc_start);
  if (hadStart !== CMD.hadStart) loadMissions();          // show or hide "Start mission …"
  let note;
  if (!st) note = 'Arm with RC or QGroundControl.';
  else if (!st.enabled) note = 'Console arming is off (commands.enabled). Arm with RC or QGC.';
  else if (!st.fc_command) note = 'fc-command is not running. Arm with RC or QGC.';
  else if (!st.fc_enabled) note = 'fc-command is not enabled. Arm with RC or QGC.';
  else if (st.controller && !mine) note = `${st.controller.who} has control; this page is view-only.`;
  else if (!mine) note = 'Take control to arm or disarm.';
  else note = st.last ? `Last: ${st.last.text || st.last.error || ''}` : 'You have control. RC kill switch stays the emergency stop.';
  if (CMD.msg && performance.now() - CMD.msg.t < 10000) return;   // a Hold / Return / Land result stays a while
  $('cmd-note').textContent = note; $('cmd-note').title = note; $('cmd-note').className = 'note m0';
}
async function pollCmd() {
  try { CMD.st = await ctl('command/status', null, 'GET'); } catch { CMD.st = null; }
  const pm = CMD.st && CMD.st.px4_mission, was = S.px4Mission;
  S.px4Mission = pm || null;
  if ((pm && pm.digest) !== (was && was.digest)) loadMissions();
  renderCmd();
}
setInterval(pollCmd, 2000); pollCmd();
$('btn-control').onclick = async () => {
  const mine = CMD.st && CMD.st.controller && CMD.st.controller.mine;
  try { const r = await ctl(mine ? 'control/release' : 'control/take'); if (r.ok === false) $('cmd-note').textContent = r.error; } catch (e) { $('cmd-note').textContent = e.message; }
  if (mine) closeCmd();
  pollCmd();
};
function closeCmd() {
  clearTimeout(CMD.timer); cancelAnimationFrame(CMD.raf); CMD.prep = null;
  $('cmd-panel').hidden = true; $('cmd-hold-fill').style.width = '0';
}
function showChecks(p) {
  const ul = $('cmd-checks'); ul.textContent = '';
  for (const c of p.checks || []) {
    const li = document.createElement('li'); li.className = c.state;
    const b = document.createElement('b'); b.textContent = c.name; li.append(b, document.createTextNode(c.text)); ul.appendChild(li);
  }
}
const CMD_TITLE = { arm: 'Arm PX4', disarm: 'Disarm PX4', upload: 'Upload the next flight\u2019s mission to PX4',
  hold: 'Hold: stop and hover here', return: 'Return: fly home and land', land: 'Land here',
  start: 'Start the next flight\u2019s mission (arms if needed; the drone takes off)', continue: 'Continue the mission from Hold' };
const CMD_VERB = { arm: 'arm', disarm: 'disarm', upload: 'upload', hold: 'hold', return: 'return', land: 'land',
  start: 'start', continue: 'continue' };
$('btn-continue').onclick = () => openCmd('continue');
$('cmd-pilot').onchange = () => { if (CMD.op === 'start') openCmd('start', true); };   // the tick is part of the checks
// Hold / Return / Land (ADR 0004): no panel. Pressing the button runs the server's checks at once; when they
// pass, holding it for hold_s (0.5 s, filling the button) sends the command with that single-use token.
// Letting go earlier sends nothing. A failed check or PX4's answer shows in the note under the row.
function modeNote(text, cls = '') {
  CMD.msg = { t: performance.now() };
  $('cmd-note').textContent = text; $('cmd-note').title = text; $('cmd-note').className = `note m0 ${cls}`;
}
const PH = { btn: null, raf: null, gen: 0 };
function pressStop() {
  if (!PH.btn) return;
  cancelAnimationFrame(PH.raf); PH.btn.style.setProperty('--f', '0%'); PH.btn = null; PH.gen += 1;
}
async function pressStart(ev, b) {
  if (b.disabled || PH.btn) return;
  ev.preventDefault();
  closeCmd();                                     // one command at a time: an open Arm / mission panel closes
  const op = b.dataset.mode, gen = ++PH.gen;
  PH.btn = b;
  modeNote(`Checking ${op} …`);
  let p;
  try { p = await ctl(`command/${op}/prepare`, {}); } catch (e) { if (gen === PH.gen) { modeNote(e.message, 'bad'); pressStop(); } return; }
  if (gen !== PH.gen) return;                     // let go while checking: nothing is sent
  if (!p.ok) {
    const bad = (p.checks || []).filter((c) => c.state === 'fail').map((c) => `${c.name}: ${c.text}`);
    modeNote(`${CMD_TITLE[op]}: not possible now. ${bad.join('; ')}`, 'bad'); pressStop(); return;
  }
  modeNote(`Keep holding to ${op} …`);
  const t0 = performance.now(), ms = p.hold_s * 1000;
  const step = () => {
    if (gen !== PH.gen) return;
    const f = Math.min(1, (performance.now() - t0) / ms);
    b.style.setProperty('--f', `${f * 100}%`);
    if (f < 1) { PH.raf = requestAnimationFrame(step); return; }
    pressStop();
    pressSend(op, p);
  };
  PH.raf = requestAnimationFrame(step);
}
async function pressSend(op, p) {
  modeNote(`Sending ${op} … (waiting for PX4)`);
  try {
    const r = await ctl(`command/${op}/send`, { token: p.token }, 'POST', 20000);
    modeNote(r.ok ? r.text : (r.error || r.text || 'not done'), r.ok ? 'good' : 'bad');
  } catch (e) { modeNote(e.message, 'bad'); }
  await pollCmd();
}
document.querySelectorAll('[data-mode]').forEach((b) => {
  b.addEventListener('pointerdown', (ev) => pressStart(ev, b));
  ['pointerup', 'pointerleave', 'pointercancel'].forEach((e) => b.addEventListener(e, () => { if (PH.btn === b) { pressStop(); modeNote('Let go early: nothing sent.'); } }));
  b.addEventListener('keydown', (e) => { if ((e.key === ' ' || e.key === 'Enter') && !e.repeat) pressStart(e, b); });
  b.addEventListener('keyup', (e) => { if ((e.key === ' ' || e.key === 'Enter') && PH.btn === b) { pressStop(); modeNote('Let go early: nothing sent.'); } });
  b.addEventListener('click', (e) => e.preventDefault());
});
$('btn-arm').onclick = () => openCmd(cmdOp());
async function openCmd(op, keepTick = false) {
  closeCmd();
  CMD.op = op;
  if (!keepTick) $('cmd-pilot').checked = false;
  $('cmd-pilot-row').hidden = op !== 'start';
  $('cmd-panel').hidden = false; $('cmd-title').textContent = CMD_TITLE[op];
  if (!(CMD.st && CMD.st.controller && CMD.st.controller.mine)) {
    $('cmd-checks').textContent = ''; $('cmd-hold').disabled = true;
    $('cmd-result').textContent = 'Take control first (top bar).'; $('cmd-result').className = 'note m0 bad'; return;
  }
  $('cmd-result').textContent = 'Checking …'; $('cmd-result').className = 'note m0'; $('cmd-hold').disabled = true;
  try {
    const p = await ctl(`command/${op}/prepare`, { pilot_ready: op === 'start' && $('cmd-pilot').checked });
    showChecks(p);
    if (!p.ok) { $('cmd-result').textContent = 'Not possible now: fix the ✗ items and check again.'; $('cmd-result').className = 'note m0 bad'; return; }
    CMD.prep = { ...p, at: performance.now() };
    $('cmd-hold').disabled = false;
    $('cmd-hold').textContent = `Hold ${p.hold_s} s to ${CMD_VERB[op]}`;
    $('cmd-result').textContent = op === 'upload'
      ? `Checks valid for ${p.valid_s} s. The mission replaces PX4's; it flies only when it is started.`
      : op === 'start'
        ? `Checks valid for ${p.valid_s} s. Area clear? The drone TAKES OFF. The pilot's switches win at any time.`
      : op === 'continue'
        ? `Checks valid for ${p.valid_s} s. The mission goes on from where it stopped; the pilot's switches win.`
      : ['hold', 'return', 'land'].includes(op)
        ? `Checks valid for ${p.valid_s} s. The pilot's mode switch still wins.`
        : `Checks valid for ${p.valid_s} s. Props off or the area clear? RC in hand?`;
    CMD.timer = setTimeout(() => { if (CMD.prep) { $('cmd-hold').disabled = true; $('cmd-result').textContent = 'Checks expired: press the button again.'; CMD.prep = null; } }, (p.valid_s - 0.5) * 1000);
  } catch (e) { $('cmd-result').textContent = e.message; $('cmd-result').className = 'note m0 bad'; }
}
$('cmd-cancel').onclick = closeCmd;
function holdStart(ev) {
  if (!CMD.prep || $('cmd-hold').disabled) return;
  ev.preventDefault();
  const p = CMD.prep, t0 = performance.now(), ms = p.hold_s * 1000;
  const step = () => {
    const f = Math.min(1, (performance.now() - t0) / ms);
    $('cmd-hold-fill').style.width = `${f * 100}%`;
    if (f < 1) { CMD.raf = requestAnimationFrame(step); return; }
    holdDone(p);
  };
  CMD.holding = true; CMD.raf = requestAnimationFrame(step);
}
function holdStop() {
  if (!CMD.holding) return;
  CMD.holding = false; cancelAnimationFrame(CMD.raf); $('cmd-hold-fill').style.width = '0';
}
async function holdDone(p) {
  CMD.holding = false; CMD.prep = null; clearTimeout(CMD.timer);
  $('cmd-hold').disabled = true; $('cmd-result').textContent = `Sending ${p.op} … (waiting for PX4)`;
  try {
    const r = await ctl(`command/${p.op}/send`, { token: p.token, pilot_ready: p.op === 'start' && $('cmd-pilot').checked },
      'POST', { upload: 100000, start: 70000, continue: 50000 }[p.op] || 20000);
    $('cmd-result').textContent = r.ok ? r.text : (r.error || r.text || 'not done');
    $('cmd-result').className = `note m0 ${r.ok ? 'good' : 'bad'}`;
  } catch (e) { $('cmd-result').textContent = e.message; $('cmd-result').className = 'note m0 bad'; }
  $('cmd-hold-fill').style.width = '0'; await pollCmd();
  if (p.op === 'upload') loadMissions();
}
$('cmd-hold').addEventListener('pointerdown', holdStart);
['pointerup', 'pointerleave', 'pointercancel'].forEach((e) => $('cmd-hold').addEventListener(e, holdStop));
$('cmd-hold').addEventListener('keydown', (e) => { if ((e.key === ' ' || e.key === 'Enter') && !e.repeat) holdStart(e); });
$('cmd-hold').addEventListener('keyup', (e) => { if (e.key === ' ' || e.key === 'Enter') holdStop(); });

// drone computer: restart / power off (refused by the server while recording or armed)
document.querySelectorAll('[data-power]').forEach((b) => b.addEventListener('click', async () => {
  const off = b.dataset.power === 'poweroff';
  document.getElementById('power').open = false;
  if (!confirm(off ? 'Power off the drone computer? Console, recorder, guard and live map stop; it stays off until its power is cycled. PX4 is not affected.'
                   : 'Restart the drone computer? Console, recorder, guard and live map stop and come back in about a minute. PX4 is not affected.')) return;
  try {
    const r = await fetch('/api/system/power', { method: 'POST', headers: { 'Content-Type': 'application/json' },
                                                body: JSON.stringify({ action: b.dataset.power }) });
    const e = await r.json().catch(() => ({}));
    alert(r.ok ? (off ? 'Powering off.' : 'Restarting: reload this page in about a minute.')
               : `Not done: ${e.detail || r.status}`);
  } catch (e) { alert('No answer from the drone'); }
}));
