// Live map panel (live_map ADR 0002): a small WebGL view of the drone's 3D map, no libraries.
// The drone writes /run/live-map/view.bin once a second (points around the drone, int16 cm from an
// origin); the console serves it at /api/live_map/view. The page only looks: it fetches the view
// while the panel is on screen and the live map runs, and draws it. Drag to turn, wheel to zoom,
// double-click to reset; Top looks straight down with the drone's heading up.
'use strict';
(function () {
  const $ = (id) => document.getElementById(id);
  const canvas = $('lm-canvas');
  if (!canvas) return;
  const gl = canvas.getContext('webgl', { antialias: true, alpha: false });
  const V = { meta: null, n: 0, etag: null, status: null, visible: true, busy: false, mode: '3d', live: false,
              yaw: -Math.PI / 2 - 0.6, pitch: 0.75, dist: 28, userTurned: false, userZoomed: false, fit: 28 };

  // ---- shaders ------------------------------------------------------------------------------------
  const PTS_VS = `attribute vec3 q; uniform mat4 mvp; uniform vec2 zr; uniform float px; varying float h;
    void main(){ vec3 p = q * 0.01; gl_Position = mvp * vec4(p, 1.0);
      h = clamp((p.z - zr.x) / max(zr.y - zr.x, 0.1), 0.0, 1.0);
      gl_PointSize = clamp(px / gl_Position.w, 1.5, 7.0); }`;
  const PTS_FS = `precision mediump float; varying float h;
    void main(){ vec3 c = h < 0.33 ? mix(vec3(.17,.48,.71), vec3(.17,.68,.38), h * 3.0)
                       : h < 0.66 ? mix(vec3(.17,.68,.38), vec3(.99,.75,.2), (h - .33) * 3.0)
                       : mix(vec3(.99,.75,.2), vec3(.84,.1,.11), (h - .66) * 3.0);
      gl_FragColor = vec4(c, 1.0); }`;
  const LINE_VS = `attribute vec3 p; uniform mat4 mvp; void main(){ gl_Position = mvp * vec4(p, 1.0); }`;
  const LINE_FS = `precision mediump float; uniform vec4 col; void main(){ gl_FragColor = col; }`;

  function program(vs, fs) {
    const mk = (type, src) => { const s = gl.createShader(type); gl.shaderSource(s, src); gl.compileShader(s);
      if (!gl.getShaderParameter(s, gl.COMPILE_STATUS)) throw new Error(gl.getShaderInfoLog(s)); return s; };
    const p = gl.createProgram();
    gl.attachShader(p, mk(gl.VERTEX_SHADER, vs)); gl.attachShader(p, mk(gl.FRAGMENT_SHADER, fs)); gl.linkProgram(p);
    return p;
  }
  let P, L, ptsBuf, lineBuf;
  if (gl) {
    P = program(PTS_VS, PTS_FS); L = program(LINE_VS, LINE_FS);
    ptsBuf = gl.createBuffer(); lineBuf = gl.createBuffer();
  }

  // ---- matrices (column-major) ----------------------------------------------------------------------
  function persp(fovy, aspect, near, far) {
    const f = 1 / Math.tan(fovy / 2), nf = 1 / (near - far);
    return [f / aspect, 0, 0, 0, 0, f, 0, 0, 0, 0, (far + near) * nf, -1, 0, 0, 2 * far * near * nf, 0];
  }
  function lookAt(e, c, up) {
    let z = [e[0] - c[0], e[1] - c[1], e[2] - c[2]]; const zl = Math.hypot(...z); z = z.map((v) => v / zl);
    let x = [up[1] * z[2] - up[2] * z[1], up[2] * z[0] - up[0] * z[2], up[0] * z[1] - up[1] * z[0]];
    const xl = Math.hypot(...x) || 1; x = x.map((v) => v / xl);
    const y = [z[1] * x[2] - z[2] * x[1], z[2] * x[0] - z[0] * x[2], z[0] * x[1] - z[1] * x[0]];
    const d = (a) => a[0] * e[0] + a[1] * e[1] + a[2] * e[2];
    return [x[0], y[0], z[0], 0, x[1], y[1], z[1], 0, x[2], y[2], z[2], 0, -d(x), -d(y), -d(z), 1];
  }
  function mul(a, b) {
    const o = new Array(16).fill(0);
    for (let i = 0; i < 4; i++) for (let j = 0; j < 4; j++) for (let k = 0; k < 4; k++) o[j * 4 + i] += a[k * 4 + i] * b[j * 4 + k];
    return o;
  }

  // ---- data ------------------------------------------------------------------------------------------
  function parse(buf) {
    const dv = new DataView(buf);
    if (dv.getUint32(0, false) !== 0x4c4d5631) throw new Error('not a live map view');   // "LMV1"
    const n = dv.getUint32(4, true);
    const meta = JSON.parse(new TextDecoder().decode(new Uint8Array(buf, 8, n)));
    const off = 8 + n;
    const q = new Int16Array(buf.slice(off, off + meta.n * 6));
    return { meta, q };
  }

  // camera distance that shows the map around the drone: 90 % of the points within view
  function fitDistance(q, meta) {
    if (!q.length || !meta.pose) return 28;
    const o = meta.origin, dx = meta.pose.x - o[0], dy = meta.pose.y - o[1], ds = [];
    const step = Math.max(1, Math.floor(q.length / 3 / 4000));
    for (let i = 0; i < q.length; i += 3 * step) ds.push(Math.hypot(q[i] * 0.01 - dx, q[i + 1] * 0.01 - dy));
    ds.sort((a, b) => a - b);
    return Math.max(6, Math.min(80, ds[Math.floor(ds.length * 0.9)] * 1.8));
  }

  function heightRange(q) {
    if (!q.length) return [0, 1];
    const zs = []; const step = Math.max(1, Math.floor(q.length / 3 / 4000));
    for (let i = 2; i < q.length; i += 3 * step) zs.push(q[i] * 0.01);
    zs.sort((a, b) => a - b);
    const lo = zs[Math.floor(zs.length * 0.03)];
    return [lo, Math.max(zs[Math.floor(zs.length * 0.97)], lo + 4)];   // at least 4 m: flat ground stays one colour
  }

  async function fetchView() {
    if (V.busy || !V.live || !V.visible || document.hidden || !V.status) return;
    V.busy = true;
    try {
      const r = await fetch('/api/live_map/view', { cache: 'no-store', headers: V.etag ? { 'If-None-Match': V.etag } : {} });
      if (r.status === 200) {
        V.etag = r.headers.get('ETag');
        const { meta, q } = parse(await r.arrayBuffer());
        V.meta = meta; V.n = meta.n; V.zr = heightRange(q); V.fit = fitDistance(q, meta);
        if (!V.userZoomed) V.dist = V.fit;
        odometry(meta);
        if (gl) { gl.bindBuffer(gl.ARRAY_BUFFER, ptsBuf); gl.bufferData(gl.ARRAY_BUFFER, q, gl.DYNAMIC_DRAW); }
        draw();
      } else if (r.status === 204) { V.meta = null; V.n = 0; draw(); }
    } catch (e) { /* the next status update tries again */ }
    V.busy = false;
  }

  // ---- drawing ---------------------------------------------------------------------------------------
  function resize() {
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const w = Math.round(canvas.clientWidth * dpr), h = Math.round(canvas.clientHeight * dpr);
    if (canvas.width !== w || canvas.height !== h) { canvas.width = w; canvas.height = h; }
  }

  function lines(mvp, verts, color, mode) {
    if (!verts.length) return;
    gl.useProgram(L);
    gl.bindBuffer(gl.ARRAY_BUFFER, lineBuf);
    gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(verts), gl.STREAM_DRAW);
    const a = gl.getAttribLocation(L, 'p'); gl.enableVertexAttribArray(a);
    gl.vertexAttribPointer(a, 3, gl.FLOAT, false, 0, 0);
    gl.uniformMatrix4fv(gl.getUniformLocation(L, 'mvp'), false, mvp);
    gl.uniform4fv(gl.getUniformLocation(L, 'col'), color);
    gl.drawArrays(mode, 0, verts.length / 3);
  }

  function circle(c, r, z, n = 32) {
    const v = [];
    for (let i = 0; i <= n; i++) { const a = (i / n) * 2 * Math.PI; v.push(c[0] + r * Math.cos(a), c[1] + r * Math.sin(a), z); }
    return v;
  }

  function draw() {
    if (!gl) return;
    resize();
    gl.viewport(0, 0, canvas.width, canvas.height);
    gl.clearColor(0.043, 0.051, 0.071, 1); gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
    const m = V.meta;
    if (!m || !m.pose) return;
    gl.enable(gl.DEPTH_TEST);
    const o = m.origin, rel = (x, y, z) => [x - o[0], y - o[1], z - o[2]];
    const d = rel(m.pose.x, m.pose.y, m.pose.z), hd = (m.pose.yaw_deg || 0) * Math.PI / 180;
    const top = V.mode === 'top';
    const yaw = top ? hd - Math.PI : (V.userTurned ? V.yaw : hd - Math.PI), pitch = top ? 1.5697 : V.pitch;
    const eye = [d[0] + V.dist * Math.cos(pitch) * Math.cos(yaw), d[1] + V.dist * Math.cos(pitch) * Math.sin(yaw),
                 d[2] + V.dist * Math.sin(pitch)];
    const up = top ? [Math.cos(hd), Math.sin(hd), 0] : [0, 0, 1];
    const mvp = mul(persp(0.9, canvas.width / Math.max(1, canvas.height), 0.2, 400), lookAt(eye, d, up));
    // points
    if (V.n) {
      gl.useProgram(P);
      gl.bindBuffer(gl.ARRAY_BUFFER, ptsBuf);
      const a = gl.getAttribLocation(P, 'q'); gl.enableVertexAttribArray(a);
      gl.vertexAttribPointer(a, 3, gl.SHORT, false, 0, 0);
      gl.uniformMatrix4fv(gl.getUniformLocation(P, 'mvp'), false, mvp);
      gl.uniform2fv(gl.getUniformLocation(P, 'zr'), V.zr);
      gl.uniform1f(gl.getUniformLocation(P, 'px'), canvas.height * 0.06);
      gl.drawArrays(gl.POINTS, 0, V.n);
    }
    // path flown, home, landing spots
    const trail = []; for (const p of m.trail || []) trail.push(...rel(p[0], p[1], p[2]));
    lines(mvp, trail, [0.98, 0.75, 0.14, 1], gl.LINE_STRIP);
    // odometry frame at its origin (where odometry started): x red, y green, z blue, 1 m
    const h0 = rel(0, 0, 0);
    lines(mvp, [...h0, h0[0] + 1, h0[1], h0[2]], [0.94, 0.27, 0.27, 1], gl.LINES);
    lines(mvp, [...h0, h0[0], h0[1] + 1, h0[2]], [0.13, 0.77, 0.37, 1], gl.LINES);
    lines(mvp, [...h0, h0[0], h0[1], h0[2] + 1], [0.23, 0.51, 0.96, 1], gl.LINES);
    // the path's height: thin drops from every 10th odometry sample to the origin's level
    const drops = [], tr = m.trail || [];
    for (let i = 0; i < tr.length; i += 10) { const p = rel(tr[i][0], tr[i][1], tr[i][2]); drops.push(...p, p[0], p[1], h0[2]); }
    lines(mvp, drops, [0.98, 0.75, 0.14, 0.35], gl.LINES);
    (m.sites || []).forEach((s, i) => {
      const c = rel(s.x, s.y, s.z);
      lines(mvp, circle(c, 1.0, c[2] + 0.05), i === 0 ? [0.13, 0.9, 0.4, 1] : [0.13, 0.6, 0.3, 1], gl.LINE_STRIP);
    });
    // the drone: an arrow along its heading, and a line down to the surface below
    gl.disable(gl.DEPTH_TEST);
    const f = [Math.cos(hd), Math.sin(hd)], l = [-f[1], f[0]], s = 0.6;
    const tip = [d[0] + f[0] * s * 1.6, d[1] + f[1] * s * 1.6, d[2]];
    const bl = [d[0] - f[0] * s + l[0] * s, d[1] - f[1] * s + l[1] * s, d[2]];
    const br = [d[0] - f[0] * s - l[0] * s, d[1] - f[1] * s - l[1] * s, d[2]];
    lines(mvp, [...tip, ...bl, ...d, ...br, ...tip], [1, 1, 1, 1], gl.LINE_STRIP);
    const hz = m.hazards || {};
    if (hz.down_m != null) lines(mvp, [...d, d[0], d[1], d[2] - hz.down_m], [1, 1, 1, 0.6], gl.LINES);
    odometry(m);
  }

  // odometry readout: position in the odometry frame, heading, speed over the last second of path
  function odometry(m) {
    const p = m.pose, el = $('lm-odo');
    if (!p) { el.textContent = ''; return; }
    const tr = m.trail || [];
    let sp = '';
    if (tr.length > 1 && tr[0].length > 3) {
      const a = tr[Math.max(0, tr.length - 11)], b = tr[tr.length - 1], dt = b[3] - a[3];
      if (dt > 0.2) sp = `  ${(Math.hypot(b[0] - a[0], b[1] - a[1], b[2] - a[2]) / dt).toFixed(1)} m/s`;
    }
    const st = V.status || {};
    el.textContent = `odometry ${st.tracking || ''}${st.vo_hz ? ` ${Math.round(st.vo_hz)} Hz` : ''}\n`
      + `x ${p.x.toFixed(2)}  y ${p.y.toFixed(2)}  z ${p.z.toFixed(2)} m\n`
      + `heading ${((p.yaw_deg || 0) % 360).toFixed(0)}°  path ${pathLen(tr).toFixed(1)} m${sp}`;
  }
  function pathLen(tr) {
    let s = 0;
    for (let i = 1; i < tr.length; i++) s += Math.hypot(tr[i][0] - tr[i - 1][0], tr[i][1] - tr[i - 1][1], tr[i][2] - tr[i - 1][2]);
    return s;
  }

  // ---- interaction -----------------------------------------------------------------------------------
  let drag = null;
  canvas.addEventListener('pointerdown', (e) => { drag = { x: e.clientX, y: e.clientY }; canvas.setPointerCapture(e.pointerId); });
  canvas.addEventListener('pointermove', (e) => {
    if (!drag || V.mode === 'top') return;
    if (!V.userTurned && V.meta && V.meta.pose) V.yaw = (V.meta.pose.yaw_deg || 0) * Math.PI / 180 - Math.PI;
    V.userTurned = true;
    V.yaw -= (e.clientX - drag.x) * 0.008;
    V.pitch = Math.max(0.05, Math.min(1.55, V.pitch + (e.clientY - drag.y) * 0.006));
    drag = { x: e.clientX, y: e.clientY }; draw();
  });
  canvas.addEventListener('pointerup', () => { drag = null; });
  canvas.addEventListener('wheel', (e) => { e.preventDefault(); V.userZoomed = true; V.dist = Math.max(3, Math.min(120, V.dist * Math.exp(e.deltaY * 0.001))); draw(); },
                          { passive: false });
  canvas.addEventListener('dblclick', () => { V.userTurned = false; V.userZoomed = false; V.pitch = 0.75; V.dist = V.fit; draw(); });
  document.querySelectorAll('[data-lmview]').forEach((b) => b.addEventListener('click', () => {
    V.mode = b.dataset.lmview;
    document.querySelectorAll('[data-lmview]').forEach((x) => x.classList.toggle('on', x === b));
    draw();
  }));
  $('lm-pause').addEventListener('click', async () => {
    const paused = V.service === 'inactive' || V.service === 'failed';
    if (!paused && !confirm('Pause the live map? No 3D map, hazards or landing spots until you resume; resuming starts a fresh map.')) return;
    try {
      const r = await fetch('/api/live_map/pause', { method: 'POST', headers: { 'Content-Type': 'application/json' },
                                                    body: JSON.stringify({ paused: !paused }) });
      if (!r.ok) { const e = await r.json().catch(() => ({})); alert(`Live map not ${paused ? 'resumed' : 'paused'}: ${e.detail || r.status}`); }
    } catch (e) { alert('No answer from the drone'); }
  });
  $('lm-reset').addEventListener('click', async () => {
    if (!confirm('Reset the live map? The map is cleared and odometry starts again at 0 here. The saved map stays on disk.')) return;
    try {
      const r = await fetch('/api/live_map/reset', { method: 'POST' });
      if (!r.ok) { const e = await r.json().catch(() => ({})); alert(`Map not reset: ${e.detail || r.status}`); return; }
      V.meta = null; V.n = 0; V.etag = null; V.userTurned = false; V.userZoomed = false; draw(); $('lm-odo').textContent = '';
    } catch (e) { alert('Map not reset: no answer from the drone'); }
  });
  $('lm-full').addEventListener('click', () => {
    const w = $('lm-wrap'); if (document.fullscreenElement) document.exitFullscreen(); else if (w.requestFullscreen) w.requestFullscreen();
  });
  if ('IntersectionObserver' in window) {
    new IntersectionObserver((es) => { V.visible = es[0].isIntersecting; if (V.visible) fetchView(); }).observe(canvas);
  }
  if ('ResizeObserver' in window) new ResizeObserver(() => draw()).observe(canvas);

  // ---- cards -----------------------------------------------------------------------------------------
  const NAMES = { front: 'front', front_left: 'front-left', left: 'left', back_left: 'back-left', back: 'back',
                  back_right: 'back-right', right: 'right', front_right: 'front-right' };
  const SENSOR_NAMES = { camera: 'front', camera_down: 'down', camera_rear: 'rear', lidar: 'lidar' };   // live_map.yaml names
  function setVal(id, text, cls = '') {
    const el = $(id); el.textContent = text;
    el.className = `val ${el.classList.contains('num') ? 'num ' : ''}small ${cls}`;
  }
  function cards(lm) {
    if (!lm) {
      for (const id of ['lm-near', 'lm-down', 'lm-sites', 'lm-prod', 'lm-sens']) setVal(id, '--');
      setVal('lm-track', 'not running');
      return;
    }
    setVal('lm-track', lm.tracking === 'tracking' ? `tracking · ${Math.round(lm.vo_hz || 0)} Hz` : (lm.tracking || '?'),
           lm.tracking === 'tracking' ? (lm.ok ? 'good' : 'warnv') : 'bad');
    let near = '--', ncls = '';
    if (lm.nearest_m != null) {
      const secs = Object.entries(lm.sectors || {}).filter(([, v]) => v != null).sort((a, b) => a[1] - b[1]);
      near = `${lm.nearest_m.toFixed(1)} m${secs.length ? ' ' + NAMES[secs[0][0]] : ''}`;
      ncls = lm.nearest_m < 2 ? 'bad' : lm.nearest_m < 5 ? 'warnv' : '';
    }
    setVal('lm-near', near, ncls);
    setVal('lm-down', lm.down_m != null ? `${lm.down_m.toFixed(1)} m` : '--');
    const s = lm.sites || [];
    setVal('lm-sites', s.length ? `${s.length} · best ${s[0].dist_m} m` : 'none found', s.length ? 'good' : '');
    const p = lm.product;
    setVal('lm-prod', !p ? 'off' : p.writing ? `writing · ${p.blocks_written || 0} blocks`
           : p.waiting ? 'starts when the drone moves' : `stopped: ${p.stopped || '?'}`,
           !p ? '' : p.writing ? 'good' : p.waiting ? '' : 'bad');
    $('lm-prod').title = p ? p.dir : '';
    // sensors (state.json): name -> {type, hz, age_s}; quiet for 2 s or no rate = down
    const sens = Object.entries(lm.sensors || {});
    const label = (n, t) => SENSOR_NAMES[n] || (t === 'lidar' ? 'lidar' : n.replace(/_/g, ' '));
    const down = sens.filter(([, v]) => !v || !v.hz || (v.age_s != null && v.age_s > 2));
    setVal('lm-sens', sens.length ? sens.map(([n, v]) => `${label(n, v && v.type)} ${v && v.hz ? Math.round(v.hz) : 0}`).join(' · ') + ' Hz' : '--',
           !sens.length ? '' : down.length ? 'bad' : 'good');
    $('lm-sens').title = sens.map(([n, v]) => `${n} (${(v && v.type) || '?'}): ${v && v.hz ? v.hz.toFixed(1) : 0} Hz`
      + (v && v.age_s != null ? `, last ${v.age_s.toFixed(1)} s ago` : '')).join('\n')
      + (down.length ? `\nnot delivering: ${down.map(([n]) => n).join(', ')}` : '');
  }

  // Called by app.js with each status update (about once a second).
  window.LiveMapPanel = {
    live(on) {                     // Live Preview switch (app.js): off = no fetching, no drawing
      V.live = !!on;
      if (V.live) { V.etag = null; fetchView(); } else { V.meta = null; V.n = 0; draw(); $('lm-odo').textContent = ''; }
      this.status(V.status);
    },
    service(state) {               // systemd's state of live-map.service (app.js, with each status)
      V.service = state || null;
      const paused = state === 'inactive' || state === 'failed';
      const b = $('lm-pause');
      b.innerHTML = paused ? '&#x25B6;' : '&#x23F8;';
      b.setAttribute('aria-label', paused ? 'Resume the live map' : 'Pause the live map');
      b.classList.toggle('on', paused);
      $('lm-reset').disabled = paused;
    },
    status(lm) {
      V.status = lm || null;
      cards(V.status);
      const over = $('lm-over');
      if (!gl) { over.textContent = 'This browser has no WebGL: the 3D map cannot be shown.'; over.hidden = false; return; }
      let msg = '';
      if (!V.live) msg = lm ? 'Live Preview off: the live map keeps mapping; press Live Preview to see it' : 'Live map not running (live-map.service)';
      else if (!lm) msg = V.service === 'inactive' ? 'Live map paused: press ▶ to resume (a fresh map)'
                          : V.service === 'activating' || V.service === 'active' ? 'Live map starting …'
                          : V.service === 'failed' ? 'Live map failed (crashed and not restarting): see journalctl -u live-map; ▶ starts it again'
                          : 'Live map not running (live-map.service)';
      else if (!lm.keeper) msg = 'Map keeper not running';
      else if (!lm.pose) msg = 'Waiting for a position from visual odometry …';
      over.textContent = msg; over.hidden = !msg;
      $('lm-hz').textContent = lm ? `${(lm.points || 0).toLocaleString()} pts · map ${Math.round(lm.map_hz || 0)} Hz` : '';
      $('lm-wrap').title = lm && lm.problems && lm.problems.length ? lm.problems.join('\n') : '';
      if (lm && lm.keeper && V.live) fetchView(); else { V.meta = null; draw(); $('lm-odo').textContent = ''; }
    },
  };
})();
