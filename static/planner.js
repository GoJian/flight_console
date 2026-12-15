// Map and mission planner: ported from mission_simulator web/public/js/mission.js (Leaflet, the same
// tiles, clicking, dragging, inserting on the route, right-click delete, the waypoint list), plus
// what the drone has: its real position, the flown track and the next flight's simulated track.
// Markers use CSS classes, not inline styles (the console's Content-Security-Policy forbids them).
// Uses app.js's globals at call time: S, $, esc, cmd, toast, loadMissions.
/* global L */
const Planner = (() => {
  let map = null;
  let waypoints = [];       // [{ lat, lon, alt, holdTimeS? }] - alt: metres above take-off; WP1 = take-off
  let markers = [];
  let polyline = null, homeMarker = null, droneMarker = null, flownLine = null, simLine = null;
  let followDrone = false, followPanUntil = 0;
  let source = null;        // {kind:'generated', params, home} when the plan came from the generator
  let baseId = null;        // the saved mission the plan was loaded from
  let dirty = false;        // edited since loaded or saved
  let tileErrors = 0;
  // Tiles stop at zoom 19 (OpenStreetMap; Esri imagery in most places). Past that Leaflet enlarges
  // the zoom-19 tiles (blurrier), while waypoints, the drone and tracks stay sharp.
  const TILE_ZOOM = 19, MAX_MAP_ZOOM = 22, FIRST_WAYPOINT_HEIGHT = 10, LEGAL_MAX_M = 120, FOLLOW_EDGE_MARGIN = 0.25, FOLLOW_PAN_S = 0.5;
  const R = 6371008.8;
  const FLOWN = '#fb923c', SIM = '#a78bfa';

  function init() {
    map = L.map('map', { maxZoom: MAX_MAP_ZOOM, keyboard: false });
    const det = $('wp-details');                  // the waypoint list: closed unless opened last time
    try { det.open = localStorage.getItem('wpListOpen') === '1'; } catch (e) { /* private mode */ }
    det.addEventListener('toggle', () => { try { localStorage.setItem('wpListOpen', det.open ? '1' : '0'); } catch (e) { /* ignore */ } });
    const streets = L.tileLayer('https://{s}.tile.openstreetmap.org/{z}/{x}/{y}.png',
      { maxZoom: MAX_MAP_ZOOM, maxNativeZoom: TILE_ZOOM, attribution: '&copy; OpenStreetMap contributors' });
    const satellite = L.tileLayer('https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{z}/{y}/{x}',
      { maxZoom: MAX_MAP_ZOOM, maxNativeZoom: TILE_ZOOM, attribution: 'Imagery &copy; Esri, Maxar, Earthstar Geographics, GIS User Community' }).addTo(map);
    for (const layer of [streets, satellite]) {
      layer.on('tileerror', () => { if (++tileErrors === 4) note('No map tiles: this device has no internet. Waypoints and tracks still show.'); });
      layer.on('tileload', () => { if (tileErrors) { tileErrors = 0; note(''); } });
    }
    L.control.layers({ Satellite: satellite, Streets: streets }, {}, { position: 'topright' }).addTo(map);
    const DroneControl = L.Control.extend({
      options: { position: 'topright' },
      onAdd() {
        const div = L.DomUtil.create('div', 'leaflet-bar follow-control');
        div.innerHTML = '<a href="#" id="btn-follow-drone" title="Show the drone (its GPS position) and follow it">&#9678;</a>';
        L.DomEvent.disableClickPropagation(div);
        L.DomEvent.on(div.querySelector('a'), 'click', (e) => {
          e.preventDefault();
          const p = dronePos();
          if (!p || p.approx) { toast('No GPS position from PX4 yet (needs a fix).', 'warning'); return; }
          followDrone = !followDrone;
          e.target.classList.toggle('following', followDrone);
          if (followDrone) map.setView([p.lat, p.lon], Math.max(map.getZoom(), 18));
        });
        return div;
      },
    });
    map.addControl(new DroneControl());
    map.on('dragstart', () => {
      if (followDrone) { followDrone = false; const b = document.getElementById('btn-follow-drone'); if (b) b.classList.remove('following'); }
    });
    // Add at the end of the route; clicking the route line inserts instead (handled on the polyline).
    let popupClosedAt = 0;
    map.on('popupclose', () => { popupClosedAt = Date.now(); });
    map.on('click', (e) => {
      if (Date.now() - popupClosedAt < 300) return;
      const prev = waypoints[waypoints.length - 1];
      insertWaypoint(waypoints.length, { lat: e.latlng.lat, lon: e.latlng.lng, alt: prev ? prev.alt : FIRST_WAYPOINT_HEIGHT });
    });
    map.attributionControl.setPrefix('<a href="https://leafletjs.com" title="Leaflet">Leaflet</a>');

    $('btn-clear-wp').onclick = () => {
      if (waypoints.length && !confirm(`Delete all ${waypoints.length} waypoints from the map?`)) return;
      setWaypoints([]); edited();
    };
    $('plan-reset').onclick = () => { dirty = false; baseId = null; localStorage.removeItem('plan'); fromStatus(S.status && S.status.mission, true); };
    $('plan-speed').onchange = () => edited();
    $('plan-save').onclick = save;

    // an unsaved plan from before a reload, else the next flight's mission (fromStatus)
    try {
      const d = JSON.parse(localStorage.getItem('plan') || 'null');
      if (d && d.waypoints && d.waypoints.length) {
        waypoints = d.waypoints; source = d.source; baseId = d.baseId; dirty = true;
        if (d.speed) $('plan-speed').value = d.speed;
      }
    } catch (e) { /* none */ }
    map.setView(waypoints.length ? [waypoints[0].lat, waypoints[0].lon] : [29.506932, -95.017531], 17);
    renderAll();
  }

  function note(text) { const n = $('map-note'); n.textContent = text; n.hidden = !text; }

  // ---- the plan ---------------------------------------------------------------------------------
  function setWaypoints(list) { waypoints = list.map((w) => ({ ...w })); renderAll(); }
  function insertWaypoint(i, wp) { waypoints.splice(i, 0, { ...wp }); renderAll(); edited(); }
  function removeWaypoint(i) { waypoints.splice(i, 1); renderAll(); edited(); }
  function setWaypointHeight(i, alt) { waypoints[i].alt = alt; updateMarker(i); edited(); }
  function setWaypointHold(i, s) {
    const v = Math.min(3600, Math.max(0, Math.round(s * 10) / 10));
    if (v > 0) waypoints[i].holdTimeS = v; else delete waypoints[i].holdTimeS;
    edited();
  }
  function edited() {
    dirty = true;
    if (source) source.edited = true;
    localStorage.setItem('plan', JSON.stringify({ waypoints, source, baseId, speed: $('plan-speed').value }));
    status();
    drawOverlays();
  }
  function status() {
    $('plan-msg').textContent = dirty ? (waypoints.length < 2 ? 'Add at least two points (WP1 = take-off).' : 'Not saved: Simulate & use next')
      : baseId ? 'This is the next flight\'s mission.' : '';
    $('plan-reset').disabled = !dirty;
    $('plan-save').disabled = waypoints.length < 2;
  }

  function renderAll() {
    for (const m of markers) map.removeLayer(m);
    markers = waypoints.map((wp, i) => createMarker(i));
    updatePolyline();
    renderWaypointList();
    status();
  }
  function markerIcon(i) {
    const over = waypoints[i].alt > LEGAL_MAX_M;
    return L.divIcon({ className: 'wp-marker', iconSize: [28, 28], iconAnchor: [14, 14],
      html: `<div class="wp-pin${over ? ' over-limit' : ''}">${i + 1}<span class="wp-pin-alt">${Number(waypoints[i].alt.toFixed(1))} m</span></div>` });
  }
  function createMarker(i) {
    const marker = L.marker([waypoints[i].lat, waypoints[i].lon],
      { icon: markerIcon(i), draggable: true, title: `WP${i + 1} - drag to move, right-click to delete`, zIndexOffset: 100 }).addTo(map);
    marker.bindPopup(() => popupContent(markers.indexOf(marker)));
    marker.on('drag', (e) => {
      const idx = markers.indexOf(marker), p = e.target.getLatLng();
      waypoints[idx].lat = p.lat; waypoints[idx].lon = p.lng; updatePolyline();
    });
    marker.on('dragend', () => { renderWaypointList(); edited(); });
    marker.on('contextmenu', () => removeWaypoint(markers.indexOf(marker)));
    return marker;
  }
  function popupContent(i) {
    const wp = waypoints[i];
    const div = document.createElement('div');
    div.className = 'wp-popup';
    div.innerHTML = `<b>WP${i + 1}${i === 0 ? ' (take-off and landing)' : ''}</b>
      <div class="wp-popup-coords">${wp.lat.toFixed(6)}, ${wp.lon.toFixed(6)}</div>
      <label>Height <input type="number" min="1" step="1" value="${esc(wp.alt)}"> m</label>
      <button type="button" class="wp-popup-delete">Delete waypoint</button>`;
    const input = div.querySelector('input');
    input.addEventListener('change', () => {
      const v = parseFloat(input.value);
      if (Number.isFinite(v) && v > 0) { setWaypointHeight(i, v); renderWaypointList(); } else input.value = wp.alt;
    });
    div.querySelector('.wp-popup-delete').addEventListener('click', () => { map.closePopup(); removeWaypoint(i); });
    return div;
  }
  function updateMarker(i) { if (markers[i]) markers[i].setIcon(markerIcon(i)); }
  function updatePolyline() {
    const coords = waypoints.map((w) => [w.lat, w.lon]);
    if (coords.length > 1) {
      if (!polyline) {
        polyline = L.polyline(coords, { color: '#4a9eff', weight: 3, opacity: 0.85, dashArray: '8, 6', bubblingMouseEvents: false }).addTo(map);
        polyline.bindTooltip('Click to insert a waypoint here', { sticky: true });
        polyline.on('click', (e) => {
          L.DomEvent.stop(e);
          const seg = nearestSegment(e.latlng);
          insertWaypoint(seg + 1, { lat: e.latlng.lat, lon: e.latlng.lng, alt: waypoints[seg].alt });
        });
      } else polyline.setLatLngs(coords);
    } else if (polyline) { map.removeLayer(polyline); polyline = null; }
    $('wp-count').textContent = `${waypoints.length} waypoint${waypoints.length === 1 ? '' : 's'}`;
    $('wp-summary').textContent = `Waypoints (${waypoints.length})`;
    updateHomeMarker();
  }
  function nearestSegment(latlng) {
    const p = map.latLngToLayerPoint(latlng);
    let best = 0, bestD = Infinity;
    for (let i = 0; i < waypoints.length - 1; i++) {
      const a = map.latLngToLayerPoint([waypoints[i].lat, waypoints[i].lon]);
      const b = map.latLngToLayerPoint([waypoints[i + 1].lat, waypoints[i + 1].lon]);
      const d = L.LineUtil.pointToSegmentDistance(p, a, b);
      if (d < bestD) { bestD = d; best = i; }
    }
    return best;
  }
  function updateHomeMarker() {
    if (!waypoints.length) { if (homeMarker) { map.removeLayer(homeMarker); homeMarker = null; } return; }
    const wp = waypoints[0];
    const icon = L.divIcon({ className: 'home-marker', html: '<div class="home-pin">H</div>', iconSize: [26, 26], iconAnchor: [13, 13] });
    if (homeMarker) homeMarker.setLatLng([wp.lat, wp.lon]);
    else { homeMarker = L.marker([wp.lat, wp.lon], { icon, interactive: false, zIndexOffset: 50 }).addTo(map); homeMarker.bindTooltip('HOME (first waypoint)'); }
  }
  function renderWaypointList() {
    const c = $('waypoint-list');
    if (!waypoints.length) { c.innerHTML = '<div class="wp-empty">No waypoints yet. Click the map to add the first one (it becomes HOME / take-off), or generate a mission.</div>'; return; }
    c.innerHTML = '<div class="wp-row wp-head"><span>#</span><span>Position (lat, lon)</span><span>Height (m)</span><span title="Hover at the waypoint for this long before going on (empty: fly on)">Hold (s)</span><span></span></div>';
    waypoints.forEach((wp, i) => {
      const row = document.createElement('div');
      row.className = 'wp-row';
      row.innerHTML = `<span class="wp-seq">${i + 1}</span>
        <span class="wp-coords">${wp.lat.toFixed(6)}, ${wp.lon.toFixed(6)}</span>
        <span><input class="wp-alt-input${wp.alt > LEGAL_MAX_M ? ' over-limit' : ''}" type="number" min="1" step="1" value="${esc(wp.alt)}" aria-label="Height of waypoint ${i + 1} in metres"></span>
        <span><input class="wp-alt-input wp-hold-input" type="number" min="0" max="3600" step="0.5" value="${wp.holdTimeS > 0 ? esc(wp.holdTimeS) : ''}" placeholder="–" aria-label="Hold time at waypoint ${i + 1} in seconds"></span>
        <button class="wp-remove" title="Delete waypoint ${i + 1}" aria-label="Delete waypoint ${i + 1}">&times;</button>`;
      const input = row.querySelector('input');
      input.addEventListener('input', () => { const v = parseFloat(input.value); if (Number.isFinite(v) && v > 0) setWaypointHeight(i, v); });
      input.addEventListener('change', () => { input.value = waypoints[i].alt; input.classList.toggle('over-limit', waypoints[i].alt > LEGAL_MAX_M); });
      const hold = row.querySelector('.wp-hold-input');
      hold.addEventListener('input', () => { const v = parseFloat(hold.value); setWaypointHold(i, Number.isFinite(v) ? v : 0); });
      row.querySelector('.wp-remove').addEventListener('click', () => removeWaypoint(i));
      row.addEventListener('mouseenter', () => markers[i]?.getElement()?.classList.add('wp-hover'));
      row.addEventListener('mouseleave', () => markers[i]?.getElement()?.classList.remove('wp-hover'));
      c.appendChild(row);
    });
  }

  // ---- loading and saving ---------------------------------------------------------------------
  function fromStatus(m, force = false) {            // the next flight's mission, unless the plan is being edited
    if (dirty && !force) return;
    if (!m) { if (force) { setWaypoints([]); source = null; baseId = null; status(); } return; }
    if (m.id === baseId && !force) return;
    baseId = m.id; source = null; dirty = false;
    setWaypoints(m.waypoints || []);
    if (m.cruiseSpeed) $('plan-speed').value = m.cruiseSpeed;
    if (waypoints.length) map.fitBounds(L.latLngBounds(waypoints.map((w) => [w.lat, w.lon])).pad(0.25), { maxZoom: TILE_ZOOM + 1 });
    status(); drawOverlays();
  }
  function loadGenerated(g) {                         // from the generator: onto the map, to edit
    baseId = null; source = { ...g.source, edited: false };
    setWaypoints(g.waypoints);
    $('plan-speed').value = g.cruiseSpeed;
    map.fitBounds(L.latLngBounds(waypoints.map((w) => [w.lat, w.lon])).pad(0.25), { maxZoom: TILE_ZOOM + 1 });
    dirty = true; edited(); source.edited = false;
    localStorage.setItem('plan', JSON.stringify({ waypoints, source, baseId, speed: $('plan-speed').value }));
  }
  async function save() {
    if (waypoints.length < 2) return;
    $('plan-save').disabled = true; $('plan-msg').textContent = 'Saving and sending to the simulator …';
    try {
      const m = await cmd('missions/plan', { waypoints, cruiseSpeed: Number($('plan-speed').value), source, simulate: true });
      dirty = false; baseId = m.id; source = null; localStorage.removeItem('plan');
      $('plan-msg').textContent = m.sim && m.sim.run_id ? 'Saved; simulating. It is the next flight\'s mission.'
        : `Saved as the next flight; not simulated: ${m.sim && m.sim.error ? m.sim.error : 'no simulator'}`;
      loadMissions();
    } catch (e) { $('plan-msg').textContent = e.message; } finally { $('plan-save').disabled = waypoints.length < 2; }
  }

  // ---- the drone and its tracks ---------------------------------------------------------------
  // PX4's local frame (the flown track) is placed on the map through the drone's GPS (its local
  // origin from one position seen in both frames); without GPS, from the take-off point WP1.
  function origin() {
    const v = S.v || {};
    if (v.gps_fix >= 3 && v.lat && v.lon && v.n !== undefined && v.e !== undefined) {
      S.originLL = { lat: v.lat - (v.n / R) * 180 / Math.PI, lon: v.lon - (v.e / (R * Math.cos(v.lat * Math.PI / 180))) * 180 / Math.PI };
    }
    if (S.originLL) return { ...S.originLL, approx: false };
    const m = S.status && S.status.mission;
    const w = m && m.waypoints && m.waypoints[0];
    return w ? { lat: w.lat, lon: w.lon, approx: true, fromTrack: true } : null;
  }
  function toLL(o, n, e) {
    return [o.lat + (n / R) * 180 / Math.PI, o.lon + (e / (R * Math.cos(o.lat * Math.PI / 180))) * 180 / Math.PI];
  }
  function dronePos() {
    const v = S.v || {};
    if (v.gps_fix >= 3 && v.lat && v.lon) return { lat: v.lat, lon: v.lon, approx: false };
    const o = origin();
    if (!o || v.n === undefined) return null;
    const t = S.track && S.track.length ? S.track[0] : null;      // relative to where the track began
    if (o.fromTrack && !t) return { lat: o.lat, lon: o.lon, approx: true };
    const [lat, lon] = toLL(o, v.n - (o.fromTrack && t ? t[1] : 0), v.e - (o.fromTrack && t ? t[2] : 0));
    return { lat, lon, approx: true };
  }
  function drawOverlays() {
    if (!map) return;
    // simulated track of the next flight's mission (relative to its WP1), while the plan shows that mission
    const m = S.status && S.status.mission;
    const sim = !dirty && m && m.waypoints && m.waypoints.length && S.simTrack && S.simTrack.length
      ? S.simTrack.map((p) => toLL(m.waypoints[0], p[1], p[2])) : [];
    if (sim.length > 1) { if (simLine) simLine.setLatLngs(sim); else simLine = L.polyline(sim, { color: SIM, weight: 3, opacity: 0.9, interactive: false }).addTo(map); }
    else if (simLine) { map.removeLayer(simLine); simLine = null; }
    // flown track since arming
    const o = origin();
    let flown = [];
    if (o && S.track && S.track.length > 1) {
      const t0 = S.track[0];
      flown = S.track.map((p) => toLL(o, p[1] - (o.fromTrack ? t0[1] : 0), p[2] - (o.fromTrack ? t0[2] : 0)));
    }
    if (flown.length > 1) { if (flownLine) flownLine.setLatLngs(flown); else flownLine = L.polyline(flown, { color: FLOWN, weight: 4, opacity: 0.95, interactive: false }).addTo(map); }
    else if (flownLine) { map.removeLayer(flownLine); flownLine = null; }
    // the drone
    const p = dronePos();
    const v = S.v || {};
    if (p) {
      const hdg = v.hdg ?? v.yaw ?? 0;
      const html = `<div class="drone-pin${p.approx ? ' approx' : ''}"><svg viewBox="0 0 24 24" fill="#f87171" stroke="#fff" stroke-width="0.8"><path d="M12 2 L19.5 21 L12 17 L4.5 21 Z" transform="rotate(${Number(hdg) || 0} 12 12)"/></svg></div>`;
      const icon = L.divIcon({ className: 'drone-marker', html, iconSize: [26, 26], iconAnchor: [13, 13] });
      const tip = `Drone · ${Number(v.alt ?? 0).toFixed(1)} m${p.approx ? ' · no GPS: placed from the take-off point' : ''}`;
      if (!droneMarker) { droneMarker = L.marker([p.lat, p.lon], { icon, interactive: true, bubblingMouseEvents: true, zIndexOffset: 1000 }).addTo(map); droneMarker.bindTooltip(tip); }
      else { droneMarker.setLatLng([p.lat, p.lon]).setIcon(icon); droneMarker.setTooltipContent(tip); }
      if (followDrone && !p.approx) keepDroneInView(p.lat, p.lon);
    } else if (droneMarker) { map.removeLayer(droneMarker); droneMarker = null; }
    const b = document.getElementById('btn-follow-drone');
    if (b) b.classList.toggle('disabled', !p || p.approx);
  }
  function keepDroneInView(lat, lon) {
    const now = Date.now();
    if (now < followPanUntil) return;
    const size = map.getSize(), pt = map.latLngToContainerPoint([lat, lon]);
    const mx = size.x * FOLLOW_EDGE_MARGIN, my = size.y * FOLLOW_EDGE_MARGIN;
    if (pt.x < mx || pt.x > size.x - mx || pt.y < my || pt.y > size.y - my) {
      followPanUntil = now + FOLLOW_PAN_S * 1000 + 100;
      map.panTo([lat, lon], { animate: true, duration: FOLLOW_PAN_S });
    }
  }
  function resize() { if (map) map.invalidateSize(); }

  return { init, fromStatus, loadGenerated, drawOverlays, resize, isDirty: () => dirty };
})();
