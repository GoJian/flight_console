"""Sim-to-real and back (ADR 0001 §5).

- Simulator runs (sim.aeromosaix.cloud `/api/v1`) are listed and staged as the next real mission:
  waypoints, speeds, headings, the simulated track (north/east from home) and summary.
- A staged mission is exported as a QGroundControl `.plan`, built like the simulator's own
  exporter (mission_simulator web/lib/mission-export.js). Uploading it to PX4 is a person's job
  in QGroundControl: this module has no path to the flight controller.
- After a flight, the session's MAVLink log gives the same summary the simulator reports; the
  comparison with the staged mission's simulation is saved in ~/Flight_Data/console/reports/,
  and the mission can be flown again in the simulator for a three-way comparison.
"""
from __future__ import annotations

import csv
import io
import json
import math
import os
import re
import struct
import time
import urllib.error
import urllib.request
from pathlib import Path

os.environ.setdefault("MAVLINK20", "1")
from pymavlink.dialects.v20 import common as mavlink  # noqa: E402

M = mavlink
HEADER = struct.Struct("<dI")      # flight_recorder mavlink_logger record header: host time, length
EARTH_R = 6371008.8


def ned_from(lat0: float, lon0: float, lat: float, lon: float) -> tuple[float, float]:
    """Local north/east metres of (lat, lon) from (lat0, lon0); equirectangular, fine for missions."""
    n = math.radians(lat - lat0) * EARTH_R
    e = math.radians(lon - lon0) * EARTH_R * math.cos(math.radians(lat0))
    return n, e


# ---------------------------------------------------------------------------------------------
# simulator API
# ---------------------------------------------------------------------------------------------
class SimClient:
    def __init__(self, url: str, key_file: str):
        self.url = url.rstrip("/")
        self.key_file = Path(key_file).expanduser()

    @property
    def key(self) -> str | None:
        try:
            k = self.key_file.read_text().strip()
            return k or None
        except OSError:
            return None

    def _req(self, method: str, path: str, body=None, raw: bool = False, timeout: float = 20.0):
        if not self.key:
            raise PermissionError(f"no simulator API key: put it in {self.key_file} (mode 600)")
        req = urllib.request.Request(f"{self.url}/api/v1{path}", method=method,
                                     data=json.dumps(body).encode() if body is not None else None,
                                     headers={"Authorization": f"Bearer {self.key}",
                                              "Content-Type": "application/json"})
        try:
            with urllib.request.urlopen(req, timeout=timeout) as r:
                data = r.read()
        except urllib.error.HTTPError as e:
            detail = e.read()[:300].decode(errors="replace")
            raise RuntimeError(f"simulator answered {e.code}: {detail}") from None
        except (urllib.error.URLError, OSError) as e:
            raise ConnectionError(f"simulator not reachable ({self.url}): {e}") from None
        return data if raw else json.loads(data)

    def runs(self, limit: int = 30) -> list:
        out = self._req("GET", f"/runs?status=completed&limit={limit}")
        return out.get("runs", out) if isinstance(out, dict) else out

    def run(self, run_id: str) -> dict:
        return self._req("GET", f"/runs/{run_id}")

    def telemetry(self, run_id: str) -> bytes:
        return self._req("GET", f"/runs/{run_id}/telemetry.csv", raw=True, timeout=60)

    def submit(self, spec: dict) -> dict:
        return self._req("POST", "/runs", spec)


def sim_track(csv_bytes: bytes, max_points: int = 3000) -> list:
    """(t, north, east, down) from the simulator's telemetry CSV (schema 2; columns read by name)."""
    text = csv_bytes.decode(errors="replace")
    rows = csv.DictReader(io.StringIO("\n".join(l for l in text.splitlines() if not l.startswith("#"))))
    pts = []
    for r in rows:
        try:
            t = float(r.get("sim_time_s") or "nan")
            pts.append((t, float(r["rel_north_m"]), float(r["rel_east_m"]), float(r["rel_down_m"])))
        except (KeyError, ValueError, TypeError):
            continue
    if len(pts) > max_points:
        step = math.ceil(len(pts) / max_points)
        pts = pts[::step] + [pts[-1]]
    return pts


# ---------------------------------------------------------------------------------------------
# missions on disk
# ---------------------------------------------------------------------------------------------
class Missions:
    def __init__(self, cfg, events):
        self.cfg, self.events = cfg, events
        self.dir = cfg.state_dir / "missions"
        self.dir.mkdir(parents=True, exist_ok=True)
        self.reports = cfg.state_dir / "reports"
        self.reports.mkdir(parents=True, exist_ok=True)
        m = cfg["missions"]
        self.sim = SimClient(m["sim_url"], m["sim_api_key_file"])
        self._staged_file = self.dir / "staged.txt"

    # ---- storage --------------------------------------------------------------------------
    def _path(self, mid: str) -> Path:
        if not re.fullmatch(r"[A-Za-z0-9_.-]+", mid):
            raise FileNotFoundError(mid)
        return self.dir / f"{mid}.json"

    def get(self, mid: str) -> dict:
        return json.loads(self._path(mid).read_text())

    def save(self, mission: dict) -> dict:
        self._path(mission["id"]).write_text(json.dumps(mission, indent=1))
        return mission

    def list(self) -> list:
        out = []
        for p in sorted(self.dir.glob("*.json"), key=lambda p: p.stat().st_mtime, reverse=True):
            try:
                m = json.loads(p.read_text())
            except ValueError:
                continue
            out.append({k: m.get(k) for k in ("id", "name", "source", "created", "summary")}
                       | {"waypoints": len(m.get("waypoints", []))})
        return out

    @property
    def staged_id(self) -> str | None:
        try:
            return self._staged_file.read_text().strip() or None
        except OSError:
            return None

    def stage(self, mid: str, who: str = "") -> dict:
        m = self.get(mid)
        self._staged_file.write_text(mid)
        self.events.add("missions", f"staged for the next flight: {m['name']}" + (f" (by {who})" if who else ""),
                        "notice")
        return m

    def staged(self) -> dict | None:
        mid = self.staged_id
        try:
            return self.get(mid) if mid else None
        except (OSError, ValueError):
            return None

    # ---- sim -> real ------------------------------------------------------------------------
    def from_sim_run(self, run_id: str, who: str = "") -> dict:
        run = self.sim.run(run_id)
        spec = run.get("spec", {})
        mission = spec.get("mission", {})
        wps = mission.get("waypoints") or []
        if not wps:
            raise ValueError("the run has no waypoints")
        try:
            track = sim_track(self.sim.telemetry(run_id))
        except (RuntimeError, ConnectionError):
            track = []
        m = {"id": f"sim-{run_id}"[:60], "name": run.get("name") or spec.get("name") or f"sim run {run_id}",
             "created": time.time(), "source": {"kind": "sim_run", "run_id": run_id, "url": self.sim.url},
             "waypoints": wps, "cruiseSpeed": mission.get("cruiseSpeed"),
             "launchHeadingDeg": mission.get("launchHeadingDeg"),
             "landingHeadingDeg": mission.get("landingHeadingDeg"),
             "vehicle": spec.get("vehicle"), "summary": run.get("summary"), "sim_track": track}
        m["route_ne"] = [ned_from(wps[0]["lat"], wps[0]["lon"], w["lat"], w["lon"]) + (w["alt"],) for w in wps]
        self.save(m)
        self.events.add("missions", f"imported simulator run {run_id}: {m['name']}" + (f" (by {who})" if who else ""),
                        "info")
        return m

    def import_plan(self, text: str, name: str = "", who: str = "") -> dict:
        """A QGroundControl .plan (JSON) as a mission (waypoint items only)."""
        plan = json.loads(text)
        ms = plan.get("mission", {})
        home = ms.get("plannedHomePosition") or [None, None, 0]
        wps, speed, leg_speed, yaw = [], None, None, None
        for it in ms.get("items", []):
            cmd, p = it.get("command"), it.get("params") or [0] * 7
            if cmd == M.MAV_CMD_NAV_TAKEOFF:
                if p[3] is not None and not (isinstance(p[3], float) and math.isnan(p[3])):
                    yaw = p[3]
                if home[0] is None:
                    home = [p[4], p[5], 0]
                wps.append({"lat": home[0], "lon": home[1], "alt": p[6]})
            elif cmd == M.MAV_CMD_DO_CHANGE_SPEED and p[1] and p[1] > 0:
                # before the first waypoint: the cruise speed; later: the legs after it
                if len(wps) <= 1 and speed is None:
                    speed = p[1]
                else:
                    leg_speed = p[1]
            elif cmd == M.MAV_CMD_NAV_WAYPOINT:
                w = {"lat": p[4], "lon": p[5], "alt": p[6]}
                if p[0]:
                    w["holdTimeS"] = p[0]
                if p[1]:
                    w["acceptRadiusM"] = p[1]
                if leg_speed:
                    w["speedMps"] = leg_speed
                wps.append(w)
        if not wps and home[0] is not None:
            wps = [{"lat": home[0], "lon": home[1], "alt": 0}]
        if len(wps) < 2:
            raise ValueError("no waypoints in the plan")
        if wps[0].get("lat") is None:
            wps[0].update(lat=wps[1]["lat"], lon=wps[1]["lon"])
        mid = f"plan-{int(time.time())}"
        m = {"id": mid, "name": name or plan.get("name") or mid, "created": time.time(),
             "source": {"kind": "plan_file"}, "waypoints": wps, "cruiseSpeed": speed,
             "launchHeadingDeg": yaw, "summary": None, "sim_track": []}
        m["route_ne"] = [ned_from(wps[0]["lat"], wps[0]["lon"], w["lat"], w["lon"]) + (w["alt"],) for w in wps]
        self.save(m)
        self.events.add("missions", f"imported plan: {m['name']}" + (f" (by {who})" if who else ""), "info")
        return m

    def to_plan(self, mid: str) -> str:
        """QGroundControl .plan text, as mission_simulator's toQgcPlan writes it."""
        m = self.get(mid)
        wps, cruise = m["waypoints"], m.get("cruiseSpeed")
        yaw = m.get("launchHeadingDeg")
        items = [(M.MAV_CMD_NAV_TAKEOFF, M.MAV_FRAME_GLOBAL_RELATIVE_ALT,
                  [0, 0, 0, yaw if yaw is not None else None, wps[0]["lat"], wps[0]["lon"], wps[0]["alt"]])]
        if cruise and cruise > 0:
            items.append((M.MAV_CMD_DO_CHANGE_SPEED, M.MAV_FRAME_MISSION, [1, cruise, -1, 0, 0, 0, 0]))
        speed = cruise if cruise and cruise > 0 else None
        for i, w in enumerate(wps):
            want = w.get("speedMps") or (cruise if cruise and cruise > 0 else None)
            if i > 0 and want is not None and want != speed:
                items.append((M.MAV_CMD_DO_CHANGE_SPEED, M.MAV_FRAME_MISSION, [1, want, -1, 0, 0, 0, 0]))
                speed = want
            items.append((M.MAV_CMD_NAV_WAYPOINT, M.MAV_FRAME_GLOBAL_RELATIVE_ALT,
                          [w.get("holdTimeS", 0) or 0, w.get("acceptRadiusM", 0) or 0, 0, None,
                           w["lat"], w["lon"], w["alt"]]))
        items.append((M.MAV_CMD_NAV_RETURN_TO_LAUNCH, M.MAV_FRAME_MISSION, [0] * 7))
        out_items = []
        for i, (cmd, frame, params) in enumerate(items):
            it = {"autoContinue": True, "command": cmd, "doJumpId": i + 1, "frame": frame,
                  "params": params, "type": "SimpleItem"}
            if cmd in (M.MAV_CMD_NAV_TAKEOFF, M.MAV_CMD_NAV_WAYPOINT):
                it.update(AMSLAltAboveTerrain=None, Altitude=params[6], AltitudeMode=1)
            out_items.append(it)
        plan = {"fileType": "Plan", "version": 1, "groundStation": "AeroMosaix",
                "geoFence": {"circles": [], "polygons": [], "version": 2},
                "rallyPoints": {"points": [], "version": 2},
                "mission": {"version": 2, "firmwareType": 12, "vehicleType": 2,
                            "cruiseSpeed": cruise or 15, "hoverSpeed": cruise or 5,
                            "globalPlanAltitudeMode": 1,
                            "plannedHomePosition": [wps[0]["lat"], wps[0]["lon"], 0], "items": out_items}}
        def sort(v):
            if isinstance(v, dict):
                return {k: sort(v[k]) for k in sorted(v)}
            return [sort(x) for x in v] if isinstance(v, list) else v
        return json.dumps(sort(plan), indent=4) + "\n"

    # ---- real -> sim ------------------------------------------------------------------------
    def compare(self, session: Path, mission_id: str | None = None, who: str = "") -> dict:
        logs = sorted(session.glob("mavlink_log_*.bin"))
        if not logs:
            raise FileNotFoundError(f"no MAVLink log in {session.name}")
        real = flight_summary(logs[0])
        mission = None
        mid = mission_id or self.staged_id
        if mid:
            try:
                mission = self.get(mid)
            except (OSError, ValueError):
                mission = None
        report = {"session": session.name, "created": time.time(), "real": real,
                  "mission": {k: mission.get(k) for k in ("id", "name", "source", "summary", "route_ne")}
                  if mission else None}
        if mission and mission.get("summary"):
            report["sim_vs_real"] = diff_summary(mission["summary"], real["summary"])
            if mission.get("sim_track") and real["track"]:
                report["track_error"] = track_error(mission["sim_track"], real["track"])
        report["sim_track"] = mission.get("sim_track") if mission else []
        path = self.reports / f"{session.name}.json"
        path.write_text(json.dumps(report, indent=1))
        self.events.add("missions", f"flight report: {session.name}" + (f" vs {mission['name']}" if mission else ""),
                        "info")
        return report

    def report(self, session_name: str) -> dict:
        if not re.fullmatch(r"[A-Za-z0-9_.-]+", session_name):
            raise FileNotFoundError(session_name)
        return json.loads((self.reports / f"{session_name}.json").read_text())

    def refly(self, session_name: str, who: str = "") -> dict:
        """Fly the mission of this flight's report again in the simulator (re-fly with the current
        simulator, for the three-way comparison)."""
        rep = self.report(session_name)
        if not rep.get("mission"):
            raise ValueError("this flight has no mission to re-fly")
        mission = self.get(rep["mission"]["id"])
        spec = {"name": f"real-to-sim {session_name}"[:80],
                "metadata": {"source": "flight_console", "session": session_name, "mission": mission["id"]},
                "mission": {k: v for k, v in (("waypoints", mission["waypoints"]),
                                              ("cruiseSpeed", mission.get("cruiseSpeed")),
                                              ("launchHeadingDeg", mission.get("launchHeadingDeg")),
                                              ("landingHeadingDeg", mission.get("landingHeadingDeg"))) if v is not None}}
        if mission.get("vehicle"):
            spec["vehicle"] = mission["vehicle"]
        out = self.sim.submit(spec)
        run = (out.get("runs") or [out])[0] if isinstance(out, dict) else out[0]
        rep["refly"] = {"run_id": run.get("id"), "status": run.get("status"), "submitted": time.time()}
        (self.reports / f"{session_name}.json").write_text(json.dumps(rep, indent=1))
        self.events.add("missions", f"re-fly in simulator submitted: run {run.get('id')}" + (f" (by {who})" if who else ""),
                        "info")
        return rep

    def refly_update(self, session_name: str) -> dict:
        rep = self.report(session_name)
        rf = rep.get("refly")
        if not rf or rf.get("status") in ("completed", "failed", "timeout", "cancelled") and rf.get("summary"):
            return rep
        run = self.sim.run(rf["run_id"])
        rf["status"] = run.get("status")
        if run.get("status") == "completed":
            rf["summary"] = run.get("summary")
            rep["refly_vs_real"] = diff_summary(rf["summary"], rep["real"]["summary"])
            try:
                rf["track"] = sim_track(self.sim.telemetry(rf["run_id"]))
                rep["refly_track_error"] = track_error(rf["track"], rep["real"]["track"])
            except (RuntimeError, ConnectionError):
                pass
        (self.reports / f"{session_name}.json").write_text(json.dumps(rep, indent=1))
        return rep


# ---------------------------------------------------------------------------------------------
# real flight analysis
# ---------------------------------------------------------------------------------------------
def iter_log(path: Path):
    parser = mavlink.MAVLink(None)
    parser.robust_parsing = True
    with open(path, "rb") as fh:
        while True:
            hdr = fh.read(HEADER.size)
            if len(hdr) < HEADER.size:
                return
            t, n = HEADER.unpack(hdr)
            raw = fh.read(n)
            if len(raw) < n:
                return
            for m in parser.parse_buffer(raw) or []:
                if m.get_type() != "BAD_DATA":
                    yield t, m


def flight_summary(path: Path, track_hz: float = 2.0) -> dict:
    """The simulator's summary fields for a real flight, from a flight_recorder MAVLink log."""
    armed, arm_t, armed_time = False, None, 0.0
    pos = []                    # (t, n, e, d, gs) while armed
    batt = []                   # (t, V, A)
    reached, home_d = set(), None
    first_pos = None            # first position in the log (armed or not): the track's origin
    ground_d = None             # lowest point seen (NED down is positive): ground level without HOME_POSITION
    t_first = t_last = None
    for t, m in iter_log(path):
        t_first = t_first or t
        t_last = t
        k = m.get_type()
        if k == "HEARTBEAT" and m.autopilot != M.MAV_AUTOPILOT_INVALID and m.type != M.MAV_TYPE_GCS:
            a = bool(m.base_mode & M.MAV_MODE_FLAG_SAFETY_ARMED)
            if a and not armed:
                arm_t = t
            elif armed and not a and arm_t:
                armed_time += t - arm_t
                arm_t = None
            armed = a
        elif k == "LOCAL_POSITION_NED":
            if first_pos is None:
                first_pos = (m.x, m.y, m.z)
            ground_d = m.z if ground_d is None else max(ground_d, m.z)
            if armed:
                pos.append((t, m.x, m.y, m.z, math.hypot(m.vx, m.vy)))
        elif k == "SYS_STATUS" and armed:
            if m.voltage_battery not in (0, 65535):
                batt.append((t, m.voltage_battery / 1000, m.current_battery / 100 if m.current_battery >= 0 else None))
        elif k == "MISSION_ITEM_REACHED":
            reached.add(m.seq)
        elif k == "HOME_POSITION":
            home_d = m.z
    if armed and arm_t:
        armed_time += (t_last or arm_t) - arm_t
    dist = sum(math.hypot(b[1] - a[1], b[2] - a[2]) for a, b in zip(pos, pos[1:]))
    # recording may start after arming (auto-record), so the first armed sample can be in the air
    ref_d = home_d if home_d is not None else (ground_d if ground_d is not None else 0.0)
    energy = 0.0
    for a, b in zip(batt, batt[1:]):
        if a[2] is not None:
            energy += a[1] * a[2] * (b[0] - a[0]) / 3600
    summary = {"flightTimeS": round(armed_time, 1),
               "distanceFlownM": round(dist, 1),
               "maxAltRelM": round(max((ref_d - p[3] for p in pos), default=0.0), 2),
               "maxGroundSpeedMps": round(max((p[4] for p in pos), default=0.0), 2),
               "energyUsedWh": round(energy, 2) if batt and batt[0][2] is not None else None,
               "minBatteryVoltageV": round(min((b[1] for b in batt), default=0.0), 2) or None,
               "waypointsReached": len(reached)}
    track, last = [], -1e9
    o = first_pos or (0.0, 0.0, 0.0)
    t0 = pos[0][0] if pos else 0.0
    for p in pos:
        if p[0] - last >= 1.0 / track_hz:
            last = p[0]
            track.append((round(p[0] - t0, 2), round(p[1] - o[0], 2), round(p[2] - o[1], 2), round(p[3] - o[2], 2)))
    return {"log": path.name, "summary": summary, "track": track,
            "log_span_s": round((t_last or 0) - (t_first or 0), 1)}


COMPARED = ("flightTimeS", "distanceFlownM", "maxAltRelM", "maxGroundSpeedMps", "energyUsedWh",
            "minBatteryVoltageV", "waypointsReached")


def diff_summary(sim: dict, real: dict) -> list:
    out = []
    for k in COMPARED:
        s, r = sim.get(k), real.get(k)
        row = {"field": k, "sim": s, "real": r}
        if isinstance(s, (int, float)) and isinstance(r, (int, float)):
            row["delta"] = round(r - s, 2)
            row["delta_pct"] = round(100 * (r - s) / s, 1) if s else None
        out.append(row)
    return out


def track_error(sim: list, real: list) -> dict:
    """Horizontal distance from each real point to the nearest simulated point (metres)."""
    if not sim or not real:
        return {}
    sim_ne = [(p[1], p[2]) for p in sim]
    errs = sorted(min(math.hypot(n - a, e - b) for a, b in sim_ne) for _, n, e, _ in real)
    return {"points": len(errs), "median_m": round(errs[len(errs) // 2], 2),
            "p95_m": round(errs[int(0.95 * (len(errs) - 1))], 2), "max_m": round(errs[-1], 2)}
