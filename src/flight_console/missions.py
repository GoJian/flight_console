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
import random
import re
import struct
import threading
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
# ---- generated missions -----------------------------------------------------------------------------
# What the operator chooses; everything else follows. Ranges keep a generated mission flyable and
# inside what the simulator's run API accepts (mission_simulator docs/API.md).
GEN_PARAMS = {             # name: (default, min, max)
    "waypoints": (4, 1, 20),
    "radius_m": (40.0, 5.0, 500.0),       # no waypoint farther than this from take-off
    "alt_m": (10.0, 2.0, 120.0),          # height above take-off
    "alt_var_m": (0.0, 0.0, 50.0),        # each waypoint's height: alt_m ± this
    "speed_mps": (4.0, 0.5, 15.0),
    "hold_s": (0.0, 0.0, 60.0),           # wait at each waypoint
}
PATHS = ("loop", "random")                # loop: visited around take-off, the route never crosses itself
SIM_TERMINAL = {"completed", "failed", "timeout", "cancelled"}


def gen_params(p: dict | None) -> dict:
    p = dict(p or {})
    out = {}
    for k, (d, lo, hi) in GEN_PARAMS.items():
        v = p.get(k, d)
        try:
            v = float(v)
        except (TypeError, ValueError):
            raise ValueError(f"{k} must be a number") from None
        if not (lo <= v <= hi):
            raise ValueError(f"{k} must be from {lo:g} to {hi:g}")
        out[k] = int(v) if k == "waypoints" else round(v, 2)
    out["path"] = p.get("path", "loop")
    if out["path"] not in PATHS:
        raise ValueError(f"path must be one of {', '.join(PATHS)}")
    seed = p.get("seed")
    out["seed"] = int(seed) if seed not in (None, "") else random.randrange(1, 10 ** 6)
    return out


def random_mission(p: dict, lat0: float, lon0: float) -> dict:
    """Waypoints around a take-off point. WP1 is the take-off and landing point (the simulator's
    convention); the others lie within radius_m of it, at least a fifth of the radius apart and
    from take-off, so legs are not degenerate. Same parameters and seed: same mission."""
    rng = random.Random(p["seed"])
    r, n = p["radius_m"], p["waypoints"]
    gap = r / 5
    pts: list = []
    for _ in range(n * 400):
        if len(pts) == n:
            break
        d = r * math.sqrt(rng.uniform(0.04, 1.0))        # even over the disc, not too near home
        a = rng.uniform(0, 2 * math.pi)
        q = (d * math.cos(a), d * math.sin(a))            # north, east
        if all(math.dist(q, o) >= gap for o in pts) and math.hypot(*q) >= gap:
            pts.append(q)
    if len(pts) < n:
        raise ValueError(f"{n} waypoints do not fit {r:g} m apart enough: use a larger radius or fewer")
    if p["path"] == "loop":
        pts.sort(key=lambda q: math.atan2(q[1], q[0]) % (2 * math.pi))   # by bearing from take-off
        k = min(range(n), key=lambda i: math.hypot(*pts[i]))           # start with the nearest
        pts = pts[k:] + pts[:k]

    def alt():
        return round(max(2.0, p["alt_m"] + rng.uniform(-p["alt_var_m"], p["alt_var_m"])), 1)

    def ll(nm, em):
        return (round(lat0 + math.degrees(nm / EARTH_R), 7),
                round(lon0 + math.degrees(em / (EARTH_R * math.cos(math.radians(lat0)))), 7))

    wps = [{"lat": round(lat0, 7), "lon": round(lon0, 7), "alt": p["alt_m"]}]
    for nm, em in pts:
        la, lo = ll(nm, em)
        w = {"lat": la, "lon": lo, "alt": alt()}
        if p["hold_s"]:
            w["holdTimeS"] = p["hold_s"]
        wps.append(w)
    heading = round(math.degrees(math.atan2(pts[0][1], pts[0][0])) % 360)  # face the first leg at take-off
    return {"waypoints": wps, "cruiseSpeed": p["speed_mps"], "launchHeadingDeg": heading,
            "route_ne": [(0.0, 0.0, p["alt_m"])] + [(round(a, 2), round(b, 2), w["alt"]) for (a, b), w in
                                                    zip(pts, wps[1:])]}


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
        self.default_home = m.get("home") or {}
        self.sim_speed = float(m.get("sim_speed_factor", 4))
        self._watch = threading.Event()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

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
        flown = self._flown()
        for p in sorted(self.dir.glob("*.json"), key=lambda p: p.stat().st_mtime, reverse=True):
            try:
                m = json.loads(p.read_text())
            except ValueError:
                continue
            out.append({k: m.get(k) for k in ("id", "name", "source", "created", "created_by", "summary", "sim",
                                               "cruiseSpeed")}
                       | {"waypoints": len(m.get("waypoints", [])), "flown": flown.get(m.get("id"), [])})
        return out

    def _flown(self) -> dict:
        """mission id -> sessions whose flight report used it."""
        out: dict = {}
        for p in self.reports.glob("*.json"):
            try:
                mid = (json.loads(p.read_text()).get("mission") or {}).get("id")
            except (OSError, ValueError):
                continue
            if mid:
                out.setdefault(mid, []).append(p.stem)
        return out

    def delete(self, mid: str, who: str = "") -> None:
        m = self.get(mid)
        if self.staged_id == mid:
            self._staged_file.unlink(missing_ok=True)
        self._path(mid).unlink()
        self.events.add("missions", f"mission deleted: {m.get('name')}" + (f" (by {who})" if who else ""), "info")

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

    # ---- generated missions: parameters -> waypoints -> simulator -> staged ---------------------
    def last_home(self) -> dict | None:
        for m in sorted(self.dir.glob("*.json"), key=lambda p: p.stat().st_mtime, reverse=True):
            try:
                h = (json.loads(m.read_text()).get("source") or {}).get("home")
            except (OSError, ValueError):
                continue
            if h and "lat" in h:
                return h
        return None

    def generate_preview(self, params: dict, home: dict) -> dict:
        p = gen_params(params)
        lat0, lon0 = self._home(home)
        return {**random_mission(p, lat0, lon0),
                "source": {"kind": "generated", "params": p,
                           "home": {"lat": lat0, "lon": lon0, "from": str(home.get("from") or "entered")}}}

    @staticmethod
    def _home(home: dict) -> tuple:
        try:
            lat0, lon0 = float(home["lat"]), float(home["lon"])
        except (KeyError, TypeError, ValueError):
            raise ValueError("no take-off position: choose one (drone GPS, last used, or enter it)") from None
        if not (-85 <= lat0 <= 85 and -180 <= lon0 <= 180):
            raise ValueError("take-off position out of range")
        return lat0, lon0

    def save_planned(self, body: dict, who: str = "", simulate: bool = True) -> dict:
        """Waypoints from the map: WP1 is take-off and landing. Checked like the simulator's API."""
        wps_in = body.get("waypoints")
        if not isinstance(wps_in, list) or len(wps_in) < 2:
            raise ValueError("a mission needs the take-off point and at least one more waypoint")
        if len(wps_in) > 500:
            raise ValueError("at most 500 waypoints")
        wps = []
        for i, w in enumerate(wps_in, 1):
            try:
                lat, lon, alt = float(w["lat"]), float(w["lon"]), float(w["alt"])
            except (KeyError, TypeError, ValueError):
                raise ValueError(f"waypoint {i}: lat, lon and alt are needed") from None
            if not (-85 <= lat <= 85 and -180 <= lon <= 180):
                raise ValueError(f"waypoint {i}: position out of range")
            if not (1 <= alt <= 1000):
                raise ValueError(f"waypoint {i}: height must be 1 to 1000 m")
            o = {"lat": round(lat, 7), "lon": round(lon, 7), "alt": round(alt, 1)}
            for k, lo, hi in (("holdTimeS", 0, 3600), ("speedMps", 0.5, 20), ("acceptRadiusM", 0, 100)):
                if w.get(k) not in (None, "", 0):
                    try:
                        val = float(w[k])
                    except (TypeError, ValueError):
                        raise ValueError(f"waypoint {i}: {k} must be a number") from None
                    if not (lo <= val <= hi):
                        raise ValueError(f"waypoint {i}: {k} must be {lo} to {hi}")
                    o[k] = round(val, 1)
            wps.append(o)
        try:
            speed = float(body.get("cruiseSpeed") or 5)
        except (TypeError, ValueError):
            raise ValueError("cruise speed must be a number") from None
        if not (0.5 <= speed <= 20):
            raise ValueError("cruise speed must be 0.5 to 20 m/s")
        n1, e1 = ned_from(wps[0]["lat"], wps[0]["lon"], wps[1]["lat"], wps[1]["lon"])
        heading = round(math.degrees(math.atan2(e1, n1)) % 360) if math.hypot(n1, e1) > 0.5 else 0
        src = body.get("source") if isinstance(body.get("source"), dict) else {}
        source = {"kind": "planned"}
        if src.get("kind") == "generated":                    # generated, then perhaps edited on the map
            try:
                source = {"kind": "generated", "params": gen_params(src.get("params")),
                          "home": {"lat": wps[0]["lat"], "lon": wps[0]["lon"],
                                   "from": str((src.get("home") or {}).get("from") or "entered")[:20]},
                          "edited": bool(src.get("edited"))}
            except ValueError:
                source = {"kind": "planned"}
        else:
            source["home"] = {"lat": wps[0]["lat"], "lon": wps[0]["lon"], "from": "map"}
        legs = sum(math.dist(ned_from(wps[0]["lat"], wps[0]["lon"], a["lat"], a["lon"]),
                             ned_from(wps[0]["lat"], wps[0]["lon"], b["lat"], b["lon"])) for a, b in zip(wps, wps[1:]))
        name = " ".join(str(body.get("name") or "").split())[:80] or \
            f"{len(wps) - 1} waypoints · {legs:.0f} m route · {max(w['alt'] for w in wps):g} m up · {speed:g} m/s" \
            + (" (edited)" if source.get("edited") else "")
        stamp = time.strftime("%Y%m%d-%H%M%S")
        m = {"id": f"map-{stamp}-{random.randrange(1000, 9999)}", "created": time.time(), "created_by": who,
             "name": name, "source": source, "waypoints": wps, "cruiseSpeed": speed, "launchHeadingDeg": heading,
             "route_ne": [ned_from(wps[0]["lat"], wps[0]["lon"], w["lat"], w["lon"]) + (w["alt"],) for w in wps],
             "summary": None, "sim_track": [], "sim": None}
        self.save(m)
        self.events.add("missions", f"mission saved from the map: {name}" + (f" (by {who})" if who else ""), "info")
        self.stage(m["id"], who)
        return self.simulate(m["id"], who) if simulate else m

    def generate(self, params: dict, home: dict, who: str = "", simulate: bool = True) -> dict:
        p = gen_params(params)
        try:
            lat0, lon0 = float(home["lat"]), float(home["lon"])
        except (KeyError, TypeError, ValueError):
            raise ValueError("no take-off position: choose one (drone GPS, last used, or enter it)") from None
        if not (-85 <= lat0 <= 85 and -180 <= lon0 <= 180):
            raise ValueError("take-off position out of range")
        body = random_mission(p, lat0, lon0)
        stamp = time.strftime("%Y%m%d-%H%M%S")
        m = {"id": f"gen-{stamp}-{p['seed']}", "created": time.time(), "created_by": who,
             "name": f"{p['waypoints']} waypoints · {p['radius_m']:g} m · {p['alt_m']:g} m up · {p['speed_mps']:g} m/s",
             "source": {"kind": "generated", "params": p, "home": {"lat": lat0, "lon": lon0,
                                                                     "from": str(home.get("from") or "entered")}},
             **body, "summary": None, "sim_track": [], "sim": None}
        self.save(m)
        self.events.add("missions", f"mission generated: {m['name']} (seed {p['seed']})" + (f" (by {who})" if who else ""),
                        "info")
        self.stage(m["id"], who)
        if simulate:
            m = self.simulate(m["id"], who)
        return m

    def simulate(self, mid: str, who: str = "") -> dict:
        """Fly the mission in the simulator; the watcher fills in its results when the run ends."""
        m = self.get(mid)
        spec = {"name": f"console: {m['name']}"[:80],
                "metadata": {"source": "flight_console", "mission": mid},
                "mission": {k: v for k, v in (("waypoints", m["waypoints"]), ("cruiseSpeed", m.get("cruiseSpeed")),
                                              ("launchHeadingDeg", m.get("launchHeadingDeg")),
                                              ("landingHeadingDeg", m.get("landingHeadingDeg"))) if v is not None},
                "sim": {"speedFactor": self.sim_speed}}
        if m.get("vehicle"):
            spec["vehicle"] = m["vehicle"]
        try:
            out = self.sim.submit(spec)
        except (PermissionError, ConnectionError, RuntimeError) as exc:
            m["sim"] = {"status": "not sent", "error": str(exc), "t": time.time()}
            self.save(m)
            self.events.add("missions", f"simulator: {exc}", "warning")
            return m
        run = (out.get("runs") or [out])[0] if isinstance(out, dict) else out[0]
        m["sim"] = {"run_id": run.get("id"), "status": run.get("status") or "queued", "submitted": time.time()}
        self.save(m)
        self.events.add("missions", f"simulating {m['name']}: run {run.get('id')}" + (f" (by {who})" if who else ""),
                        "info")
        self._watch.set()
        return m

    def start(self) -> None:
        """Follow simulator runs that are still going (also those from before a restart)."""
        if self._thread is None:
            self._thread = threading.Thread(target=self._watcher, name="sim-watch", daemon=True)
            self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        self._watch.set()

    def _watcher(self) -> None:
        while not self._stop.is_set():
            pending = 0
            for p in list(self.dir.glob("*.json")):
                try:
                    m = json.loads(p.read_text())
                except (OSError, ValueError):
                    continue
                s = m.get("sim") or {}
                if not s.get("run_id") or s.get("status") in SIM_TERMINAL:
                    continue
                pending += 1
                try:
                    self._poll(m)
                except (PermissionError, ConnectionError, RuntimeError):
                    pass                                   # offline in the field: try again later
            self._watch.wait(5.0 if pending else 60.0)
            self._watch.clear()

    def _poll(self, m: dict) -> None:
        s = m["sim"]
        run = self.sim.run(s["run_id"])
        status = run.get("status")
        if status == s.get("status") and status not in SIM_TERMINAL:
            return
        s["status"] = status
        if status == "completed":
            m["summary"] = run.get("summary")
            try:
                m["sim_track"] = sim_track(self.sim.telemetry(s["run_id"]))
            except (RuntimeError, ConnectionError):
                m["sim_track"] = []
            s["ended"] = time.time()
            self.events.add("missions", f"simulated: {m['name']}"
                            + (f" · {(m['summary'] or {}).get('flightTimeS')} s" if m.get("summary") else ""), "notice")
        elif status in SIM_TERMINAL:
            s["error"] = (run.get("result") or {}).get("reason") or status
            self.events.add("missions", f"simulation {status}: {m['name']} ({s['error']})", "warning")
        self.save(m)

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

    def items(self, mid: str) -> list[tuple]:
        """The mission as (command, frame, [p1..p4, lat, lon, alt]): what the .plan holds and what
        fc-command uploads (stage C2), from one place."""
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
        return items

    def fc_items(self, mid: str) -> list[dict]:
        """For fc-command's upload_mission."""
        return [{"command": c, "frame": f, "params": list(p)} for c, f, p in self.items(mid)]

    def to_plan(self, mid: str) -> str:
        """QGroundControl .plan text, as mission_simulator's toQgcPlan writes it."""
        m = self.get(mid)
        wps, cruise = m["waypoints"], m.get("cruiseSpeed")
        items = self.items(mid)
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
