"""flight_console server: components, HTTP API and the per-browser WebSocket (ADR 0001)."""
from __future__ import annotations

import asyncio
import ipaddress
import shutil
import subprocess
import threading
import json
import time
from collections import OrderedDict
from pathlib import Path

from fastapi import Body, FastAPI, HTTPException, Request, WebSocket, WebSocketDisconnect
from fastapi.middleware.gzip import GZipMiddleware
from fastapi.responses import FileResponse, JSONResponse, Response
from fastapi.staticfiles import StaticFiles

from .camera import Camera
from .commands import OPS, CommandControl
from .config import REPO, Config
from .events import EventLog
from .fc_link import FcLink
from .guard import Guard
from .guard_rules import GuardRules, RulesConflict, RulesLocked
from .link import LinkState
from .landing import LandingMonitor
from .live_map import LiveMap
from .missions import GEN_PARAMS, PATHS, Missions
from .power import Power
from .progress import MissionProgress
from .proc import clean_env
from .recorder_ctl import RecorderControl
from .sessions import describe, list_sessions, session_path
from .slam import Slam
from .system import System
from .vehicle import Vehicle

STATIC = REPO / "static"
STREAMS = ("color", "depth", "infra1", "d_color", "d_depth")   # d_: the live map's down camera


class Console:
    """Everything that runs on the drone, whether or not a browser is connected."""

    def __init__(self, cfg: Config, with_camera: bool = True, with_fc: bool = True):
        self.cfg = cfg
        self.started = time.time()
        self.events = EventLog(cfg.state_dir / "events.jsonl")
        self.landing = LandingMonitor(cfg["landing"].get("profile", "auto"), cfg["landing"].get("profiles"),
                                      environment=lambda: self._environment())
        self.vehicle = Vehicle(self.events, range_offset_m=float(cfg["fc"].get("range_offset_m", 0.0)),
                               landing=self.landing)
        self._env = (0.0, None)
        fc = cfg["fc"]
        targets = [("127.0.0.1", int(p)) for p in fc["forward"].values()]
        for hp in fc.get("extra_forward") or []:
            host, port = str(hp).rsplit(":", 1)
            targets.append((host, int(port)))
        self.fc = FcLink(str(fc["source"]), int(fc["baud"]), targets, self.vehicle, self.events) if with_fc else None
        lm = cfg["live_map"]
        self.live_map = LiveMap(lm["run_dir"], unit=lm.get("unit", "live-map.service"),
                                reset_gap_s=lm.get("reset_gap_s", 30))
        self.camera = Camera(cfg, self.events, live_map=self.live_map.running) if with_camera else None
        self.recorder = RecorderControl(cfg, self.events, self.camera, has_lidar=self._lidar_publishing)
        self.guard_rules = GuardRules(cfg, self.events, is_armed=lambda: bool(self.vehicle.v.get("armed")))
        self.guard = Guard(cfg, self.events, rules=self.guard_rules)
        self.system = System(cfg)
        self.power = Power()
        self.missions = Missions(cfg, self.events)
        self.slam = Slam(cfg, self.events, busy=lambda: self.recorder.status()["recording"]
                         or bool(self.vehicle.v.get("armed")))
        self.vehicle.arm_listeners += [self.recorder.on_arm, self.guard.on_arm]
        self.progress = MissionProgress()
        self._prog = (0.0, None)
        self.commands = CommandControl(cfg["commands"], self.events, self.vehicle, router_status,
                                       staged_mission=self.staged_for_upload)

    def staged_for_upload(self) -> dict | None:
        """The next flight's mission in fc-command's format (stage C2), or None."""
        m = self.missions.staged()
        if not m:
            return None
        try:
            items = self.missions.fc_items(m["id"])
        except (OSError, ValueError, KeyError, IndexError):
            return None
        return {"id": m["id"], "name": m.get("name") or m["id"], "items": items,
                "simulated": bool((m.get("summary") or {}).get("flightTimeS")),
                "energy_wh": (m.get("summary") or {}).get("energyUsedWh")}

    def start(self) -> None:
        self.events.add("console", "flight console started", "info")
        if self.fc:
            self.fc.start()
        if self.camera:
            self.camera.start()
        if self.cfg["vsa_guard"]["autostart"]:
            self.guard.start("startup")
        self.missions.start()

    def stop(self) -> None:
        self.events.add("console", "flight console stopping", "info")
        self.recorder.stop_all_blocking()
        self.guard.stop()
        self.missions.stop()
        if self.camera:
            self.camera.stop()
        if self.fc:
            self.fc.stop()

    def mission_progress(self) -> dict | None:
        """The next flight's mission progress (shared by all pages, at most 5 times a second)."""
        now = time.time()
        if now - self._prog[0] < 0.2:
            return self._prog[1]
        mid = self.missions.staged_id
        try:
            key = (mid, self.missions._path(mid).stat().st_mtime) if mid else None
        except (OSError, FileNotFoundError):
            key = None
        if key != self.progress.plan_key:
            m = self.missions.staged() if key else None
            self.progress.set_plan(key, m["waypoints"] if m else [], self.missions.to_plan(mid) if m else None)
        self._prog = (now, self.progress.update(self.vehicle.v, now))
        return self._prog[1]

    def _environment(self):
        """indoor / outdoor from the live map's lidar (state.json), checked at most every 2 s."""
        t, env = self._env
        if time.time() - t > 2.0:
            st = self.live_map.status() if getattr(self, "live_map", None) else None
            env = (st or {}).get("environment")
            self._env = (time.time(), env)
        return env

    def _lidar_publishing(self) -> bool:
        """The live map runs with a lidar publishing (state.json sensors), so it can be recorded."""
        st = self.live_map.state() if getattr(self, "live_map", None) else None
        return any(isinstance(s, dict) and s.get("type") == "lidar" and (s.get("hz") or 0) > 0
                   for s in ((st or {}).get("sensors") or {}).values())

    def status(self) -> dict:
        st = self.missions.staged()
        return {"recorder": self.recorder.status(), "guard": self.guard.status(),
                "camera": self.camera.status() if self.camera else None,
                "fc": dict(self.fc.status) if self.fc else None,
                "router": router_status(),
                "slam": self.slam.status(),
                "live_map": self.live_map.status(), "live_map_service": self.live_map.service(),
                "mission": {k: st.get(k) for k in ("id", "name", "source", "summary", "route_ne", "waypoints", "cruiseSpeed")}
                if st else None,
                "sim_key": bool(self.missions.sim.key), "sim_url": self.missions.sim.url}


ROUTER_STATUS = Path("/run/fc-router/status.json")   # fc_router's TX watchdog (record 0001, stage B)


def router_status(path: Path = ROUTER_STATUS, now: float | None = None) -> dict | None:
    """fc_router's state, or None when no router runs (the console reads TELEM2 itself)."""
    try:
        st = json.loads(path.read_text())
    except (OSError, ValueError):
        return None
    st["fresh"] = (now or time.time()) - (st.get("updated") or 0) < 5
    return st


def _networks(cfg) -> list:
    return [ipaddress.ip_network(n, strict=False) for n in cfg["server"]["allow_networks"]]


def allowed(host: str | None, nets: list) -> bool:
    if not host:
        return False
    try:
        ip = ipaddress.ip_address(host.split("%")[0])
    except ValueError:
        return host == "testclient"
    if ip.version == 6 and ip.ipv4_mapped:
        ip = ip.ipv4_mapped
    return any(ip in n for n in nets)


# ---- browser security ------------------------------------------------------------------------------
# The page has no login: it trusts the LAN and Tailscale (allow_networks). These keep other web sites
# open in the operator's browser from using that trust: DNS rebinding (Host check), cross-site
# commands and cross-site WebSockets (Origin check), and injected or framed content (headers, CSP).
MAX_BODY = 8 * 1024 * 1024
_BASE_HEADERS = {
    "X-Content-Type-Options": "nosniff",
    # map tiles: OpenStreetMap's tile policy wants a Referer; other sites get only this page's origin
    "Referrer-Policy": "strict-origin-when-cross-origin",
    "X-Frame-Options": "DENY",
    "Cross-Origin-Resource-Policy": "same-origin",
    "Permissions-Policy": "camera=(), microphone=(), geolocation=(), usb=(), serial=(), payment=()",
}
# the console page: own files only, no inline script, no style attributes
_CSP_CONSOLE = ("default-src 'self'; script-src 'self'; style-src 'self'; "
                "img-src 'self' data: blob: https://server.arcgisonline.com https://*.tile.openstreetmap.org; "
                "connect-src 'self' ws://{host} wss://{host}; object-src 'none'; base-uri 'none'; "
                "form-action 'self'; frame-ancestors 'none'")
# AeroSLAM's 3D viewer (made by aeroslam): inline module script, three.js from jsdelivr, web workers
_CSP_VIEWER = ("default-src 'self'; script-src 'self' 'unsafe-inline' 'wasm-unsafe-eval' https://cdn.jsdelivr.net; "
               "style-src 'self' 'unsafe-inline'; img-src 'self' data: blob:; "
               "connect-src 'self' https://cdn.jsdelivr.net; worker-src 'self' blob:; object-src 'none'; "
               "base-uri 'none'; form-action 'none'; frame-ancestors 'none'")


def _host_names(cfg) -> set:
    import socket
    h = socket.gethostname().lower()
    return {"localhost", h, f"{h}.local"} | {x.lower() for x in cfg["server"].get("allowed_hosts") or []}


def host_ok(host_header: str | None, names: set) -> bool:
    """The Host the browser asked for is this drone: a known name, its Tailscale name, or an IP address.
    (A rebinding attack arrives with the attacker's domain name here.)"""
    if not host_header:
        return False
    h = host_header.strip().lower()
    if h.startswith("["):                                  # [IPv6]:port
        h = h[1:h.find("]")] if "]" in h else ""
    elif h.count(":") == 1:
        h = h.rsplit(":", 1)[0]
    try:
        ipaddress.ip_address(h)
        return True
    except ValueError:
        pass
    h = h.rstrip(".")
    if h in names:
        return True
    first, _, rest = h.partition(".")                      # <hostname>.<tailnet>.ts.net (MagicDNS)
    return first in names and rest.endswith(".ts.net") and rest.count(".") == 2


def origin_ok(origin: str | None, host_header: str | None, fetch_site: str | None) -> bool:
    """Same-origin or not a browser. Browsers send Origin on POSTs and WebSockets; a page on
    another site sends its own origin (or "null"), which never matches our Host."""
    if fetch_site and fetch_site.lower() == "cross-site":
        return False
    if origin is None:
        return True                                        # curl, scripts on the LAN
    from urllib.parse import urlsplit
    o = urlsplit(origin)
    return o.scheme in ("http", "https") and bool(host_header) and o.netloc.lower() == host_header.strip().lower()


def create_app(console: Console, manage_lifecycle: bool = True) -> FastAPI:
    cfg = console.cfg
    nets = _networks(cfg)
    names = _host_names(cfg)
    app = FastAPI(title="AeroMosaix Flight Console", docs_url="/api/docs", redoc_url=None)
    app.add_middleware(GZipMiddleware, minimum_size=800)
    done_cmds: OrderedDict = OrderedDict()

    if manage_lifecycle:
        @app.on_event("startup")
        def _up():
            console.start()

        @app.on_event("shutdown")
        def _down():
            console.stop()

    @app.middleware("http")
    async def guard_and_dedup(request: Request, call_next):
        host = request.client.host if request.client else None
        if not allowed(host, nets):
            return JSONResponse({"error": "not allowed from this network"}, status_code=403)
        hh = request.headers.get("host")
        if not host_ok(hh, names):
            return JSONResponse({"error": "unknown host name (add it to server.allowed_hosts)"}, status_code=421)
        if request.method not in ("GET", "HEAD", "OPTIONS") and not origin_ok(
                request.headers.get("origin"), hh, request.headers.get("sec-fetch-site")):
            return JSONResponse({"error": "cross-site request refused"}, status_code=403)
        try:
            if int(request.headers.get("content-length") or 0) > MAX_BODY:
                return JSONResponse({"error": "request too large"}, status_code=413)
        except ValueError:
            return JSONResponse({"error": "bad content-length"}, status_code=400)
        cid = request.headers.get("x-command-id")
        if request.method == "POST" and cid and cid in done_cmds:
            body, code = done_cmds[cid]           # a retry over a flaky link: same answer, no repeat
            resp = Response(body, status_code=code, media_type="application/json")
            secure_headers(resp, request.url.path, hh, is_https(request))
            return resp
        resp = await call_next(request)
        if request.method == "POST" and cid and resp.status_code < 500:
            chunks = [c async for c in resp.body_iterator]
            body = b"".join(chunks)
            done_cmds[cid] = (body, resp.status_code)
            while len(done_cmds) > 500:
                done_cmds.popitem(last=False)
            resp = Response(body, status_code=resp.status_code, media_type=resp.media_type,
                            headers={k: v for k, v in resp.headers.items() if k.lower() != "content-length"})
            secure_headers(resp, request.url.path, hh, is_https(request))
            return resp
        if request.url.path.startswith("/static/"):
            resp.headers["Cache-Control"] = "no-cache"          # revalidate: an update shows at once
        secure_headers(resp, request.url.path, hh, is_https(request))
        return resp

    def secure_headers(resp, path: str, hh: str, secure: bool = False) -> None:
        for k, v in _BASE_HEADERS.items():
            resp.headers.setdefault(k, v)
        if secure:                       # browsers ignore (and warn about) these on plain http
            resp.headers["Cross-Origin-Opener-Policy"] = "same-origin"
        resp.headers["Content-Security-Policy"] = (_CSP_VIEWER if path.startswith("/slam/")
                                                   else _CSP_CONSOLE.format(host=hh.strip()))

    def is_https(request: Request) -> bool:
        # direct TLS, or `tailscale serve` (HTTPS on the tailnet) proxying from loopback
        return request.url.scheme == "https" or (
            request.headers.get("x-forwarded-proto") == "https" and (request.client and request.client.host in ("127.0.0.1", "::1")))

    def who(request: Request) -> str:
        h = request.client.host if request.client else "?"
        return h[7:] if h.startswith("::ffff:") else h          # IPv4 seen through the dual-stack socket

    def client_id(request: Request) -> str:
        """The page (browser tab) making the request: a random id it keeps in sessionStorage."""
        c = request.headers.get("x-console-client", "")
        if not (16 <= len(c) <= 64) or not all(ch.isalnum() or ch in "-_" for ch in c):
            raise HTTPException(400, "missing or bad X-Console-Client header")
        return c

    def fail(exc: Exception, code: int = 400):
        raise HTTPException(code, str(exc))

    # ---- pages --------------------------------------------------------------------------------
    @app.get("/")
    def index():
        return FileResponse(STATIC / "index.html", headers={"Cache-Control": "no-cache"})

    app.mount("/static", StaticFiles(directory=STATIC), name="static")

    @app.get("/slam/{name}/{path:path}")
    def slam_file(name: str, path: str):
        root = (console.slam.root / "outputs").resolve()
        p = (root / name / path).resolve()
        if root not in p.parents or not p.is_file():
            raise HTTPException(404)
        return FileResponse(p)

    # ---- state --------------------------------------------------------------------------------
    @app.get("/api/status")
    def status():
        return {"vehicle": console.vehicle.snapshot(), "system": console.system.snapshot(),
                **console.status(), "events_seq": console.events.last_seq}

    @app.get("/api/events")
    def events(since: int = 0):
        return console.events.since(since)

    @app.get("/api/fc")
    def fc():
        return {"link": dict(console.fc.status) if console.fc else None, "rates": console.vehicle.rates(),
                "received": console.vehicle.received, "lost": console.vehicle.lost}

    # ---- arm / disarm (ADR 0002; record 0001 stage C1): through fc-command ----------------------
    @app.get("/api/command/status")
    def command_status(request: Request):
        c = request.headers.get("x-console-client")
        return console.commands.status(c if c and 16 <= len(c) <= 64 else None)

    @app.post("/api/control/{action}")
    def control(action: str, request: Request):
        if action == "take":
            return console.commands.take(client_id(request), who(request))
        if action == "release":
            return console.commands.release(client_id(request), who(request))
        raise HTTPException(404)

    @app.post("/api/command/{op}/{step}")
    def command(op: str, step: str, request: Request, body: dict = Body(default={})):
        if op not in OPS:
            raise HTTPException(404)
        if step == "prepare":
            return console.commands.prepare(op, client_id(request), who(request), body.get("pilot_ready") is True)
        if step == "send":
            return console.commands.send(op, str(body.get("token", "")), client_id(request), who(request),
                                         body.get("pilot_ready") is True)
        raise HTTPException(404)

    # ---- recorder -------------------------------------------------------------------------------
    @app.post("/api/recorder/start")
    def rec_start(request: Request, body: dict = Body(default={})):
        return console.recorder.start(body.get("kinds") or ("camera", "mavlink"), who=who(request))

    @app.post("/api/recorder/stop")
    def rec_stop(request: Request, body: dict = Body(default={})):
        return console.recorder.stop(body.get("kinds") or ("camera", "mavlink"), who=who(request))

    @app.post("/api/recorder/auto")
    def rec_auto(request: Request, body: dict = Body(...)):
        return console.recorder.set_auto(bool(body.get("enabled")), who=who(request))

    # ---- guard and camera -------------------------------------------------------------------------
    @app.get("/api/guard/rules")
    def guard_rules_get():
        return console.guard_rules.get()

    def _rules_change(fn, request: Request):
        try:
            out = fn()
        except RulesLocked as e:
            fail(e, 409)
        except RulesConflict as e:
            fail(e, 409)
        except (ValueError, FileNotFoundError) as e:
            fail(e, 400)
        if console.guard.wanted:                     # run the guard on the new rules from now on (takes seconds)
            threading.Thread(target=console.guard.restart, kwargs={"who": f"rules change by {who(request)}"},
                             daemon=True).start()
        return out

    @app.post("/api/guard/rules")
    def guard_rules_set(request: Request, body: dict = Body(...)):
        return _rules_change(lambda: console.guard_rules.save(body.get("rules"), body.get("base_version"),
                                                              who(request), str(body.get("note") or "")), request)

    @app.post("/api/guard/rules/default")
    def guard_rules_default(request: Request, body: dict = Body(...)):
        return _rules_change(lambda: console.guard_rules.restore_default(body.get("base_version"), who(request)),
                             request)

    @app.post("/api/guard/{action}")
    def guard_action(action: str, request: Request):
        fn = {"start": console.guard.start, "stop": console.guard.stop, "restart": console.guard.restart}.get(action)
        if not fn:
            raise HTTPException(404)
        return fn(who=who(request))

    @app.post("/api/camera/preview")
    def preview(request: Request, body: dict = Body(...)):
        if not console.camera:
            raise HTTPException(409, "camera disabled")
        return console.camera.set_preview(bool(body.get("on")), who=who(request))

    @app.get("/api/live_map")
    def live_map_status():
        return {"status": console.live_map.status(), "map": console.live_map.map()}

    @app.post("/api/live_map/reset")
    def live_map_reset(request: Request):
        why = ("a recording is running: it takes the camera from the live map" if console.recorder.status()["recording"]
               else "the drone is armed" if console.vehicle.v.get("armed") else None)
        try:
            r = console.live_map.reset(why)
        except RuntimeError as e:
            raise HTTPException(409, str(e))
        console.events.add("live map", f"map reset: live-map.service restarted (by {who(request)})", "info")
        return r

    @app.post("/api/live_map/pause")
    def live_map_pause(request: Request, body: dict = Body(...)):
        on = bool(body.get("paused"))
        why = ("a recording is running: the camera is in use" if console.recorder.status()["recording"]
               else "the drone is armed" if console.vehicle.v.get("armed") else None)
        try:
            r = console.live_map.pause(on, why)
        except RuntimeError as e:
            raise HTTPException(409, str(e))
        console.events.add("live map", f"live map {'paused' if on else 'resumed'} (by {who(request)})", "notice")
        return r

    @app.post("/api/system/power")
    def system_power(request: Request, body: dict = Body(...)):
        action = str(body.get("action"))
        why = ("a recording is running: stop it first" if console.recorder.status()["recording"]
               else "the drone is armed" if console.vehicle.v.get("armed") else None)
        try:
            r = console.power.request(action, why)
        except ValueError as e:
            raise HTTPException(400, str(e))
        except RuntimeError as e:
            raise HTTPException(409, str(e))
        console.events.add("system", f"drone computer: {action} requested (by {who(request)})", "warn")
        return r

    @app.get("/api/live_map/view")
    def live_map_view(request: Request):
        data = console.live_map.view()
        if data is None:
            return Response(status_code=204)
        tag = f'"{hash(data) & 0xffffffff:x}"'
        if request.headers.get("if-none-match") == tag:
            return Response(status_code=304, headers={"ETag": tag})
        return Response(data, media_type="application/octet-stream", headers={"ETag": tag, "Cache-Control": "no-cache"})

    # ---- sessions and AeroSLAM ----------------------------------------------------------------------
    @app.get("/api/sessions")
    def sessions(limit: int = 20):
        out = list_sessions(cfg, limit)
        reports = console.missions.reports
        for s in out:
            s["report"] = (reports / f"{s['name']}.json").exists()
        return out

    @app.post("/api/sessions/{name}/delete")
    def session_delete(name: str, request: Request, body: dict = Body(default={})):
        """Delete a session folder for good (the page asks first). Refused while it is in use."""
        try:
            p = session_path(cfg, name)
        except FileNotFoundError:
            raise HTTPException(404, f"no session {name}") from None
        d = describe(p)
        rec = console.recorder.status()
        in_use = [k for k, st in rec["kinds"].items() if st["running"] and st.get("session")
                  and Path(st["session"]).resolve() == p]
        if d["recording"] or in_use:
            fail(RuntimeError(f"{name} is being recorded: stop the recording first"), 409)
        cur = console.slam.status()["current"]
        if cur and cur.get("session") == name and cur.get("state") == "running":
            fail(RuntimeError(f"AeroSLAM is working on {name}: cancel it first"), 409)
        if body.get("expect_bytes") is not None and d["bytes"] != body.get("expect_bytes"):
            fail(RuntimeError(f"{name} changed since the page listed it: refresh and try again"), 409)
        shutil.rmtree(p)
        (console.missions.reports / f"{name}.json").unlink(missing_ok=True)
        threading.Thread(target=reindex, daemon=True).start()
        console.events.add("sessions", f"session {name} deleted by {who(request)} "
                                       f"({d['bytes'] / 1e6:.0f} MB)", "warning")
        return {"deleted": name, "bytes": d["bytes"]}

    def reindex():
        """flight_recorder's own session index (its format, its tool)."""
        try:
            subprocess.run([str(cfg.workspace / "flight_recorder" / ".venv" / "bin" / "flight-recorder"), "index",
                            "--dir", str(cfg.flight_data)], capture_output=True, timeout=300, env=clean_env())
        except (OSError, subprocess.SubprocessError):
            pass

    @app.post("/api/slam/{kind}")
    def slam_submit(kind: str, request: Request, body: dict = Body(...)):
        if kind == "cancel":
            console.slam.cancel(who(request))
            return console.slam.status()
        if kind == "settings":
            try:
                return console.slam.settings(body.get("local"), body.get("workstation_url"), who(request))
            except (ValueError, OSError) as e:
                fail(e, 400)
        try:
            return console.slam.submit(kind, body["session"], bool(body.get("force")), who(request))
        except FileNotFoundError as e:
            fail(e, 404)
        except (RuntimeError, ValueError, KeyError) as e:
            fail(e, 409)

    # ---- missions -------------------------------------------------------------------------------------
    @app.get("/api/missions")
    def missions():
        return {"missions": console.missions.list(), "staged": console.missions.staged_id,
                "sim_key": bool(console.missions.sim.key), "sim_url": console.missions.sim.url,
                "key_file": str(console.missions.sim.key_file), "fc_upload": console.commands.enabled,
                "fc_upload_note": ("Upload to PX4 goes through fc-command (ADR 0003): take control, then "
                                   "\u201cUpload to PX4\u2026\u201d by the mission for the next flight."
                                   if console.commands.enabled else
                                   "Console commands are off on this drone. Download the .plan and upload it "
                                   "with QGroundControl."),
                "generator": {"params": {k: {"default": d, "min": lo, "max": hi} for k, (d, lo, hi) in GEN_PARAMS.items()},
                              "paths": list(PATHS), "homes": homes()}}

    def homes() -> list:
        """Take-off positions to choose from: the drone's GPS (3D fix), the last one used, the configured field."""
        v = console.vehicle.v
        out = []
        if v.get("gps_fix", 0) >= 3 and v.get("lat") is not None:
            out.append({"from": "drone", "label": f"Drone position (GPS, {v.get('sats', 0)} sats)",
                        "lat": round(v["lat"], 7), "lon": round(v["lon"], 7)})
        last = console.missions.last_home()
        if last:
            out.append({"from": "last", "label": "Last used", "lat": last["lat"], "lon": last["lon"]})
        d = console.missions.default_home
        if d.get("lat") is not None:
            out.append({"from": "field", "label": d.get("name") or "Field (config)", "lat": d["lat"], "lon": d["lon"]})
        return out

    @app.post("/api/missions/generate")
    def generate(request: Request, body: dict = Body(...)):
        home = body.get("home") or {}
        if home.get("from") in ("drone", "last", "field"):       # resolve on the drone, not from the page's copy
            match = [h for h in homes() if h["from"] == home["from"]]
            if not match:
                fail(ValueError("that take-off position is not available now"), 409)
            home = match[0]
        try:
            if body.get("preview"):                          # onto the map, to edit before saving
                return console.missions.generate_preview(body.get("params") or {}, home)
            return console.missions.generate(body.get("params") or {}, home, who(request),
                                             simulate=bool(body.get("simulate", True)))
        except ValueError as e:
            fail(e)

    @app.post("/api/missions/plan")
    def save_planned(request: Request, body: dict = Body(...)):
        """A mission set on the map (clicked, or generated and edited): saved as a record, made the
        next flight, and simulated."""
        try:
            return console.missions.save_planned(body, who(request), simulate=bool(body.get("simulate", True)))
        except ValueError as e:
            fail(e)

    @app.post("/api/missions/{mid}/simulate")
    def simulate(mid: str, request: Request):
        try:
            return console.missions.simulate(mid, who(request))
        except (OSError, ValueError):
            raise HTTPException(404) from None

    @app.post("/api/missions/{mid}/delete")
    def mission_delete(mid: str, request: Request):
        try:
            console.missions.delete(mid, who(request))
        except (OSError, ValueError):
            raise HTTPException(404) from None
        return {"deleted": mid}

    @app.get("/api/sim/runs")
    def sim_runs(limit: int = 30):
        try:
            return console.missions.sim.runs(limit)
        except PermissionError as e:
            fail(e, 412)
        except (ConnectionError, RuntimeError) as e:
            fail(e, 502)

    @app.post("/api/missions/from-sim")
    def from_sim(request: Request, body: dict = Body(...)):
        try:
            return console.missions.from_sim_run(str(body["run_id"]), who(request))
        except PermissionError as e:
            fail(e, 412)
        except (ConnectionError, RuntimeError, ValueError, KeyError) as e:
            fail(e, 502)

    @app.post("/api/missions/import")
    def import_plan(request: Request, body: dict = Body(...)):
        try:
            return console.missions.import_plan(body["text"], body.get("name", ""), who(request))
        except (ValueError, KeyError) as e:
            fail(e)

    @app.get("/api/missions/{mid}")
    def mission(mid: str):
        try:
            return console.missions.get(mid)
        except (OSError, ValueError):
            raise HTTPException(404) from None

    @app.post("/api/missions/{mid}/stage")
    def stage(mid: str, request: Request):
        try:
            return console.missions.stage(mid, who(request))
        except (OSError, ValueError):
            raise HTTPException(404) from None

    @app.get("/api/missions/{mid}/plan")
    def plan(mid: str):
        try:
            text = console.missions.to_plan(mid)
        except (OSError, ValueError):
            raise HTTPException(404) from None
        return Response(text, media_type="application/json",
                        headers={"Content-Disposition": f'attachment; filename="{mid}.plan"'})

    @app.post("/api/sessions/{name}/compare")
    def compare(name: str, request: Request, body: dict = Body(default={})):
        try:
            return console.missions.compare(session_path(cfg, name), body.get("mission_id"), who(request))
        except FileNotFoundError as e:
            fail(e, 404)

    @app.get("/api/reports/{name}")
    def report(name: str):
        try:
            return console.missions.report(name)
        except (OSError, ValueError):
            raise HTTPException(404) from None

    @app.post("/api/reports/{name}/{action}")
    def report_action(name: str, action: str, request: Request):
        try:
            if action == "refly":
                return console.missions.refly(name, who(request))
            if action == "refresh":
                return console.missions.refly_update(name)
        except PermissionError as e:
            fail(e, 412)
        except (OSError, ValueError) as e:
            fail(e, 404)
        except (ConnectionError, RuntimeError) as e:
            fail(e, 502)
        raise HTTPException(404)

    # ---- the browser's live channel ----------------------------------------------------------------
    @app.websocket("/ws")
    async def ws(sock: WebSocket):
        host = sock.client.host if sock.client else None
        hh = sock.headers.get("host")
        # WebSockets are not bound by the same-origin policy: any site could open one, so check Origin
        if not (allowed(host, nets) and host_ok(hh, names) and origin_ok(sock.headers.get("origin"), hh, None)):
            await sock.close(code=4403)
            return
        await sock.accept()
        client = f"{host}:{sock.client.port if sock.client else 0}:{id(sock)}"
        link = LinkState()
        wish = {"streams": [], "on": True}
        state = {"last_seq": 0, "hello": asyncio.Event()}
        await run_client(console, sock, client, link, wish, state)

    return app


async def run_client(console: Console, sock: WebSocket, client: str, link: LinkState, wish: dict, state: dict):
    """One browser: a receiver task and a sender loop, both ending when the socket closes."""
    alive = {"ok": True}

    async def send(obj) -> None:
        if isinstance(obj, (bytes, bytearray)):
            await asyncio.wait_for(sock.send_bytes(obj), timeout=10)
        else:
            await asyncio.wait_for(sock.send_text(json.dumps(obj, separators=(",", ":"), default=str)), timeout=10)

    async def receive():
        try:
            while True:
                msg = json.loads(await sock.receive_text())
                k = msg.get("type")
                if k == "pong":
                    link.pong(int(msg.get("id", -1)))
                elif k == "hello":
                    state["last_seq"] = int(msg.get("last_seq") or 0)
                    state["hello"].set()
                elif k == "vack":
                    link.video_sent_at = None
                elif k == "video":
                    wish["streams"] = [s for s in msg.get("streams", []) if s in STREAMS]
                elif k == "pin":
                    link.pinned = msg.get("level") or None
        except (WebSocketDisconnect, RuntimeError, ValueError, asyncio.CancelledError):
            pass
        finally:
            alive["ok"] = False

    rx = asyncio.create_task(receive())
    cam = console.camera
    try:
        try:
            await asyncio.wait_for(state["hello"].wait(), timeout=5)
        except asyncio.TimeoutError:
            pass
        v = console.vehicle
        await send({"type": "snapshot", "srv_t": time.time(), "vehicle": v.snapshot(),
                    "track": v.track_since(0, 3000), "history": v.history_list(600),
                    "system": console.system.snapshot(), **console.status(),
                    "events": console.events.since(state["last_seq"], 300), "level": link.level,
                    "host": console.system.snapshot()["hostname"]})
        sent_seq = console.events.last_seq
        last = {"tick": 0.0, "ping": 0.0, "track": time.time(), "status": time.time(), "system": time.time(),
                "video": 0.0}
        track_t = time.time()
        video_seq: dict = {}
        cam_want = None
        while alive["ok"]:
            now = time.time()
            level = link.update()
            p = link.params
            if now - last["ping"] >= 1.0:
                last["ping"] = now
                await send(link.next_ping())
            new_events = console.events.since(sent_seq, 100)
            if new_events:
                sent_seq = new_events[-1]["seq"]
                await send({"type": "events", "events": new_events})
            if now - last["tick"] >= 1.0 / p["tick_hz"]:
                last["tick"] = now
                await send({"type": "tick", "srv_t": now, "level": level, "pinned": link.pinned,
                            "rtt": round(link.rtt_ms) if link.rtt_ms is not None else None,
                            "v": v.snapshot(essential_only=level == "critical"),
                            "progress": console.mission_progress()})
            if now - last["track"] >= p["track_s"]:
                last["track"] = now
                pts = v.track_since(track_t, 2000)
                if pts:
                    track_t = pts[-1][0]
                await send({"type": "track", "points": pts, "flight_no": v.flight_no})
            if now - last["status"] >= p["status_s"]:
                last["status"] = now
                await send({"type": "status", **console.status()})
            if now - last["system"] >= p["system_s"]:
                last["system"] = now
                await send({"type": "system", "system": console.system.snapshot(), "rates": v.rates()})
            # camera: only when the level allows it, one frame in flight at a time
            if cam:
                want = (tuple(wish["streams"]), p["fps"], p["width"], p["quality"]) \
                    if p["fps"] and wish["streams"] else ((), 0, 0, 0)
                if want != cam_want:
                    cam.want(client, list(want[0]), want[1], want[2], want[3])
                    cam_want = want
                if want[0] and link.video_sent_at is None and now - last["video"] >= 1.0 / p["fps"]:
                    for s in want[0]:
                        f = cam.latest(s)
                        if f and f[0] != video_seq.get(s) and now - f[3] < 2.0:
                            video_seq[s] = f[0]
                            name = s.encode()
                            await send(bytes([len(name)]) + name + f[2])
                            link.video_sent_at = time.monotonic()
                            last["video"] = now
                            break
                elif link.video_stall() > 5.0:
                    link.video_sent_at = None        # the ack was lost; try again
            await asyncio.sleep(0.02)
    except (WebSocketDisconnect, RuntimeError, asyncio.TimeoutError, OSError):
        pass
    finally:
        rx.cancel()
        if cam:
            cam.want(client, [], 0, 0)
