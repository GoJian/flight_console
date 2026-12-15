"""Arm and disarm (ADR 0002, C1), mission upload (ADR 0003, C2), hold/return/land (ADR 0004, C3),
start and continue the mission (ADR 0005, C4).

The console never sends MAVLink itself: it asks fc-command (fc_router repo) over a local Unix
socket, and fc-command checks again, sends once and answers with PX4's COMMAND_ACK.

Here:
- **Control**: one page at a time may command. A page takes control; the others are view-only until
  it releases control or has been silent for `control_timeout_s`.
- **Two steps**: `prepare` returns the checks and, when none fails, a one-time token bound to that
  page, its address and the state it showed; `send` needs the token after the operator held the
  button (at least `hold_s`) and within `token_s`, and repeats every check.
- Every request and result is an event with who sent it.
- **Upload** sends the staged mission (the next flight's); fc-command checks it again, uploads it,
  reads it back and compares. The token is bound to the mission's id and content.
- **Start** (C4) asks fc-command to arm (if needed) and start the mission PX4 holds, which must be the
  next flight's (fc-command reads it back). Needs the operator's tick "the pilot is at the RC, ready
  to take over", a 3 s hold, and the mission shown as on PX4. **Continue** resumes it after Hold.
"""
from __future__ import annotations

import json
import secrets
import socket
import threading
import time

OPS = ("arm", "disarm", "upload", "hold", "return", "land", "start", "continue")
MISSION_MODE = (4, 4)
HOLD_MODE = (4, 3)
# C3: op -> (PX4 main mode, sub mode, name); fc-command has the same table and decides
MODES = {"hold": (4, 3, "Hold"), "return": (4, 5, "Return"), "land": (4, 6, "Land")}


def fc_command(path: str, req: dict, timeout: float = 10.0) -> dict:
    """One JSON line to fc-command and its answer (no import of fc_command: it is another component)."""
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as s:
        s.settimeout(timeout)
        s.connect(path)
        s.sendall((json.dumps(req) + "\n").encode())
        buf = b""
        while not buf.endswith(b"\n"):
            chunk = s.recv(65536)
            if not chunk:
                break
            buf += chunk
    return json.loads(buf)


class CommandControl:
    def __init__(self, cfg: dict, events, vehicle, router_status, clock=time.time, client=fc_command,
                 staged_mission=lambda: None):
        self.cfg = cfg
        self.enabled = bool(cfg.get("enabled"))
        self.path = str(cfg.get("socket"))
        self.hold_s = float(cfg.get("hold_s", 2.0))
        self.disarm_hold_s = float(cfg.get("disarm_hold_s", 1.0))
        self.upload_hold_s = float(cfg.get("upload_hold_s", 1.0))
        self.mode_hold_s = float(cfg.get("mode_hold_s", 0.5))
        self.start_hold_s = float(cfg.get("start_hold_s", 3.0))
        self.continue_hold_s = float(cfg.get("continue_hold_s", 0.5))
        self.start_min_battery_pct = float(cfg.get("start_min_battery_pct", 60))
        self.staged_mission = staged_mission       # () -> {"id", "name", "items", "simulated"} or None
        self.token_s = float(cfg.get("token_s", 10.0))
        self.control_timeout_s = float(cfg.get("control_timeout_s", 10.0))
        self.min_battery_pct = float(cfg.get("min_battery_pct", 30))
        self.events, self.vehicle, self.router_status = events, vehicle, router_status
        self.clock, self.client = clock, client
        self.lock = threading.Lock()
        self.controller: dict | None = None        # {"client", "who", "since", "seen"}
        self.tokens: dict[str, dict] = {}
        self._fc = (0.0, None)
        self.last: dict | None = None

    # -- fc-command -----------------------------------------------------------------------------
    def fc_status(self) -> dict | None:
        now = self.clock()
        if now - self._fc[0] < 1.0:
            return self._fc[1]
        try:
            st = self.client(self.path, {"op": "status"}, timeout=2.0)
        except (OSError, ValueError):
            st = None
        self._fc = (now, st)
        return st

    # -- control --------------------------------------------------------------------------------
    def _expire(self, now):
        c = self.controller
        if c and now - c["seen"] > self.control_timeout_s:
            self.events.add("command", f"control released: {c['who']} silent for {self.control_timeout_s:.0f} s", "warn")
            self.controller = None

    def touch(self, client: str):
        with self.lock:
            now = self.clock()
            self._expire(now)
            if self.controller and self.controller["client"] == client:
                self.controller["seen"] = now

    def take(self, client: str, who: str) -> dict:
        with self.lock:
            now = self.clock()
            self._expire(now)
            c = self.controller
            if c and c["client"] != client:
                return {"ok": False, "error": f"{c['who']} has control (since {time.strftime('%H:%M:%S', time.localtime(c['since']))})"}
            if not c:
                self.controller = {"client": client, "who": who, "since": now, "seen": now}
                self.events.add("command", f"control taken by {who}", "info")
            return {"ok": True}

    def release(self, client: str, who: str) -> dict:
        with self.lock:
            if self.controller and self.controller["client"] == client:
                self.controller = None
                self.tokens.clear()
                self.events.add("command", f"control released by {who}", "info")
            return {"ok": True}

    def status(self, client: str | None = None) -> dict:
        self.touch(client) if client else None
        with self.lock:
            self._expire(self.clock())
            c = self.controller
        fc = self.fc_status()
        return {"enabled": self.enabled, "fc_command": fc is not None, "fc_enabled": bool(fc and fc.get("enabled")),
                "controller": c and {"who": c["who"], "since": c["since"], "mine": c["client"] == client},
                "hold_s": self.hold_s, "disarm_hold_s": self.disarm_hold_s, "upload_hold_s": self.upload_hold_s,
                "fc_missions": bool(fc and fc.get("missions")), "px4_mission": fc and fc.get("px4_mission"),
                "fc_modes": bool(fc and fc.get("modes")), "mode_hold_s": self.mode_hold_s,
                "fc_start": bool(fc and fc.get("start")), "start_hold_s": self.start_hold_s,
                "continue_hold_s": self.continue_hold_s, "px4_mode": fc and fc.get("px4_mode"),
                "last": self.last}

    def hold_for(self, op: str) -> float:
        if op == "start":
            return self.start_hold_s
        if op in MODES or op == "continue":
            return self.mode_hold_s
        return {"arm": self.hold_s, "disarm": self.disarm_hold_s}.get(op, self.upload_hold_s)

    # -- checks ---------------------------------------------------------------------------------
    def checks(self, op: str, client: str, pilot_ready: bool = False) -> list[dict]:
        """[{name, state: ok|warn|fail, text}]: any 'fail' blocks the command."""
        v = self.vehicle.snapshot()             # hb_age, link_ok, loss_pct are computed here, not stored in .v
        fc = self.fc_status()
        router = self.router_status()
        out = []

        def add(name, state, text):
            out.append({"name": name, "state": state, "text": text})

        with self.lock:
            c = self.controller
        add("Control", "ok" if c and c["client"] == client else "fail",
            "this page has control" if c and c["client"] == client else "take control first")
        add("Console commands", "ok" if self.enabled else "fail",
            "enabled" if self.enabled else "not enabled in the console config (commands.enabled)")
        if fc is None:
            add("fc-command", "fail", "not running (the command service sends to PX4)")
        elif op == "upload":
            add("fc-command", "ok" if fc.get("missions") else "fail",
                "running, mission upload enabled" if fc.get("missions") else "running, but started without --missions")
        elif op in ("start", "continue"):
            add("fc-command", "ok" if fc.get("start") else "fail",
                "running, mission start enabled" if fc.get("start") else "running, but started without --start")
        elif op in MODES:
            add("fc-command", "ok" if fc.get("modes") else "fail",
                "running, hold/return/land enabled" if fc.get("modes") else "running, but started without --modes")
        else:
            add("fc-command", "ok" if fc.get("enabled") else "fail",
                "running, commands enabled" if fc.get("enabled") else "running, but started without --enable")
        if router is None:
            add("Router", "fail", "no fc_router: nothing can reach PX4")
        else:
            st = router.get("state")
            good = router.get("fresh") and st == "running"
            add("Router", "ok" if good else "fail", "transmitting to PX4" if good else f"{st} (commands may not reach PX4)")
        hb = v.get("hb_age")
        add("PX4 link", "ok" if hb is not None and hb < 2 and v.get("link_ok") else "fail",
            f"heartbeat {hb:.1f} s ago" if hb is not None else "no heartbeat")
        landed = v.get("landed")
        armed = bool(v.get("armed"))
        if op in ("start", "continue"):
            self._mission_checks(op, add, v, fc, armed, landed, pilot_ready)
            loss = v.get("loss_pct")
            if loss is not None:
                add("FC loss", "ok" if loss < 2 else "warn", f"{loss:.2f} %")
            return out
        if op in MODES:
            main, sub, name = MODES[op]
            add("Armed", "ok" if armed else "fail", f"armed, {str(landed or 'unknown').lower().replace('_', ' ')}"
                if armed else "not armed (for a flying drone)")
            cur = fc and fc.get("px4_mode")
            add("Mode", "fail" if cur and tuple(cur) == (main, sub) else "ok",
                f"already in {name}" if cur and tuple(cur) == (main, sub) else f"{v.get('mode') or 'unknown'} -> {name}")
            rc = fc and (fc.get("vehicle") or {}).get("rc_ok")
            add("RC transmitter", "ok" if rc else "warn",
                "received: the pilot's mode switch wins" if rc else "not received (that is when these matter)")
            loss = v.get("loss_pct")
            if loss is not None:
                add("FC loss", "ok" if loss < 2 else "warn", f"{loss:.2f} %")
            return out
        add("On the ground", "ok" if landed == "ON_GROUND" else "fail", str(landed or "unknown"))
        if op == "arm":
            add("Disarmed", "ok" if not armed else "fail", "disarmed" if not armed else "already armed")
            rc = fc and (fc.get("vehicle") or {}).get("rc_ok")
            need_rc = bool(fc and fc.get("require_rc", True))
            add("RC transmitter", "ok" if rc else ("fail" if need_rc else "warn"),
                "received by PX4 (kill switch and mode switch work)" if rc else "not received: the pilot could not take over")
            pct = v.get("bat_pct")
            if pct is None:
                add("Battery", "warn", "unknown (PX4 reports no battery)")
            else:
                add("Battery", "ok" if pct >= self.min_battery_pct else "fail", f"{pct:.0f} % (minimum {self.min_battery_pct:.0f} %)")
            add("Mode", "ok", str(v.get("mode") or "unknown"))
            fix = v.get("gps_fix") or 0
            add("GPS / EKF", "ok" if fix >= 3 and v.get("ekf_ok") else "warn",
                f"fix {fix}, {v.get('sats') or 0} satellites, EKF {'ok' if v.get('ekf_ok') else 'not ok'} (PX4 decides)")
        elif op == "disarm":
            add("Armed", "ok" if armed else "fail", "armed" if armed else "already disarmed")
        else:
            add("Disarmed", "ok" if not armed else "fail", "disarmed" if not armed else "upload only while disarmed")
            m = self.staged_mission()
            if not m:
                add("Mission", "fail", "no mission for the next flight (stage one in Missions)")
            else:
                add("Mission", "ok", f"{m['name']} ({len(m['items'])} items)")
                add("Simulated", "ok" if m.get("simulated") else "warn",
                    "flown in the simulator" if m.get("simulated") else "not flown in the simulator")
                if fc is not None:
                    try:
                        chk = self.client(self.path, {"op": "check_mission", "items": m["items"]}, timeout=5.0)
                    except (OSError, ValueError) as e:
                        chk = {"ok": False, "problems": [f"fc-command not reachable: {e}"]}
                    probs = chk.get("problems") or []
                    add("fc-command checks", "ok" if chk.get("ok") else "fail",
                        "pass (items, altitude, distance from the drone, speed)" if chk.get("ok")
                        else "; ".join(probs[:4]) + (f" (+{len(probs) - 4} more)" if len(probs) > 4 else ""))
        loss = v.get("loss_pct")
        if loss is not None:
            add("FC loss", "ok" if loss < 2 else "warn", f"{loss:.2f} %")
        return out

    def _mission_checks(self, op, add, v, fc, armed, landed, pilot_ready):
        """C4: what the page shows before Start / Continue. fc-command checks again and reads PX4's
        mission back; these are for the operator, and any 'fail' blocks the button."""
        m = self.staged_mission()
        on_px4 = fc and fc.get("px4_mission")
        if not m:
            add("Mission", "fail", "no mission for the next flight")
        else:
            same = bool(on_px4 and on_px4.get("id") == m["id"])
            add("Mission on PX4", "ok" if same else "fail",
                f"{m['name']}: uploaded and read back by the console" if same
                else "PX4 does not hold the next flight's mission: upload it first")
        cur = fc and fc.get("px4_mode")
        cur = tuple(cur) if cur else None
        if op == "continue":
            add("In the air", "ok" if armed and landed == "IN_AIR" else "fail",
                "armed, in the air" if armed and landed == "IN_AIR" else "continue is for a flying drone in Hold")
            add("Mode", "ok" if cur == HOLD_MODE else "fail",
                "Hold -> Mission" if cur == HOLD_MODE else f"{v.get('mode') or 'unknown'}: continue only from Hold")
            return
        add("On the ground", "ok" if landed == "ON_GROUND" else "fail", str(landed or "unknown"))
        add("Mode", "fail" if cur == MISSION_MODE else "ok",
            "already in Mission" if cur == MISSION_MODE else f"{v.get('mode') or 'unknown'} -> Mission")
        rc = fc and (fc.get("vehicle") or {}).get("rc_ok")
        need_rc = bool(fc and fc.get("require_rc", True))
        add("RC transmitter", "ok" if rc else ("fail" if need_rc else "warn"),
            "received by PX4: the pilot can take over" if rc else "not received: the pilot could not take over")
        add("Pilot ready", "ok" if pilot_ready else "fail",
            "the operator confirms the pilot is at the RC, ready" if pilot_ready
            else "tick: the pilot is at the RC, ready to take over")
        pct = v.get("bat_pct")
        add("Battery", "fail" if pct is None or pct < self.start_min_battery_pct else "ok",
            "unknown (PX4 reports no battery)" if pct is None
            else f"{pct:.0f} % (at least {self.start_min_battery_pct:.0f} % to start)"
            + (f"; simulated {m['energy_wh']:.1f} Wh" if m and m.get("energy_wh") else ""))
        fix = v.get("gps_fix") or 0
        add("GPS", "ok" if fix >= 3 else "fail", f"fix {fix}, {v.get('sats') or 0} satellites")
        add("Take-off point", "ok", "fc-command checks the drone is within 15 m of the mission's take-off")

    def _seen(self, op: str = "") -> dict:
        v = self.vehicle.snapshot()
        seen = {"armed": bool(v.get("armed")), "mode": v.get("mode")}
        if op not in MODES and op != "continue":    # in flight, landed changes with take-off: not bound
            seen["landed"] = v.get("landed")
        if op in ("upload", "start", "continue"):
            m = self.staged_mission()
            seen["mission"] = m and (m["id"], json.dumps(m["items"], sort_keys=True))
        return seen

    # -- the two steps --------------------------------------------------------------------------
    def prepare(self, op: str, client: str, who: str, pilot_ready: bool = False) -> dict:
        if op not in OPS:
            return {"ok": False, "error": f"unknown command {op}"}
        self.touch(client)
        checks = self.checks(op, client, pilot_ready)
        blocked = [c for c in checks if c["state"] == "fail"]
        res = {"ok": not blocked, "op": op, "checks": checks,
               "hold_s": self.hold_for(op)}
        if not blocked:
            tok = secrets.token_urlsafe(16)
            with self.lock:
                now = self.clock()
                self.tokens = {k: t for k, t in self.tokens.items() if now - t["issued"] < self.token_s}
                self.tokens[tok] = {"op": op, "client": client, "who": who, "issued": now, "seen": self._seen(op),
                                    "pilot_ready": pilot_ready}
            res["token"], res["valid_s"] = tok, self.token_s
        return res

    def send(self, op: str, token: str, client: str, who: str, pilot_ready: bool = False) -> dict:
        with self.lock:
            t = self.tokens.pop(token, None)                    # one use, whatever happens next
        now = self.clock()
        hold = self.hold_for(op)
        err = None
        if t is None:
            err = "no such token (already used, or never issued)"
        elif t["op"] != op or t["client"] != client or t["who"] != who:
            err = "token issued to another page or for another command"
        elif now - t["issued"] > self.token_s:
            err = f"token expired ({now - t['issued']:.0f} s > {self.token_s:.0f} s): check again"
        elif op == "start" and not (pilot_ready and t.get("pilot_ready")):
            err = "the pilot-ready tick was cleared: check again"
        elif now - t["issued"] < hold * 0.9:
            err = f"button not held long enough ({hold:.0f} s)"
        elif self._seen(op) != t["seen"]:
            now_seen = self._seen(op)
            what = ("the mission changed" if t["seen"].get("mission") != now_seen.get("mission")
                    else f"the drone's state changed ({t['seen']} -> {now_seen})")
            err = f"{what} since the checks: check again"
        if err is None:
            blocked = [c for c in self.checks(op, client, pilot_ready) if c["state"] == "fail"]
            if blocked:
                err = "; ".join(f"{c['name']}: {c['text']}" for c in blocked)
        if err:
            self.events.add("command", f"{op} refused for {who}: {err}", "warn")
            res = {"ok": False, "op": op, "error": err}
            self.last = {"op": op, "who": who, "ok": False, "error": err, "t": now}
            return res
        self.events.add("command", f"{op} requested by {who}", "warn")
        req = {"op": op, "who": f"console {who}", "request": secrets.token_hex(6)}
        m = None
        if op == "upload":
            m = self.staged_mission()
            req.update(op="upload_mission", items=m["items"], mission={"id": m["id"], "name": m["name"]})
        elif op in ("start", "continue"):
            m = self.staged_mission()
            req.update(op=f"{op}_mission", items=m["items"])
            if op == "start":
                req["mission"] = {"id": m["id"], "name": m["name"]}
        try:
            r = self.client(self.path, req, timeout={"upload": 90.0, "start": 60.0, "continue": 40.0}.get(op, 15.0))
        except (OSError, ValueError) as e:
            r = {"ok": False, "refused": f"fc-command not reachable: {e}"}
        self._fc = (0.0, None)                      # its status changed: the next status asks again
        if op in MODES:
            name = MODES[op][2]
            text = (f"{name}: PX4 accepted ({r.get('ack')}) and is in {r.get('mode')}" if r.get("ok")
                    else f"{name} not done: {r.get('refused') or r.get('note') or r.get('ack') or 'no answer'}")
        elif op == "start":
            steps = ", ".join(f"{s['step']} {s.get('ack') or 'no answer'}" for s in r.get("steps") or [])
            text = (f"mission {m['name']} started: {steps}; PX4 in Mission" if r.get("ok")
                    else f"start not done: {r.get('refused') or steps or 'no answer'}"
                    + (f" ({r['note']})" if r.get("note") else ""))
        elif op == "continue":
            text = (f"mission continued: PX4 accepted ({r.get('ack')}) and is in Mission" if r.get("ok")
                    else f"continue not done: {r.get('refused') or r.get('note') or r.get('ack') or 'no answer'}")
        elif op == "upload":
            up = r.get("upload") or {}
            text = (f"mission {m['name']} uploaded to PX4 and read back the same ({r.get('count')} items, "
                    f"{up.get('seconds')} s)" if r.get("ok")
                    else f"upload not done: {r.get('refused') or r.get('error') or up.get('result') or 'no answer'}"
                    + (f"; read back differs: {'; '.join(r['readback'][:3])}" if isinstance(r.get("readback"), list) else ""))
        else:
            text = (f"{op} accepted by PX4 ({r.get('ack')}), armed={r.get('after', {}).get('armed')}" if r.get("ok")
                    else f"{op} not done: {r.get('refused') or r.get('ack') or 'no answer'}")
        if r.get("texts"):
            text += f" ({'; '.join(r['texts'])})"
        self.events.add("command", f"{text} [{who}]", "info" if r.get("ok") else "warn")
        self.last = {"op": op, "who": who, "ok": bool(r.get("ok")), "text": text, "t": self.clock()}
        return {"ok": bool(r.get("ok")), "op": op, "result": r, "text": text}
