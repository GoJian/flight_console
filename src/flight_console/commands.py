"""Arm and disarm from the console (ADR 0002; workspace record 0001, stage C1).

The console never sends MAVLink itself: it asks fc-command (fc_router repo) over a local Unix
socket, and fc-command checks again, sends once and answers with PX4's COMMAND_ACK.

Here:
- **Control**: one page at a time may command. A page takes control; the others are view-only until
  it releases control or has been silent for `control_timeout_s`.
- **Two steps**: `prepare` returns the checks and, when none fails, a one-time token bound to that
  page, its address and the state it showed; `send` needs the token after the operator held the
  button (at least `hold_s`) and within `token_s`, and repeats every check.
- Every request and result is an event with who sent it.
"""
from __future__ import annotations

import json
import secrets
import socket
import threading
import time

OPS = ("arm", "disarm")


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
    def __init__(self, cfg: dict, events, vehicle, router_status, clock=time.time, client=fc_command):
        self.cfg = cfg
        self.enabled = bool(cfg.get("enabled"))
        self.path = str(cfg.get("socket"))
        self.hold_s = float(cfg.get("hold_s", 2.0))
        self.disarm_hold_s = float(cfg.get("disarm_hold_s", 1.0))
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
                "hold_s": self.hold_s, "disarm_hold_s": self.disarm_hold_s, "last": self.last}

    # -- checks ---------------------------------------------------------------------------------
    def checks(self, op: str, client: str) -> list[dict]:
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
        add("On the ground", "ok" if landed == "ON_GROUND" else "fail", str(landed or "unknown"))
        armed = bool(v.get("armed"))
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
        else:
            add("Armed", "ok" if armed else "fail", "armed" if armed else "already disarmed")
        loss = v.get("loss_pct")
        if loss is not None:
            add("FC loss", "ok" if loss < 2 else "warn", f"{loss:.2f} %")
        return out

    def _seen(self) -> dict:
        v = self.vehicle.snapshot()
        return {"armed": bool(v.get("armed")), "mode": v.get("mode"), "landed": v.get("landed")}

    # -- the two steps --------------------------------------------------------------------------
    def prepare(self, op: str, client: str, who: str) -> dict:
        if op not in OPS:
            return {"ok": False, "error": f"unknown command {op}"}
        self.touch(client)
        checks = self.checks(op, client)
        blocked = [c for c in checks if c["state"] == "fail"]
        res = {"ok": not blocked, "op": op, "checks": checks,
               "hold_s": self.hold_s if op == "arm" else self.disarm_hold_s}
        if not blocked:
            tok = secrets.token_urlsafe(16)
            with self.lock:
                now = self.clock()
                self.tokens = {k: t for k, t in self.tokens.items() if now - t["issued"] < self.token_s}
                self.tokens[tok] = {"op": op, "client": client, "who": who, "issued": now, "seen": self._seen()}
            res["token"], res["valid_s"] = tok, self.token_s
        return res

    def send(self, op: str, token: str, client: str, who: str) -> dict:
        with self.lock:
            t = self.tokens.pop(token, None)                    # one use, whatever happens next
        now = self.clock()
        hold = self.hold_s if op == "arm" else self.disarm_hold_s
        err = None
        if t is None:
            err = "no such token (already used, or never issued)"
        elif t["op"] != op or t["client"] != client or t["who"] != who:
            err = "token issued to another page or for another command"
        elif now - t["issued"] > self.token_s:
            err = f"token expired ({now - t['issued']:.0f} s > {self.token_s:.0f} s): check again"
        elif now - t["issued"] < hold * 0.9:
            err = f"button not held long enough ({hold:.0f} s)"
        elif self._seen() != t["seen"]:
            err = f"the drone's state changed since the checks ({t['seen']} -> {self._seen()}): check again"
        if err is None:
            blocked = [c for c in self.checks(op, client) if c["state"] == "fail"]
            if blocked:
                err = "; ".join(f"{c['name']}: {c['text']}" for c in blocked)
        if err:
            self.events.add("command", f"{op} refused for {who}: {err}", "warn")
            res = {"ok": False, "op": op, "error": err}
            self.last = {"op": op, "who": who, "ok": False, "error": err, "t": now}
            return res
        self.events.add("command", f"{op} requested by {who}", "warn")
        try:
            r = self.client(self.path, {"op": op, "who": f"console {who}", "request": secrets.token_hex(6)}, timeout=15.0)
        except (OSError, ValueError) as e:
            r = {"ok": False, "refused": f"fc-command not reachable: {e}"}
        text = (f"{op} accepted by PX4 ({r.get('ack')}), armed={r.get('after', {}).get('armed')}" if r.get("ok")
                else f"{op} not done: {r.get('refused') or r.get('ack') or 'no answer'}"
                + (f" ({'; '.join(r['texts'])})" if r.get("texts") else ""))
        self.events.add("command", f"{text} [{who}]", "info" if r.get("ok") else "warn")
        self.last = {"op": op, "who": who, "ok": bool(r.get("ok")), "text": text, "t": self.clock()}
        return {"ok": bool(r.get("ok")), "op": op, "result": r, "text": text}
