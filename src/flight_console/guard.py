"""Runs `vsa-guard monitor --jsonl` on the console's UDP copy of TELEM2 and keeps its live state.

Advisory only, like vsa_guard itself: nothing here can act on the flight controller. The
enforcement field is reported so the interface can show it; it is "advisory" until a decision
record adds an enforcing path (ADR 0001 §6). The monitor is restarted at each arming (configurable)
so it evaluates the current flight from its start; it is restarted with back-off if it exits.
"""
from __future__ import annotations

import json
import threading
import time

from .proc import Child, clean_env


class Guard:
    def __init__(self, cfg, events, rules=None):
        self.cfg, self.events = cfg, events
        self.rules = rules                       # GuardRules: the file set from the console
        self.exe = str(cfg.workspace / "vsa_guard" / ".venv" / "bin" / "vsa-guard")
        self.port = int(cfg["fc"]["forward"]["vsa_guard"])
        self.rules_file = cfg["vsa_guard"].get("rules")
        self.restart_on_arm = bool(cfg["vsa_guard"]["restart_on_arm"])
        self.child: Child | None = None
        self.wanted = False
        self._lock = threading.Lock()
        self._fails = 0
        self.state = self._empty()

    @staticmethod
    def _empty() -> dict:
        return {"rules": [], "active": [], "samples": 0, "eval_ms": None, "t": None,
                "violations": 0, "enforcement": "advisory", "error": None}

    def start(self, who: str = "") -> dict:
        with self._lock:
            self.wanted = True
            if self.child and self.child.running:
                return self.status()
            argv = [self.exe, "monitor", "--jsonl", "--mavlink", f"udpin:127.0.0.1:{self.port}"]
            rules_file = self.rules.ensure() if self.rules else self.rules_file
            if rules_file:
                argv += ["--rules", str(rules_file)]
            version = self.rules.version() if self.rules else None
            self.state = self._empty()
            self.child = Child("vsa-guard", argv, env=clean_env(), on_line=self._line, on_exit=self._exit)
            self.child.start()
        self.events.add("guard", "monitor started" + (f" (by {who})" if who else "")
                        + (f", rules v{version}" if version else ""), "info")
        self.state["rules_version"] = version
        return self.status()

    def stop(self, who: str = "") -> dict:
        with self._lock:
            self.wanted = False
            child = self.child
        if child and child.running:
            child.stop(timeout=10.0)
            self.events.add("guard", "monitor stopped" + (f" (by {who})" if who else ""), "info")
        return self.status()

    def restart(self, who: str = "") -> dict:
        with self._lock:
            child = self.child
            self.wanted = False            # suppress the auto-restart of _exit
        if child and child.running:
            child.stop(timeout=10.0)
        return self.start(who)

    def on_arm(self, armed: bool) -> None:
        if armed and self.restart_on_arm and self.wanted:
            threading.Thread(target=self.restart, kwargs={"who": "arming"}, daemon=True).start()

    def _line(self, line: str) -> None:
        try:
            msg = json.loads(line)
        except ValueError:
            return                                  # warnings from libraries
        kind, st = msg.get("type"), self.state
        if kind == "start":
            st["rules"] = [{"text": r["text"], "tier": r.get("tier"), "tag": None, "evaluated": None,
                            "checks": f"{r.get('metric')} {r.get('operator')} {r.get('value')}",
                            "violated_now": False, "violation_count": 0} for r in msg.get("rules", [])]
            st["error"] = None
            self._fails = 0
        elif kind == "status":
            checks = {r["text"]: r.get("checks") for r in st["rules"]}      # from the start message
            for r in msg["rules"]:
                r.setdefault("checks", checks.get(r["text"]))
            st.update(rules=msg["rules"], active=msg["active"], samples=msg["samples"],
                      eval_ms=msg["eval_ms"], t=msg["t"], window_s=msg.get("window_s"))
        elif kind == "violation":
            st["violations"] += 1
            self.events.add("guard", f"violation: {self._text(msg['tag'])}", "warning", tag=msg["tag"])
        elif kind == "cleared":
            self.events.add("guard", f"cleared: {self._text(msg['tag'])}", "info", tag=msg["tag"])

    def _text(self, tag: str) -> str:
        for r in self.state["rules"]:
            if r.get("tag") == tag:
                return f"{r['text']} [{tag}]"
        return tag

    def _exit(self, rc: int) -> None:
        if not self.wanted:
            return
        self._fails += 1
        tail = " | ".join(list(self.child.tail)[-2:]) if self.child else ""
        self.state["error"] = f"monitor exited ({rc}): {tail}"[:300]
        self.events.add("guard", self.state["error"], "error")
        delay = min(2 ** self._fails, 30)
        def later():
            time.sleep(delay)
            if self.wanted and not (self.child and self.child.running):
                self.start("auto-restart")
        threading.Thread(target=later, daemon=True).start()

    def status(self) -> dict:
        st = dict(self.state)
        st["running"] = bool(self.child and self.child.running)
        st["wanted"] = self.wanted
        st["age"] = round(time.time() - st["t"], 1) if st["t"] else None
        return st
