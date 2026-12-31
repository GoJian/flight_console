"""Restart / power off the drone computer from the console (owner request 2026-12-31).

`systemctl reboot` / `systemctl poweroff`, allowed for this user by a polkit rule naming only
logind's reboot and power-off actions (install_service.sh). Refused while recording or armed. Sends
nothing to the flight controller: PX4 keeps flying on its own, but the console, recorder, guard and
live map stop until the computer is back.
"""
from __future__ import annotations

import subprocess
import threading
from typing import Callable, Optional

ACTIONS = {"reboot": "restart", "poweroff": "power off"}


class Power:
    def __init__(self, run: Callable = subprocess.run, delay_s: float = 2.0):
        self._run, self.delay_s = run, delay_s
        self.pending: Optional[str] = None

    def request(self, action: str, refusal: Optional[str] = None) -> dict:
        if action not in ACTIONS:
            raise ValueError(f"unknown action {action!r}")
        if refusal:
            raise RuntimeError(refusal)
        if self.pending:
            raise RuntimeError(f"already going to {ACTIONS[self.pending]}")
        # checked now (polkit, inhibitors), done after a short delay so the page gets its answer
        r = self._run(["systemctl", action, "--dry-run"], capture_output=True, text=True, timeout=10)
        if r.returncode != 0:
            raise RuntimeError((r.stderr or r.stdout).strip()[-200:] or f"systemctl {action} refused")
        self.pending = action
        t = threading.Timer(self.delay_s, self._go, args=(action,))
        t.daemon = True
        t.start()
        return {"ok": True, "action": action, "in_s": self.delay_s}

    def _go(self, action: str) -> None:
        r = self._run(["systemctl", action], capture_output=True, text=True, timeout=30)
        if r.returncode != 0:
            self.pending = None
