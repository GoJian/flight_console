"""The console's event log: one sequence for every component, so a reconnecting browser asks for
"everything after N". Each event has a channel for the Events panel's tabs:

  flight  PX4's messages, arm/disarm, the flight controller link, console commands to PX4, and the
          console's own reading of the flight (vehicle.FlightWatch: modes, take-off, GPS, EKF, ...)
  guard   vsa_guard: rule violations and clears (many: a circular buffer, in memory and on disk)
  system  everything else: recorder, camera, live map, AeroSLAM, sessions, missions, the console

Kept in memory (system/flight: last 2000; guard: last 500) and appended to
~/Flight_Data/console/events.jsonl; guard events go to guard_events.jsonl instead, which is rotated
at guard_max_bytes (one older file kept), so a chattering rule cannot fill the disk."""
from __future__ import annotations

import json
import os
import threading
import time
from collections import deque
from pathlib import Path

LEVELS = ("debug", "info", "notice", "warning", "error", "critical")
CHANNELS = ("flight", "guard", "system")
FLIGHT_SOURCES = {"px4", "fc", "command", "flight"}


def channel(source: str) -> str:
    if source == "guard":
        return "guard"
    return "flight" if source in FLIGHT_SOURCES else "system"


class EventLog:
    def __init__(self, path: Path | None = None, keep: int = 2000, guard_keep: int = 500,
                 guard_max_bytes: int = 1_000_000):
        self._lock = threading.Lock()
        self._items: deque = deque(maxlen=keep)
        self._guard: deque = deque(maxlen=guard_keep)
        self._seq = 0
        self._path = path
        self._guard_path = path.with_name("guard_events.jsonl") if path else None
        self.guard_max_bytes = guard_max_bytes
        self._listeners: list = []
        self._load_tail(keep, guard_keep)

    def _load_tail(self, keep: int, guard_keep: int) -> None:
        """The last events from disk, so the panel is not empty after a restart. Each run counts its
        own seq from 1, so they are numbered afresh here (old order kept)."""
        want = {"guard": min(guard_keep, 100), "other": min(keep, 300)}
        got: dict = {"guard": [], "other": []}
        # the main log may still hold guard lines from before they had their own file: read up to
        # 3 MB back, and keep the last few of each kind
        for path in (self._path, self._guard_path):
            if not path or not path.exists():
                continue
            try:
                with open(path, "rb") as fh:
                    start = max(0, fh.seek(0, 2) - 3_000_000)
                    fh.seek(start)
                    lines = fh.read().splitlines()
            except OSError:
                continue
            for ln in lines[1:] if start else lines:              # drop a line cut in half
                try:
                    e = json.loads(ln)
                    e["ch"] = channel(str(e.get("source", "")))
                except (ValueError, TypeError, AttributeError):
                    continue
                got["guard" if e["ch"] == "guard" else "other"].append(e)
        old = got["guard"][-want["guard"]:] + got["other"][-want["other"]:]
        for e in sorted(old, key=lambda e: e.get("t", 0)):
            self._seq += 1
            e["seq"] = self._seq
            (self._guard if e["ch"] == "guard" else self._items).append(e)

    def add(self, source: str, text: str, level: str = "info", **extra) -> dict:
        ch = channel(source)
        with self._lock:
            self._seq += 1
            ev = {"seq": self._seq, "t": time.time(), "source": source, "level": level, "text": text, "ch": ch}
            ev.update(extra)
            (self._guard if ch == "guard" else self._items).append(ev)
            listeners = list(self._listeners)
            path = self._guard_path if ch == "guard" else self._path
            if path:
                try:
                    if ch == "guard" and path.exists() and path.stat().st_size > self.guard_max_bytes:
                        os.replace(path, path.with_name(path.name + ".1"))
                    with open(path, "a") as fh:
                        fh.write(json.dumps(ev) + "\n")
                except OSError:
                    pass
        for cb in listeners:
            try:
                cb(ev)
            except Exception:   # noqa: BLE001 - a listener must not break logging
                pass
        return ev

    def since(self, seq: int, limit: int = 500) -> list[dict]:
        """Events after seq, oldest first. Guard events get at most half the limit, so a chattering
        rule never pushes the flight and system events out of a reconnecting page."""
        with self._lock:
            other = [e for e in self._items if e["seq"] > seq]
            guard = [e for e in self._guard if e["seq"] > seq]
        g = guard[-(limit // 2):]
        o = other[-(limit - len(g)):]
        return sorted(o + g, key=lambda e: e["seq"])

    @property
    def last_seq(self) -> int:
        return self._seq

    def subscribe(self, cb) -> None:
        with self._lock:
            self._listeners.append(cb)
