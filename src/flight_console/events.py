"""The console's event log: one sequence for every component, so a reconnecting browser asks for
"everything after N". Kept in memory (last 2000) and appended to ~/Flight_Data/console/events.jsonl."""
from __future__ import annotations

import json
import threading
import time
from collections import deque
from pathlib import Path

LEVELS = ("debug", "info", "notice", "warning", "error", "critical")


class EventLog:
    def __init__(self, path: Path | None = None, keep: int = 2000):
        self._lock = threading.Lock()
        self._items: deque = deque(maxlen=keep)
        self._seq = 0
        self._path = path
        self._listeners: list = []

    def add(self, source: str, text: str, level: str = "info", **extra) -> dict:
        with self._lock:
            self._seq += 1
            ev = {"seq": self._seq, "t": time.time(), "source": source, "level": level, "text": text}
            ev.update(extra)
            self._items.append(ev)
            listeners = list(self._listeners)
        if self._path:
            try:
                with open(self._path, "a") as fh:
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
        with self._lock:
            items = [e for e in self._items if e["seq"] > seq]
        return items[-limit:]

    @property
    def last_seq(self) -> int:
        return self._seq

    def subscribe(self, cb) -> None:
        with self._lock:
            self._listeners.append(cb)
