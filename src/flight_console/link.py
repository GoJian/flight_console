"""Per-browser link quality and what to send at each level (ADR 0001 §4).

The server pings every second; the round trip time (smoothed) and whether the last camera
frame has been acknowledged decide the level. Down is immediate, up needs `UPGRADE_HOLD_S` of
good link. The browser may pin a level."""
from __future__ import annotations

import time

LEVELS = ("full", "reduced", "telemetry", "critical")
UPGRADE_HOLD_S = 5.0

#            telemetry Hz, video fps, video width, JPEG quality, track every s, status every s, system every s
PARAMS = {
    "full":      {"tick_hz": 10, "fps": 10, "width": 640, "quality": 60, "track_s": 1, "status_s": 1, "system_s": 2},
    "reduced":   {"tick_hz": 4, "fps": 2, "width": 320, "quality": 45, "track_s": 2, "status_s": 2, "system_s": 5},
    "telemetry": {"tick_hz": 2, "fps": 0, "width": 0, "quality": 0, "track_s": 4, "status_s": 4, "system_s": 10},
    "critical":  {"tick_hz": 1, "fps": 0, "width": 0, "quality": 0, "track_s": 15, "status_s": 10, "system_s": 30},
}


def level_for(rtt_ms: float | None, video_stall_s: float) -> str:
    if rtt_ms is None:
        return "telemetry"
    if rtt_ms < 250 and video_stall_s < 1.5:
        return "full"
    if rtt_ms < 600 and video_stall_s < 4.0:
        return "reduced"
    if rtt_ms < 2000:
        return "telemetry"
    return "critical"


class LinkState:
    def __init__(self):
        self.rtt_ms: float | None = None
        self.level = "reduced"             # the first unanswered or slow ping lowers it at once
        self.pinned: str | None = None
        self._better_since: float | None = None
        self._pings: dict = {}
        self._ping_id = 0
        self.video_sent_at: float | None = None    # a frame is waiting for its ack
        self.lost_pings = 0

    def next_ping(self) -> dict:
        now = time.monotonic()
        self._ping_id += 1
        self._pings[self._ping_id] = now
        # unanswered pings older than 3 s count as a 3 s round trip
        for pid, t in list(self._pings.items()):
            if now - t > 3.0:
                del self._pings[pid]
                self.lost_pings += 1
                self._sample(3000.0)
        return {"type": "ping", "id": self._ping_id}

    def pong(self, pid: int) -> None:
        t = self._pings.pop(pid, None)
        if t is not None:
            self._sample((time.monotonic() - t) * 1000)

    def _sample(self, ms: float) -> None:
        # rises fast, falls slowly: a bad link is believed at once
        if self.rtt_ms is None:
            self.rtt_ms = ms
        elif ms > self.rtt_ms:
            self.rtt_ms = 0.5 * self.rtt_ms + 0.5 * ms
        else:
            self.rtt_ms = 0.8 * self.rtt_ms + 0.2 * ms

    def video_stall(self) -> float:
        return time.monotonic() - self.video_sent_at if self.video_sent_at else 0.0

    def update(self) -> str:
        if self.pinned in LEVELS:
            self.level = self.pinned
            return self.level
        if self.rtt_ms is None:
            return self.level                  # nothing measured yet
        want = level_for(self.rtt_ms, self.video_stall())
        now = time.monotonic()
        if LEVELS.index(want) > LEVELS.index(self.level):
            self.level, self._better_since = want, None             # worse: at once
        elif LEVELS.index(want) < LEVELS.index(self.level):
            if self._better_since is None:
                self._better_since = now
            elif now - self._better_since >= UPGRADE_HOLD_S:
                self.level = LEVELS[LEVELS.index(self.level) - 1]   # better: one step at a time
                self._better_since = now
        else:
            self._better_since = None
        return self.level

    @property
    def params(self) -> dict:
        return PARAMS[self.level]
