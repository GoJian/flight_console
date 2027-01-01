"""Landing monitor: the downward rangefinder and the optical flow sensor watch the approach to the
ground (owner request 2027-01-01). Advisory only: it warns in the console and logs events; it sends
nothing to PX4 (acting on it would be a command path: decision record, SITL, sign-off first).

Checks while armed and in the air below the profile's height (landing gear height, AGL):
descent rate near the ground, sideways drift (flow ground speed), surface texture (flow quality),
an uneven surface or something under the drone (rangefinder jitter / jumps), and lost sensors. The
indoor profile also watches texture at any height within the rangefinder's range (flow holds the
position indoors). At touchdown it says how the landing went.

Profiles: indoor (default) and outdoor; "auto" follows the live map's lidar (state.json
"environment") and falls back to indoor.
"""
from __future__ import annotations

import math
from collections import deque
from typing import Callable, Optional

PROFILES = {
    "indoor": {
        "active_below_m": 1.5,
        "descent": [[1.0, 0.5], [0.5, 0.3]],     # [below this height m, caution above this m/s]
        "drift": [0.5, 0.2],                     # below 0.5 m, caution above 0.2 m/s
        "jitter_m": 0.05,                        # rangefinder scatter / jump: uneven, or something below
        "texture_pct": 25,                       # flow quality below this for texture_s: poor texture
        "texture_all_heights": True,
    },
    "outdoor": {
        "active_below_m": 3.0,
        "descent": [[3.0, 1.5], [1.0, 0.7]],
        "drift": [1.0, 0.5],
        "jitter_m": 0.10,
        "texture_pct": 25,
        "texture_all_heights": False,
    },
}
TEXTURE_S = 1.0          # quality low this long before it counts
HOLD_S = 0.5             # a caution holds this long before it is logged
CLEAR_S = 2.0            # and is gone this long before it can be logged again
STALE_S = 1.0
WINDOW_S = 1.0           # descent rate and jitter from the last second of heights
SPEED_S = 0.5            # flow speed averaged over this


class LandingMonitor:
    def __init__(self, profile: str = "auto", profiles: Optional[dict] = None,
                 environment: Callable[[], Optional[str]] = lambda: None):
        self.choice = profile
        self.profiles = {k: dict(v) for k, v in PROFILES.items()}
        for k, v in (profiles or {}).items():
            self.profiles.setdefault(k, {}).update(v)
        self.environment = environment
        self.env: Optional[str] = None
        self.h: deque = deque()            # (t, agl)
        self.spd: deque = deque()          # (t, flow ground speed m/s)
        self.q_low_since: Optional[float] = None
        self.t_range = self.t_flow = None
        self.armed = False
        self.landed: Optional[str] = None
        self.active = False
        self.reasons: list = []
        self._seen: dict = {}              # reason key -> [first seen, last seen, logged]
        self.out: list = []                # (text, level)
        self.approach: Optional[dict] = None   # worst values while landing, for the touchdown summary
        self.last = {}

    # ---- profile
    def profile(self) -> str:
        if self.choice in self.profiles:
            return self.choice
        return self.env if self.env in self.profiles else "indoor"

    def p(self) -> dict:
        return self.profiles[self.profile()]

    # ---- inputs
    def range(self, agl: float, t: float) -> None:
        self.t_range = t
        self.h.append((t, agl))
        while self.h and t - self.h[0][0] > WINDOW_S:
            self.h.popleft()

    def flow(self, m, range_m: Optional[float], t: float) -> None:
        self.t_flow = t
        q = round(100 * m.quality / 255)
        self.q_low_since = (self.q_low_since or t) if q < self.p()["texture_pct"] else None
        dt = m.integration_time_us * 1e-6
        if dt <= 0 or range_m is None:
            return
        gx, gy = m.integrated_xgyro, m.integrated_ygyro
        comp = math.isfinite(gx) and math.isfinite(gy)
        wx = (m.integrated_x - (gx if comp else 0.0)) / dt       # sliding, not tilting
        wy = (m.integrated_y - (gy if comp else 0.0)) / dt
        if q >= self.p()["texture_pct"]:
            self.spd.append((t, math.hypot(wx, wy) * range_m))
        while self.spd and t - self.spd[0][0] > SPEED_S:
            self.spd.popleft()

    def state(self, armed: bool, landed: Optional[str]) -> None:
        self.armed, self.landed = armed, landed

    # ---- derived
    def descent(self) -> Optional[float]:
        if len(self.h) < 4 or self.h[-1][0] - self.h[0][0] < 0.4:
            return None
        t0 = self.h[0][0]
        ts = [t - t0 for t, _ in self.h]; hs = [h for _, h in self.h]
        n = len(ts); mt, mh = sum(ts) / n, sum(hs) / n
        var = sum((x - mt) ** 2 for x in ts)
        slope = sum((x - mt) * (y - mh) for x, y in zip(ts, hs)) / var if var else 0.0
        # jumps between readings (second difference): smooth changes of descent rate (levelling
        # off, touching down) stay small at 10 Hz, a step onto or off an object does not
        self._resid = max((abs(hs[i + 1] - 2 * hs[i] + hs[i - 1]) for i in range(1, n - 1)), default=0.0)
        return round(-slope, 2)

    def speed(self) -> Optional[float]:
        return round(sum(s for _, s in self.spd) / len(self.spd), 2) if self.spd else None

    # ---- evaluation (called a few times a second)
    def evaluate(self, agl: Optional[float], flow_q: Optional[int], t: float) -> dict:
        try:
            self.env = self.environment()
        except Exception:                        # noqa: BLE001 - a missing live map is not an error
            self.env = None
        p = self.p()
        air = self.armed and self.landed != "ON_GROUND"
        range_ok = self.t_range is not None and t - self.t_range < STALE_S
        flow_ok = self.t_flow is not None and t - self.t_flow < STALE_S
        low = air and agl is not None and range_ok and agl < p["active_below_m"]
        self._resid = 0.0
        dsc, spd = self.descent(), self.speed()
        reasons = {}
        if air and not range_ok and self.t_range is not None:
            reasons["range"] = "rangefinder lost"
        if low or (air and p["texture_all_heights"]):
            if not flow_ok and self.t_flow is not None:
                reasons["flow"] = "flow sensor lost"
            elif self.q_low_since is not None and t - self.q_low_since >= TEXTURE_S:
                reasons["texture"] = f"poor texture: flow {flow_q} %"
        if low:
            for below, lim in sorted(p["descent"], key=lambda x: x[0]):
                if agl < below:
                    if dsc is not None and dsc > lim:
                        reasons["descent"] = f"descending {dsc:.2f} m/s at {agl:.1f} m (limit {lim})"
                    break
            below, lim = p["drift"]
            if agl < below and spd is not None and spd > lim:
                reasons["drift"] = f"drifting {spd:.2f} m/s at {agl:.1f} m (limit {lim})"
            if self._resid > p["jitter_m"]:
                reasons["surface"] = f"uneven surface or something below ({self._resid * 100:.0f} cm)"
        self.active = bool(low)
        self._log(reasons, agl, t)
        self.reasons = list(reasons.values())
        if low:
            a = self.approach or {"max_descent": 0.0, "max_drift": 0.0, "min_texture": 100, "max_jitter": 0.0}
            a["max_descent"] = max(a["max_descent"], dsc or 0.0)
            a["max_drift"] = max(a["max_drift"], spd or 0.0) if agl < 0.5 else a["max_drift"]
            a["min_texture"] = min(a["min_texture"], flow_q if flow_q is not None else 100)
            a["max_jitter"] = max(a["max_jitter"], self._resid)
            a["touch_descent"], a["touch_drift"] = dsc, spd
            self.approach = a
        self.last = {"active": self.active, "state": ("CAUTION" if reasons else "OK") if (low or reasons) else None,
                     "reasons": self.reasons, "profile": self.profile(), "environment": self.env,
                     "descent": dsc, "speed": spd}
        return self.last

    def _log(self, reasons: dict, agl, t: float) -> None:
        for k, text in reasons.items():
            s = self._seen.setdefault(k, [t, t, False])
            if t - s[1] > CLEAR_S:                 # gone long enough: a new episode
                s[:] = [t, t, False]
            s[1] = t
            if not s[2] and t - s[0] >= HOLD_S:
                s[2] = True
                self.out.append((f"landing caution: {text}", "warning"))

    def touchdown(self) -> None:
        """PX4 says landed: how the landing went (only after the monitor was active)."""
        a, self.approach = self.approach, None
        if not a:
            return
        d, s = a.get("touch_descent"), a.get("touch_drift")
        parts = [f"{d:.2f} m/s down" if d is not None else "descent --",
                 f"{s:.2f} m/s drift" if s is not None else "drift --",
                 f"texture {a['min_texture']} % (lowest)",
                 "surface even" if a["max_jitter"] <= self.p()["jitter_m"] else f"surface uneven ({a['max_jitter'] * 100:.0f} cm)"]
        self.out.append((f"landing summary ({self.profile()}): " + ", ".join(parts)
                         + f"; fastest descent below {self.p()['active_below_m']} m {a['max_descent']:.2f} m/s", "notice"))
