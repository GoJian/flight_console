"""Mission progress for the next flight's mission, as the simulator shows it.

Ported from mission_simulator web/lib/mission-progress.js (same states, same numbers): which
waypoint PX4 is flying to (MISSION_CURRENT's item number mapped back to plan waypoints through the
items of the .plan this console exports), distance and time to it and to the end of the route, % of
the route done, flight time and distance flown. Times use each leg's planned speed plus braking at
stops (MPC_ACC_HOR 3 m/s², the X650's).

PX4 holds whatever mission QGroundControl uploaded; when its item count differs from the .plan's,
`mismatch` says so instead of guessing.
"""
from __future__ import annotations

import json
import math
import re
import time

MAX_STEP_M = 50.0
ACC_HOR = 3.0
R = 6371000.0


def leg_distance(a: dict, b: dict) -> float:
    la1, la2 = math.radians(a["lat"]), math.radians(b["lat"])
    dla, dlo = la2 - la1, math.radians(b["lon"] - a["lon"])
    h = math.sin(dla / 2) ** 2 + math.cos(la1) * math.cos(la2) * math.sin(dlo / 2) ** 2
    return 2 * R * math.asin(math.sqrt(h))


class MissionProgress:
    def __init__(self):
        self.plan = None
        self.plan_key = None
        self.reset()

    def reset(self) -> None:
        self.started_at = None
        self.ended_at = None
        self.flown_m = 0.0
        self.last_pos = None
        self.state = "idle"

    def set_plan(self, key, waypoints: list, plan_text: str | None) -> None:
        """waypoints: the mission's; plan_text: its .plan (the items PX4 will hold)."""
        if key == self.plan_key:
            return
        self.plan_key = key
        self.reset()
        if not waypoints or not plan_text:
            self.plan = None
            return
        mission = json.loads(plan_text)["mission"]
        items = mission["items"]
        speed = mission.get("cruiseSpeed") or 0
        seq_to_wp, leg_speed, hold = {}, [], []
        wp = 0
        for seq, it in enumerate(items):
            if it["command"] == 178:                              # DO_CHANGE_SPEED
                speed = it["params"][1]
            if it["command"] == 16:                               # NAV_WAYPOINT
                seq_to_wp[seq] = wp
                leg_speed.append(speed or 5.0)
                hold.append(it["params"][0] or 0)
                wp += 1
        nxt = len(waypoints)
        for s in range(len(items) - 1, -1, -1):                   # items before a waypoint belong to it
            if s in seq_to_wp:
                nxt = seq_to_wp[s]
            else:
                seq_to_wp[s] = nxt
        n = len(waypoints)
        leg_len = [leg_distance(waypoints[i - 1], waypoints[i]) if i else 0.0 for i in range(n)]
        stops = [i == 0 or i == n - 1 or hold[i] > 0 for i in range(n)]
        leg_extra = [0.0] + [(leg_speed[i] / (2 * ACC_HOR)) * ((1 if stops[i - 1] else 0) + (1 if stops[i] else 0))
                             for i in range(1, n)]
        self.plan = {"waypoints": waypoints, "seq_to_wp": seq_to_wp, "leg_speed": leg_speed, "hold": hold,
                     "leg_len": leg_len, "stops": stops, "leg_extra": leg_extra, "total": sum(leg_len),
                     "items": len(items)}

    def update(self, v: dict, now: float | None = None) -> dict | None:
        p = self.plan
        if not p:
            return None
        now = time.time() if now is None else now
        mode = v.get("mode") or ""
        armed = bool(v.get("armed"))
        in_mission = armed and bool(re.search("MISSION", mode))
        if in_mission and self.started_at is None:
            self.started_at = now
        if self.started_at is not None and self.ended_at is None:
            if "RTL" in mode:
                self.state = "returning"
            elif "LAND" in mode:
                self.state = "landing"
            elif in_mission:
                self.state = "flying"
            if not armed and self.state != "idle":
                self.state, self.ended_at = "complete", now
        lat, lon = v.get("lat"), v.get("lon")
        has_pos = lat is not None and lon is not None and not (lat == 0 and lon == 0) and v.get("gps_fix", 0) >= 2
        if armed and has_pos:
            pos = {"lat": lat, "lon": lon}
            if self.last_pos:
                d = leg_distance(self.last_pos, pos)
                if d < MAX_STEP_M:
                    self.flown_m += d
            self.last_pos = pos
        n = len(p["waypoints"])
        seq = v.get("wp")
        target = p["seq_to_wp"].get(seq) if isinstance(seq, int) else None
        if target is None:
            target = 0 if self.state == "idle" else n
        if self.state in ("returning", "landing", "complete"):
            target = n
        to_next_m = to_next_s = None
        rem_m = rem_s = 0.0
        if target < n and has_pos:
            to_next_m = leg_distance({"lat": lat, "lon": lon}, p["waypoints"][target])
            brake = p["leg_speed"][target] / (2 * ACC_HOR) if p["stops"][target] else 0
            to_next_s = to_next_m / max(0.5, p["leg_speed"][target]) + brake + p["hold"][target]
            rem_m, rem_s = to_next_m, to_next_s
            for i in range(target + 1, n):
                rem_m += p["leg_len"][i]
                rem_s += p["leg_len"][i] / max(0.5, p["leg_speed"][i]) + p["leg_extra"][i] + p["hold"][i]
        if target >= n:
            done = p["total"]
        elif self.state == "idle":
            done = 0.0
        elif has_pos:
            done = max(0.0, p["total"] - rem_m)
        else:                                                     # no position: legs before the target
            done = sum(p["leg_len"][:target + 1]) - p["leg_len"][target]
        total = v.get("wp_total")
        return {
            "state": self.state, "waypointCount": n,
            "targetWaypoint": target + 1 if target < n else None, "reached": min(target, n),
            "toNextM": to_next_m, "toNextS": to_next_s,
            "remainingM": rem_m if target < n else 0, "remainingS": rem_s if target < n else 0,
            "percent": min(100.0, 100 * done / p["total"]) if p["total"] > 0 else 0,
            "routeM": p["total"],
            "flightS": 0 if self.started_at is None else (self.ended_at or now) - self.started_at,
            "flownM": self.flown_m,
            "mismatch": ({"px4_items": total, "plan_items": p["items"]}
                         # 65535: PX4 does not know its mission's size (MISSION_CURRENT.total)
                         if isinstance(total, int) and 0 < total < 65535 and total != p["items"] else None),
        }
