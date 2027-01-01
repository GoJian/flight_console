"""Live vehicle state from PX4's MAVLink stream: current values, message rates, packet loss,
the track since arming and 1 Hz history. Fed by fc_link; read by the web layer."""
from __future__ import annotations

import struct

import math
import threading
import time
from collections import Counter, deque

from pymavlink import mavutil

from .landing import LandingMonitor

M = mavutil.mavlink
LANDED = {0: "UNDEFINED", 1: "ON_GROUND", 2: "IN_AIR", 3: "TAKEOFF", 4: "LANDING"}
SEVERITY = {0: "critical", 1: "critical", 2: "critical", 3: "error", 4: "warning", 5: "notice",
            6: "info", 7: "debug"}
# SYS_STATUS sensor bits worth naming when unhealthy
SENSORS = {0x1: "gyro", 0x2: "accel", 0x4: "mag", 0x8: "baro", 0x20: "gps", 0x40: "flow",
           0x100: "vision", 0x200: "rangefinder", 0x8000: "motors", 0x10000: "rc",
           0x200000: "ahrs", 0x2000000: "battery", 0x10000000: "prearm"}
MISSION_STATES = {2: "not started", 3: "running", 4: "paused", 5: "complete"}
FAILSAFE_MODES = {"RTL", "LAND"}         # PX4 switches to these itself on a failsafe


class Steady:
    """A value reported only once it has held for hold_s (first value: no report)."""
    def __init__(self, hold_s: float):
        self.hold_s, self.value, self._cand, self._since, self.known = hold_s, None, None, 0.0, False

    def update(self, value, t: float):
        """(old, new) when a change has held long enough, else None."""
        if not self.known:
            self.value, self.known = value, True
            return None
        if value == self.value:
            self._cand = None
            return None
        if self._cand != value or self._cand is None:
            self._cand, self._since = value, t
        if t - self._since >= self.hold_s:
            old, self.value, self._cand = self.value, value, None
            return old, value
        return None


class FlightWatch:
    """The console's own flight events, read from PX4's stream (source "flight", the Flight tab):
    mode changes, take-off and landing, mission running/paused/complete, GPS fix and estimator lost
    or back, sensors unhealthy, battery low, PX4 in a critical state, heartbeat lost. Listen-only."""
    def __init__(self, battery_warn: int = 30, battery_crit: int = 15, hb_timeout_s: float = 3.0):
        self.out: list = []                    # (text, level), emitted by Vehicle outside its lock
        self.mode = None
        self.state = None
        self.air = Steady(1.0)
        self.gps = Steady(3.0)
        self.ekf = Steady(3.0)
        self.bad = Steady(3.0)
        self.mission = None
        self.bat_warn, self.bat_crit = battery_warn, battery_crit
        self.bat_said: set = set()
        self.hb_timeout_s, self.hb_lost_at = hb_timeout_s, None

    def say(self, text: str, level: str = "notice") -> None:
        self.out.append((text, level))

    def heartbeat(self, v: dict, t: float) -> None:
        if self.hb_lost_at is not None:
            self.say(f"PX4 heartbeat back after {t - self.hb_lost_at:.0f} s without")
            self.hb_lost_at = None
        mode = v.get("mode")
        if self.mode is not None and mode != self.mode:
            fs = v.get("armed") and mode in FAILSAFE_MODES
            self.say(f"mode {self.mode} → {mode}", "warning" if fs else "notice")
        self.mode = mode
        st = v.get("sys_status")
        if self.state is not None and st != self.state:
            if st in ("CRITICAL", "EMERGENCY"):
                self.say(f"PX4 state {st}", "error")
            elif self.state in ("CRITICAL", "EMERGENCY"):
                self.say(f"PX4 state {self.state} → {st}")
        self.state = st

    def update(self, name: str, v: dict, t: float, m=None) -> None:
        if name == "EXTENDED_SYS_STATE" and v.get("landed") in ("ON_GROUND", "IN_AIR", "TAKEOFF", "LANDING"):
            ch = self.air.update(v["landed"] != "ON_GROUND", t)
            if ch:
                self.say("take-off" if ch[1] else "landed")
        elif name == "GPS_RAW_INT":
            ch = self.gps.update((v.get("gps_fix") or 0) >= 3, t)
            if ch:
                self.say(f"GPS fix {'back' if ch[1] else 'lost'} (fix type {v.get('gps_fix')}, {v.get('sats')} satellites)",
                         "notice" if ch[1] else "warning")
        elif name == "ESTIMATOR_STATUS":
            ch = self.ekf.update(bool(v.get("ekf_ok")), t)
            if ch:
                self.say("estimator (EKF) healthy again" if ch[1] else "estimator (EKF) unhealthy",
                         "notice" if ch[1] else "warning")
        elif name == "SYS_STATUS":
            ch = self.bad.update(frozenset(v.get("unhealthy") or ()), t)
            if ch:
                new, gone = sorted(ch[1] - ch[0]), sorted(ch[0] - ch[1])
                if new:
                    self.say("unhealthy: " + ", ".join(new), "warning")
                if gone:
                    self.say("healthy again: " + ", ".join(gone))
            pct = v.get("bat_pct")
            if pct is not None:
                for lim, lvl in ((self.bat_crit, "error"), (self.bat_warn, "warning")):
                    if pct <= lim and lim not in self.bat_said:
                        self.bat_said |= {x for x in (self.bat_crit, self.bat_warn) if x >= lim}
                        self.say(f"battery {pct} % (at or below {lim} %)", lvl)
                        break
                    if pct > lim + 5:
                        self.bat_said.discard(lim)
        elif name == "MISSION_CURRENT" and m is not None:
            ms = getattr(m, "mission_state", 0)
            if ms in MISSION_STATES:
                # PX4 also reports "complete" when Land (or Return) starts with no mission flown
                # (field session 2026-12-17: 2 -> 5 at Land): only running/paused -> complete is one.
                spurious = ms == 5 and self.mission not in (3, 4)
                if self.mission is not None and ms != self.mission and not spurious:
                    total = getattr(m, "total", None)
                    self.say(f"mission {MISSION_STATES[ms]}" + (f" (item {m.seq + 1} of {total})"
                             if ms in (3, 4) and total and total != 65535 else ""))
                self.mission = ms

    def tick(self, last_hb, t: float) -> None:
        if last_hb and self.hb_lost_at is None and t - last_hb > self.hb_timeout_s:
            self.hb_lost_at = last_hb           # the last one seen
            self.say(f"no heartbeat from PX4 for {self.hb_timeout_s:.0f} s: the flight controller link is down", "error")


# essential fields, sent even at the "critical" link level
ESC_STATUS_FMT = struct.Struct("<Q4i4f4fB")      # MAVLink ESC_STATUS (291): time_usec, rpm[4], voltage[4], current[4], index


def esc_status(frame: bytes) -> tuple:
    """(index, rpm[4]) from a raw ESC_STATUS frame (MAVLink 2 trims trailing zero bytes of the payload)."""
    if frame[:1] == b"\xfd":
        payload = frame[10:10 + frame[1]]
    else:                                              # MAVLink 1
        payload = frame[6:6 + frame[1]]
    f = ESC_STATUS_FMT.unpack(payload.ljust(ESC_STATUS_FMT.size, b"\0")[:ESC_STATUS_FMT.size])
    return f[13], list(f[1:5])


ESSENTIAL = ("mode", "armed", "landed", "alt", "bat_v", "bat_pct", "gs", "hb_age", "link_ok",
             "z_ok", "ekf_ok")


class Vehicle:
    def __init__(self, events=None, history_s: int = 3600, track_hz: float = 5.0, range_offset_m: float = 0.0,
                 landing: LandingMonitor | None = None):
        self._lock = threading.Lock()
        self.landing = landing or LandingMonitor()
        self._land_eval = 0.0
        self.range_offset_m = range_offset_m   # downward rangefinder reading with the landing gear on the ground
        self.events = events
        self.v: dict = {"armed": False, "mode": None, "landed": None}
        self.t: dict = {}                      # field group -> last update (host time)
        self.counts: Counter = Counter()       # message type -> count (all time)
        self._rate_win: deque = deque()        # (t, type)
        self.received = 0
        self.lost = 0
        self._last_seq: dict = {}
        self._unknown_pending = 0
        self.track: deque = deque(maxlen=36000)          # (t, n, e, d) since the last arming
        self._track_dt = 1.0 / track_hz
        self._track_last = 0.0
        self.history: deque = deque(maxlen=history_s)   # 1 Hz samples
        self._hist_last = 0.0
        self.sysid = None
        self.arm_listeners: list = []
        self.flight_no = 0
        self.armed_since: float | None = None
        self.watch = FlightWatch()

    # ---- ingest ---------------------------------------------------------------------------
    def feed(self, m, t: float) -> None:
        name = m.get_type()
        arm_change = None
        with self._lock:
            self.received += 1
            self.counts[name] += 1
            self._rate_win.append((t, name))
            while self._rate_win and t - self._rate_win[0][0] > 5.0:
                self._rate_win.popleft()
            self._loss(m, name)
            arm_change = self._apply(m, name, t)
            if name == "HEARTBEAT" and self.t.get("hb") == t:
                self.watch.heartbeat(self.v, t)
            else:
                self.watch.update(name, self.v, t, m)
            said, self.watch.out = self.watch.out, []
            self.landing.state(bool(self.v.get("armed")), self.v.get("landed"))
            if ("landed", "notice") in said:
                self.landing.touchdown()
            said += self.landing.out; self.landing.out = []
            if t - self._hist_last >= 1.0:
                self._hist_last = t
                v = self.v
                self.history.append((round(t, 1), v.get("alt"), v.get("gs"), v.get("climb"),
                                     v.get("bat_v"), v.get("bat_a")))
        self._say(said)
        if arm_change is not None:
            if self.events:
                self.events.add("px4", "armed" if arm_change else "disarmed",
                                "notice" if arm_change else "info")
            # run listeners off this thread: starting a recording takes seconds (camera handover),
            # and this thread also forwards TELEM2 to the recorder and the guard
            threading.Thread(target=self._notify, args=(arm_change,), name="arm-listeners", daemon=True).start()

    def _say(self, said: list) -> None:
        if self.events:
            for text, level in said:
                self.events.add("flight", text, level)

    def tick(self, t: float | None = None) -> None:
        """Called by the link a few times a second, also when nothing arrives (heartbeat lost)."""
        t = t or time.time()
        with self._lock:
            self.watch.tick(self.t.get("hb"), t)
            said, self.watch.out = self.watch.out, []
            if t - self._land_eval >= 0.2:
                self._land_eval = t
                self.landing.evaluate(self.v.get("agl"), self.v.get("flow_q"), t)
                said += self.landing.out; self.landing.out = []
        self._say(said)

    def _notify(self, armed: bool) -> None:
        for cb in self.arm_listeners:
            try:
                cb(armed)
            except Exception as exc:   # noqa: BLE001
                if self.events:
                    self.events.add("console", f"arm listener failed: {exc}", "error")

    def _loss(self, m, name: str) -> None:
        # Messages missing from pymavlink's dialect parse with unreliable headers; they still use
        # sequence slots (scripts/fc/listen_test.py, 2026-12-14).
        if name.startswith("UNKNOWN_"):
            self._unknown_pending += 1
            return
        key = (m.get_srcSystem(), m.get_srcComponent())
        seq = m.get_seq()
        if key in self._last_seq:
            gap = (seq - self._last_seq[key] - 1) % 256
            self.lost += max(gap - self._unknown_pending, 0)
        self._last_seq[key] = seq
        self._unknown_pending = 0

    def _apply(self, m, name: str, t: float):
        v, arm_change = self.v, None
        if name == "HEARTBEAT":
            if m.autopilot == M.MAV_AUTOPILOT_INVALID or m.type == M.MAV_TYPE_GCS:
                return None
            self.sysid = m.get_srcSystem()
            armed = bool(m.base_mode & M.MAV_MODE_FLAG_SAFETY_ARMED)
            if armed != v.get("armed") and "hb" in self.t:
                arm_change = armed
                if armed:
                    self.flight_no += 1
                    self.armed_since = t
                    self.track.clear()
                else:
                    self.armed_since = None
            elif armed and "hb" not in self.t:      # console started while the drone was armed
                self.flight_no += 1
                self.armed_since = t
            v["armed"] = armed
            v["mode"] = mavutil.mode_string_v10(m)
            v["sys_status"] = M.enums["MAV_STATE"][m.system_status].name.replace("MAV_STATE_", "") \
                if m.system_status in M.enums["MAV_STATE"] else str(m.system_status)
            v["autopilot"] = "PX4" if m.autopilot == M.MAV_AUTOPILOT_PX4 else str(m.autopilot)
            self.t["hb"] = t
        elif name == "SYS_STATUS":
            v["bat_v"] = round(m.voltage_battery / 1000, 2) if m.voltage_battery != 65535 else None
            v["bat_a"] = round(m.current_battery / 100, 2) if m.current_battery >= 0 else None
            v["bat_pct"] = m.battery_remaining if m.battery_remaining >= 0 else None
            v["load"] = round(m.load / 10, 1)
            bad = m.onboard_control_sensors_enabled & ~m.onboard_control_sensors_health
            v["unhealthy"] = [n for bit, n in SENSORS.items() if bad & bit]
            self.t["sys"] = t
        elif name == "ATTITUDE":
            v["roll"], v["pitch"] = round(math.degrees(m.roll), 1), round(math.degrees(m.pitch), 1)
            v["yaw"] = round(math.degrees(m.yaw) % 360, 1)
            self.t["att"] = t
        elif name == "LOCAL_POSITION_NED":
            v["n"], v["e"], v["d"] = round(m.x, 2), round(m.y, 2), round(m.z, 2)
            v["vn"], v["ve"], v["vd"] = round(m.vx, 2), round(m.vy, 2), round(m.vz, 2)
            v["alt"] = round((v.get("home_d") or 0.0) - m.z, 2)   # above home
            v["gs"] = round(math.hypot(m.vx, m.vy), 2)
            v["climb"] = round(-m.vz, 2)
            self.t["pos"] = t
            if t - self._track_last >= self._track_dt:
                self._track_last = t
                self.track.append((round(t, 2), v["n"], v["e"], v["d"]))
        elif name == "GLOBAL_POSITION_INT":
            v["lat"], v["lon"] = m.lat / 1e7, m.lon / 1e7
            v["alt_msl"], v["alt_rel"] = round(m.alt / 1000, 2), round(m.relative_alt / 1000, 2)
            self.t["gpos"] = t
        elif name == "GPS_RAW_INT":
            v["gps_fix"], v["sats"] = m.fix_type, m.satellites_visible
            v["eph"] = round(m.eph / 100, 2) if m.eph != 65535 else None
            self.t["gps"] = t
        elif name == "VFR_HUD":
            v["hdg"], v["throttle"] = m.heading, m.throttle
            self.t["hud"] = t
        elif name == "DISTANCE_SENSOR":
            if m.orientation == M.MAV_SENSOR_ROTATION_PITCH_270:
                v["range"] = round(m.current_distance / 100, 2)
                # height of the landing gear above the ground: 0 when standing (small negatives are noise)
                v["agl"] = round(max(0.0, v["range"] - self.range_offset_m), 2)
                self.t["range"] = t
                self.landing.range(v["range"] - self.range_offset_m, t)
        elif name == "OPTICAL_FLOW_RAD":
            v["flow_q"] = round(100 * m.quality / 255)   # texture the flow camera sees, 0-100 %
            self.t["flow"] = t
            self.landing.flow(m, v.get("range"), t)
        elif name in ("ESC_STATUS", "UNKNOWN_291"):
            # propeller (motor) RPM from ESC telemetry (bidirectional DShot or a telemetry wire); 4 ESCs per
            # message from `index`. PX4 sends it only with ESC telemetry on and the stream enabled on this link.
            # pymavlink 2.4.50's dialects lack ESC_STATUS (id 291): decode its payload (esc_status below).
            index, rpms = (m.index, list(m.rpm)) if name == "ESC_STATUS" else esc_status(bytes(m.get_msgbuf()))
            rpm = v.get("rpm") or []
            need = index + len(rpms)
            rpm = (rpm + [None] * need)[:max(len(rpm), need)]
            for i, r in enumerate(rpms):
                rpm[index + i] = int(r)
            while rpm and not rpm[-1]:            # unused ESC slots report 0
                rpm.pop()
            v["rpm"] = rpm
            self.t["esc"] = t
        elif name == "EXTENDED_SYS_STATE":
            v["landed"] = LANDED.get(m.landed_state, str(m.landed_state))
        elif name == "ESTIMATOR_STATUS":
            f = m.flags
            v["ekf_flags"] = f
            v["ekf_att"] = bool(f & M.ESTIMATOR_ATTITUDE)
            v["ekf_pos"] = bool(f & (M.ESTIMATOR_POS_HORIZ_REL | M.ESTIMATOR_POS_HORIZ_ABS))
            v["ekf_ok"] = v["ekf_att"] and not (f & (M.ESTIMATOR_GPS_GLITCH | M.ESTIMATOR_ACCEL_ERROR))
            v["z_ok"] = bool(f & M.ESTIMATOR_POS_VERT_ABS)
            self.t["ekf"] = t
        elif name == "HOME_POSITION":
            v["home_n"], v["home_e"], v["home_d"] = round(m.x, 2), round(m.y, 2), round(m.z, 2)
        elif name == "MISSION_CURRENT":
            v["wp"] = m.seq
            v["wp_total"] = getattr(m, "total", None)
        elif name == "RC_CHANNELS":
            v["rc_rssi"] = m.rssi if m.rssi != 255 else None
        elif name == "STATUSTEXT" and self.events:
            text = m.text if isinstance(m.text, str) else m.text.decode(errors="replace")
            self.events.add("px4", text.rstrip("\x00"), SEVERITY.get(m.severity, "info"))
        elif name == "MISSION_ITEM_REACHED" and self.events:
            self.events.add("px4", f"waypoint {m.seq} reached", "info")
        return arm_change

    # ---- read -----------------------------------------------------------------------------
    def rates(self) -> dict:
        with self._lock:
            if not self._rate_win:
                return {}
            span = max(min(5.0, time.time() - self._rate_win[0][0]), 1.0)
            c = Counter(n for _, n in self._rate_win)
        return {k: round(n / span, 1) for k, n in c.most_common()}

    def snapshot(self, essential_only: bool = False) -> dict:
        now = time.time()
        with self._lock:
            v = dict(self.v)
            hb = self.t.get("hb")
            v["hb_age"] = round(now - hb, 1) if hb else None
            v["link_ok"] = bool(hb and now - hb < 3.0)
            v["loss_pct"] = round(100 * self.lost / max(self.lost + self.received, 1), 2)
            v["flight_no"] = self.flight_no
            v["armed_for"] = round(now - self.armed_since, 1) if self.armed_since else None
            v["age"] = {k: round(now - x, 1) for k, x in self.t.items()}
            v["landing"] = dict(self.landing.last)
        if essential_only:
            return {k: v.get(k) for k in ESSENTIAL}
        return v

    def track_since(self, t0: float = 0.0, max_points: int = 4000) -> list:
        with self._lock:
            pts = [p for p in self.track if p[0] > t0]
        if len(pts) > max_points:
            step = math.ceil(len(pts) / max_points)
            pts = pts[::step] + [pts[-1]]
        return pts

    def history_list(self, seconds: int = 600) -> list:
        with self._lock:
            if not self.history:
                return []
            t_end = self.history[-1][0]
            return [h for h in self.history if h[0] >= t_end - seconds]
