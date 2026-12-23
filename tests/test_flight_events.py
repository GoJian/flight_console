"""FlightWatch: the console's own flight events from PX4's stream (Flight tab), listen-only."""
from pymavlink.dialects.v20 import common as mavlink

from flight_console.events import EventLog
from flight_console.vehicle import Vehicle

M = mavlink
PX4_CUSTOM = {"POSCTL": (3 << 16), "MISSION": (4 << 16) | (4 << 24), "RTL": (4 << 16) | (5 << 24),
              "LOITER": (4 << 16) | (3 << 24)}


class Feed:
    def __init__(self):
        self.ev = EventLog()
        self.v = Vehicle(self.ev)
        self.mav = M.MAVLink(None, srcSystem=1, srcComponent=1)
        self.t = 1000.0

    def send(self, msg, dt=0.5):
        self.t += dt
        for m in M.MAVLink(None).parse_buffer(msg.pack(self.mav)) or []:
            self.v.feed(m, self.t)

    def hb(self, mode="POSCTL", armed=False, state=M.MAV_STATE_STANDBY, dt=0.5):
        base = M.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | (M.MAV_MODE_FLAG_SAFETY_ARMED if armed else 0)
        self.send(M.MAVLink_heartbeat_message(M.MAV_TYPE_QUADROTOR, M.MAV_AUTOPILOT_PX4, base,
                                              PX4_CUSTOM[mode], state, 3), dt)

    def said(self):
        return [(e["text"], e["level"]) for e in self.ev.since(0) if e["source"] == "flight"]


def gps(fix, sats=10):
    return M.MAVLink_gps_raw_int_message(0, fix, 0, 0, 0, 100, 100, 0, 0, sats)


def test_mode_changes_and_failsafe_mode_while_armed():
    f = Feed()
    f.hb("POSCTL")                                    # first heartbeat: nothing said
    f.hb("MISSION", armed=True)
    f.hb("RTL", armed=True)
    assert f.said() == [("mode POSCTL → MISSION", "notice"), ("mode MISSION → RTL", "warning")]


def test_gps_is_reported_only_after_it_holds():
    f = Feed()
    f.send(gps(3))
    f.send(gps(1), dt=1)                              # a 1 s dropout: not reported
    f.send(gps(3), dt=1)
    assert f.said() == []
    for _ in range(5):
        f.send(gps(1, 4), dt=1)
    assert f.said() == [("GPS fix lost (fix type 1, 4 satellites)", "warning")]
    for _ in range(5):
        f.send(gps(3), dt=1)
    assert f.said()[-1] == ("GPS fix back (fix type 3, 10 satellites)", "notice")


def test_takeoff_landing_and_mission_states():
    f = Feed()
    ext = lambda s: M.MAVLink_extended_sys_state_message(0, s)
    cur = lambda st, seq=0: M.MAVLink_mission_current_message(seq, 4, st, 0)
    f.send(ext(M.MAV_LANDED_STATE_ON_GROUND)); f.send(cur(2))
    for _ in range(3):
        f.send(ext(M.MAV_LANDED_STATE_IN_AIR))
    f.send(cur(3, 1)); f.send(cur(4, 2)); f.send(cur(5, 3))
    for _ in range(3):
        f.send(ext(M.MAV_LANDED_STATE_ON_GROUND))
    assert [t for t, _ in f.said()] == ["take-off", "mission running (item 2 of 4)", "mission paused (item 3 of 4)",
                                        "mission complete", "landed"]


def test_complete_without_a_mission_flown_is_not_said():
    f = Feed()
    cur = lambda st, seq=0: M.MAVLink_mission_current_message(seq, 8, st, 0)
    f.send(cur(2)); f.send(cur(5))                    # PX4 at Land with no mission run (2026-12-17)
    f.send(cur(3, 1)); f.send(cur(5, 7))              # a real mission afterwards still completes
    assert [t for t, _ in f.said()] == ["mission running (item 2 of 8)", "mission complete"]


def test_battery_sensors_and_heartbeat_loss():
    f = Feed()
    sys = lambda pct, bad=0: M.MAVLink_sys_status_message(0x20 | 0x4, 0x20 | 0x4, (0x20 | 0x4) & ~bad, 300, 15000, 100,
                                                          pct, 0, 0, 0, 0, 0, 0)
    f.send(sys(50)); f.send(sys(29)); f.send(sys(28)); f.send(sys(12))
    for _ in range(8):
        f.send(sys(12, bad=0x4), dt=1)
    assert f.said() == [("battery 29 % (at or below 30 %)", "warning"), ("battery 12 % (at or below 15 %)", "error"),
                        ("unhealthy: mag", "warning")]


def test_heartbeat_loss_said_once_and_back():
    f = Feed()
    f.hb()
    f.v.tick(f.t + 2)                                 # within 3 s: fine
    f.v.tick(f.t + 5)                                 # lost
    f.v.tick(f.t + 6)                                 # said once
    f.hb(dt=7)
    assert f.said() == [("no heartbeat from PX4 for 3 s: the flight controller link is down", "error"),
                        ("PX4 heartbeat back after 7 s without", "notice")]
    assert all(e["ch"] == "flight" for e in f.ev.since(0) if e["source"] == "flight")
