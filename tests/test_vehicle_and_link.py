import os
import socket
import time

from conftest import free_udp_port, parse

from flight_console.events import EventLog
from flight_console.fc_link import FcLink, open_serial_readonly
from flight_console.link import LinkState, level_for
from flight_console.vehicle import Vehicle


def test_vehicle_state_arming_track_and_events(px4):
    ev = EventLog()
    v = Vehicle(ev, track_hz=100)
    arms = []
    v.arm_listeners.append(arms.append)
    t = 1000.0
    msgs = parse([px4.heartbeat(False), px4.sys_status(16100, 250), px4.position(10, 0, 0, 0)])
    for m in msgs:
        v.feed(m, t)
    assert v.snapshot()["armed"] is False and v.snapshot()["bat_v"] == 16.1 and v.snapshot()["bat_a"] == 2.5
    for i, m in enumerate(parse([px4.heartbeat(True)] + [px4.position(20 + i, i, 0, -3.0) for i in range(5)]
                                + [px4.statustext("Preflight Fail: test")])):
        v.feed(m, t + 1 + i * 0.1)
    time.sleep(0.2)                                  # listeners run on their own thread
    s = v.snapshot()
    assert arms == [True] and s["armed"] and v.flight_no == 1
    assert s["alt"] == 3.0 and s["mode"] == "POSCTL"
    assert len(v.track_since(0)) == 5                # track restarted at arming
    texts = [e["text"] for e in ev.since(0)]
    assert "armed" in texts and "Preflight Fail: test" in texts
    assert s["loss_pct"] == 0.0
    assert v.snapshot(essential_only=True).keys() >= {"mode", "armed", "alt", "bat_v", "link_ok"}


def test_fc_link_udp_source_fans_out_unchanged(px4):
    src, out1, out2 = free_udp_port(), free_udp_port(), free_udp_port()
    rx = []
    for port in (out1, out2):
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.bind(("127.0.0.1", port))
        s.settimeout(2)
        rx.append(s)
    v = Vehicle()
    link = FcLink(f"udp:{src}", 921600, [("127.0.0.1", out1), ("127.0.0.1", out2)], v)
    link.start()
    tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    pkt = px4.heartbeat(False)
    for r in rx:
        r.settimeout(0.2)
    try:
        got = None
        for _ in range(25):                               # the link opens its port in its own thread
            tx.sendto(pkt, ("127.0.0.1", src))
            try:
                got = [r.recv(1000) for r in rx]
                break
            except socket.timeout:
                continue
        assert got == [pkt, pkt]                          # byte-identical copies
        for _ in range(50):                               # forwarded first, then parsed into the state
            if v.snapshot()["mode"] == "POSCTL":
                break
            time.sleep(0.02)
        assert v.snapshot()["mode"] == "POSCTL"
    finally:
        link.stop()


def test_serial_is_opened_read_only(tmp_path):
    """The flight-controller port is opened O_RDONLY: writing to that descriptor must fail."""
    master, slave = os.openpty()
    fd = open_serial_readonly(os.ttyname(slave), 921600)
    try:
        try:
            os.write(fd, b"x")
            wrote = True
        except OSError:
            wrote = False
        assert not wrote
    finally:
        os.close(fd)
        os.close(master)
        os.close(slave)


def test_link_levels_down_at_once_up_slowly(monkeypatch):
    assert level_for(50, 0) == "full" and level_for(400, 0) == "reduced"
    assert level_for(1000, 0) == "telemetry" and level_for(3000, 0) == "critical"
    assert level_for(50, 3.0) == "reduced"           # camera frames not acknowledged
    clock = [0.0]
    monkeypatch.setattr("flight_console.link.time.monotonic", lambda: clock[0])
    ls = LinkState()
    assert ls.update() == "reduced"                  # nothing measured: keep the start level
    ls._sample(1500)
    assert ls.update() == "telemetry"                # worse: at once
    for _ in range(20):
        ls._sample(20)
    assert ls.update() == "telemetry"                # better: only after holding
    clock[0] += 5.1
    assert ls.update() == "reduced"
    clock[0] += 5.1
    assert ls.update() == "full"
    ls.pinned = "critical"
    assert ls.update() == "critical"


def test_unanswered_pings_count_as_slow(monkeypatch):
    clock = [0.0]
    monkeypatch.setattr("flight_console.link.time.monotonic", lambda: clock[0])
    ls = LinkState()
    ls.next_ping()
    clock[0] += 3.5
    ls.next_ping()                                   # the first was never answered
    assert ls.rtt_ms >= 3000 and ls.lost_pings == 1
    assert ls.update() == "critical"


def test_height_above_ground_and_flow_quality(px4):
    from pymavlink.dialects.v20 import common as M
    v = Vehicle(range_offset_m=0.23)
    enc = M.MAVLink(None, srcSystem=1, srcComponent=1)
    def down(cm):
        return enc.distance_sensor_encode(0, 0, 34364, cm, 0, 0, M.MAV_SENSOR_ROTATION_PITCH_270, 0)
    v.feed(down(23), 100.0)
    v.feed(enc.optical_flow_rad_encode(0, 0, 15872, 0.0, 0.0, 0.0, 0.0, 0.0, 0, 118, 0, 0.237), 100.0)
    s = v.snapshot()
    assert s["range"] == 0.23 and s["agl"] == 0.0 and s["flow_q"] == 46
    v.feed(down(21), 100.1)                             # noise below the standing reading: 0, not negative
    assert v.snapshot()["agl"] == 0.0
    v.feed(down(173), 100.2)
    assert v.snapshot()["agl"] == 1.5
    v.feed(enc.distance_sensor_encode(0, 0, 4000, 500, 0, 0, M.MAV_SENSOR_ROTATION_NONE, 0), 100.3)
    assert v.snapshot()["agl"] == 1.5                   # a forward-facing sensor is not the height



def _esc_frame(seq: int, index: int, rpm: list) -> bytes:
    """A MAVLink 2 ESC_STATUS (291) frame, payload trimmed as PX4 sends it (the CRC is not checked for
    messages pymavlink does not know)."""
    import struct
    payload = struct.pack("<Q4i4f4fB", 123, *rpm, *[16.0] * 4, *[3.0] * 4, index).rstrip(b"\0")
    return bytes([0xFD, len(payload), 0, 0, seq, 1, 1]) + (291).to_bytes(3, "little") + payload + b"\0\0"


def test_propeller_rpm_from_esc_status(px4):
    """ESC_STATUS (4 ESCs per message, from `index`) -> v['rpm'] for the Throttle card; unused slots dropped."""
    v = Vehicle()
    for seq, (rpm, want) in enumerate((([5200, 5310, 0, 0], [5200, 5310]),
                                       ([5200, 5310, 5150, 5290], [5200, 5310, 5150, 5290]))):
        (m,) = parse([_esc_frame(seq, 0, rpm)])
        assert m.get_type() == "UNKNOWN_291"
        v.feed(m, 1000.0 + seq)
        assert v.snapshot()["rpm"] == want
    assert "esc" in v.snapshot()["age"]
