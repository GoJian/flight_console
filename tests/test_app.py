import json
import time

import pytest
from fastapi.testclient import TestClient

from flight_console.app import Console, allowed, create_app, _networks
from flight_console.recorder_ctl import RecorderControl


@pytest.fixture
def client(cfg):
    console = Console(cfg, with_camera=False, with_fc=False)
    app = create_app(console, manage_lifecycle=False)
    with TestClient(app) as c:
        yield c, console


def test_networks_allowed(cfg):
    nets = _networks(cfg)
    for ok in ("127.0.0.1", "192.168.1.20", "10.41.10.2", "100.98.249.103", "fd7a:115c:a1e0::1", "::ffff:192.168.0.5"):
        assert allowed(ok, nets), ok
    for bad in ("8.8.8.8", "201.79.16.112", "2001:4860::1", None):
        assert not allowed(bad, nets), bad


def test_status_page_and_mission_gate(client):
    c, _ = client
    assert c.get("/").status_code == 200
    s = c.get("/api/status").json()
    assert {"vehicle", "system", "recorder", "guard", "slam"} <= s.keys()
    m = c.get("/api/missions").json()
    assert m["fc_upload"] is False and "QGroundControl" in m["fc_upload_note"]
    routes = {r.path for r in c.app.routes}
    assert not any("upload" in r and "mission" in r for r in routes)   # no mission-upload endpoint exists


def test_command_retries_are_not_repeated(client):
    c, console = client
    calls = []
    console.recorder.set_auto = lambda enabled, who="": calls.append(enabled) or {"auto": enabled}
    h = {"X-Command-Id": "abc-1"}
    r1 = c.post("/api/recorder/auto", json={"enabled": True}, headers=h)
    r2 = c.post("/api/recorder/auto", json={"enabled": True}, headers=h)
    assert r1.json() == r2.json() and calls == [True]


def test_websocket_snapshot_ping_and_events(client):
    c, console = client
    console.events.add("test", "before connect")
    with c.websocket_connect("/ws") as ws:
        ws.send_text(json.dumps({"type": "hello", "last_seq": 0}))
        first = json.loads(ws.receive_text())
        assert first["type"] == "snapshot" and any(e["text"] == "before connect" for e in first["events"])
        console.events.add("test", "after connect")
        seen = set()
        for _ in range(40):
            m = json.loads(ws.receive_text())
            seen.add(m["type"])
            if m["type"] == "ping":
                ws.send_text(json.dumps({"type": "pong", "id": m["id"]}))
            if m["type"] == "events":
                assert m["events"][-1]["text"] == "after connect"
            if {"ping", "tick", "events", "status"} <= seen:
                break
        assert {"ping", "tick", "events", "status"} <= seen


def test_session_paths_are_confined(client, cfg):
    c, _ = client
    assert c.post("/api/sessions/..%2F..%2Fetc/compare", json={}).status_code == 404
    assert c.get("/slam/x/..%2F..%2F..%2Fetc%2Fpasswd").status_code == 404


def test_each_recording_gets_its_own_session(cfg):
    rc = RecorderControl(cfg, events=None)
    a = rc._session_for_start()
    a.mkdir(parents=True)
    b = rc._session_for_start()
    assert a != b and a.parent == b.parent == cfg.flight_data / "sessions"



class _FakeChild:
    made = []

    def __init__(self, name, argv, env=None, on_line=None, on_exit=None):
        self.argv, self.on_line, self.on_exit, self.running, self.started = argv, on_line, on_exit, False, None
        self.tail, self.stopped = [], False
        _FakeChild.made.append(self)

    def start(self):
        self.running = True

    def stop(self, timeout=0):
        self.stopped, self.running = True, False


class _Events:
    def __init__(self):
        self.items = []

    def add(self, *a):
        self.items.append(a)


def test_the_lidar_is_recorded_with_the_camera(cfg, monkeypatch):
    """flight_recorder ADR 0005: with the camera when the live map has a lidar; never alone."""
    import flight_console.recorder_ctl as R
    monkeypatch.setattr(R, "Child", _FakeChild)
    has = {"lidar": True}
    rc = RecorderControl(cfg, _Events(), has_lidar=lambda: has["lidar"])
    _FakeChild.made = []
    rc.start(["mavlink"])
    assert [c.argv[1] for c in _FakeChild.made] == ["mavlink"]
    rc.start(["camera", "mavlink"])
    assert [c.argv[1] for c in _FakeChild.made] == ["mavlink", "camera", "lidar"]
    assert len({c.argv[0] for c in _FakeChild.made}) == 1          # flight-recorder, its own process each
    rc._line("lidar", "12:00:01 [lidar] lidar at 10.0 Hz, recording to lidar_20270101_120001/")
    st = rc.status()
    assert st["kinds"]["lidar"]["state"] == "recording" and st["kinds"]["lidar"]["file"] == "lidar_20270101_120001"
    rc._line("camera", "12:00:01 [camera] RealSense D436 S/N 264022070305: recording from the live map "
                       "(/live_map) to realsense_20270101_120001/")
    assert rc.status()["kinds"]["camera"]["state"] == "recording"
    assert rc.status()["kinds"]["camera"]["file"] == "realsense_20270101_120001"
    rc.stop(["camera", "mavlink"])
    time.sleep(0.2)
    assert all(c.stopped for c in _FakeChild.made)

    _FakeChild.made, has["lidar"] = [], False        # no lidar publishing: camera and MAVLink only
    rc2 = RecorderControl(cfg, _Events(), has_lidar=lambda: has["lidar"])
    rc2.on_arm(True)
    assert [c.argv[1] for c in _FakeChild.made] == ["mavlink", "camera"]

    cfg["recorder"]["lidar"] = "off"
    _FakeChild.made, has["lidar"] = [], True
    RecorderControl(cfg, _Events(), has_lidar=lambda: True).start(["camera"])
    assert [c.argv[1] for c in _FakeChild.made] == ["camera"]


def test_sessions_list_the_lidar(cfg):
    from flight_console.sessions import describe
    s = cfg.flight_data / "sessions" / "2027-01-01_120000"
    (s / "lidar_20270101_120001").mkdir(parents=True)
    (s / "realsense_20270101_120001").mkdir()
    d = describe(s)
    assert d["lidar"] == ["lidar_20270101_120001"] and d["camera"] == ["realsense_20270101_120001"]
    assert d["other"] == 0


# ---- browser security ---------------------------------------------------------------------------------
from flight_console.app import host_ok, origin_ok  # noqa: E402


def test_host_names():
    names = {"localhost", "holybro-nx", "holybro-nx.local"}
    for ok in ("holybro-nx", "holybro-nx:80", "HOLYBRO-NX.local", "holybro-nx.taila793ac.ts.net", "192.168.1.5:8080",
               "100.98.249.103", "[fd7a:115c:a1e0::1]:80", "localhost:8081"):
        assert host_ok(ok, names), ok
    for bad in ("evil.example.com", "holybro-nx.evil.com", "x.taila793ac.ts.net", "holybro-nx.a.b.ts.net", "", None):
        assert not host_ok(bad, names), bad


def test_origins():
    assert origin_ok(None, "holybro-nx", None)                         # not a browser
    assert origin_ok("http://holybro-nx", "holybro-nx", "same-origin")
    assert origin_ok("https://holybro-nx.t.ts.net", "holybro-nx.t.ts.net", None)
    assert not origin_ok("http://evil.example.com", "holybro-nx", None)
    assert not origin_ok("null", "holybro-nx", None)
    assert not origin_ok("http://holybro-nx:8080", "holybro-nx", None)  # other port, other origin
    assert not origin_ok(None, "holybro-nx", "cross-site")


def test_rebinding_and_cross_site_are_refused(client):
    c, console = client
    calls = []
    console.recorder.set_auto = lambda enabled, who="": calls.append(enabled) or {"auto": enabled}
    assert c.get("/api/status", headers={"Host": "evil.example.com"}).status_code == 421
    r = c.post("/api/recorder/auto", json={"enabled": False}, headers={"Origin": "http://evil.example.com"})
    assert r.status_code == 403 and calls == []
    r = c.post("/api/recorder/auto", json={"enabled": False}, headers={"Origin": "http://testserver"})
    assert r.status_code == 200 and calls == [False]
    assert c.post("/api/missions/import", content=b"x", headers={"Content-Length": str(9 * 2**20)}).status_code == 413
    from starlette.websockets import WebSocketDisconnect
    with pytest.raises(WebSocketDisconnect):
        with c.websocket_connect("/ws", headers={"Origin": "http://evil.example.com"}) as ws:
            ws.receive_text()


def test_security_headers(client):
    c, _ = client
    for path in ("/", "/static/app.js", "/api/status"):
        h = c.get(path).headers
        assert h["x-content-type-options"] == "nosniff" and h["x-frame-options"] == "DENY", path
        csp = h["content-security-policy"]
        assert "script-src 'self';" in csp and "frame-ancestors 'none'" in csp and "unsafe-inline" not in csp, path
    assert "server" not in c.get("/").headers or "uvicorn" not in c.get("/").headers.get("server", "")


def test_delete_session(client, cfg):
    c, console = client
    root = cfg.flight_data / "sessions"
    keep, gone = root / "2026-12-14_100000", root / "2026-12-14_110000"
    for p in (keep, gone):
        p.mkdir(parents=True)
        (p / "mavlink_log_1.bin").write_bytes(b"x" * 1000)
    (console.missions.reports / "2026-12-14_110000.json").write_text("{}")
    (keep / ".recording-camera.lock").write_text("")                  # being recorded
    r = c.post("/api/sessions/2026-12-14_100000/delete", json={})
    assert r.status_code == 409 and keep.exists()
    r = c.post("/api/sessions/2026-12-14_110000/delete", json={"expect_bytes": 5})   # page saw another size
    assert r.status_code == 409 and gone.exists()
    r = c.post("/api/sessions/2026-12-14_110000/delete", json={"expect_bytes": 1000})
    assert r.status_code == 200 and not gone.exists() and keep.exists()
    assert not (console.missions.reports / "2026-12-14_110000.json").exists()
    assert c.post("/api/sessions/..%2Fsessions/delete", json={}).status_code == 404
    assert c.post("/api/sessions/2026-12-14_110000/delete", json={}).status_code == 404
    assert any("deleted by" in e["text"] for e in console.events.since(0))
