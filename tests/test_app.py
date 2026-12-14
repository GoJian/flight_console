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
