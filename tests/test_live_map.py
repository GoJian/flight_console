"""The live map panel's server side: reads live-map.service's files, starts nothing."""
import json
import struct
import time

import pytest
from fastapi.testclient import TestClient

from flight_console import config
from flight_console.app import Console, create_app
from flight_console.camera import Camera
from flight_console.events import EventLog
from flight_console.live_map import LiveMap


def write_run(d, now=None, keeper=True):
    now = now or time.time()
    d.mkdir(parents=True, exist_ok=True)
    (d / "state.json").write_text(json.dumps({
        "schema": "aeromosaix.live_map/1", "time": now, "ok": True, "problems": ["mount not measured: camera"],
        "vslam": {"state": "tracking", "hz": 29.8, "pose": {"x": 1}}, "map": {"hz": 4.9},
        "sensors": {"camera": {"type": "realsense", "hz": 29.8}}}))
    if keeper:
        (d / "map.json").write_text(json.dumps({
            "schema": "aeromosaix.live_map.map/1", "time": now, "pose": {"x": 1.0, "y": 2.0, "z": 3.0, "yaw_deg": 10},
            "blocks": 4, "points": 900, "version": 7,
            "hazards": {"nearest_m": 2.5, "sectors": {"front": 2.5}, "up_m": None, "down_m": 3.0},
            "landing": {"sites": [{"x": 5, "y": 1, "z": 0, "dist_m": 4.1}]},
            "home": {"dist_m": 2.2, "clear_m": None},
            "product": {"dir": "/x/maps/run", "writing": True, "stopped": None, "blocks_written": 12, "snapshots": 1}}))
        js = json.dumps({"n": 1, "origin": [1, 2, 3], "scale": 0.01, "pose": {"x": 1}}).encode()
        (d / "view.bin").write_bytes(b"LMV1" + struct.pack("<I", len(js)) + js + struct.pack("<3h", 10, -20, 30))


def test_status_none_when_not_running_or_stale(tmp_path):
    lm = LiveMap(tmp_path / "run")
    assert lm.status() is None and lm.view() is None and not lm.running()
    write_run(tmp_path / "run", now=time.time() - 60)
    assert lm.status() is None


def test_status_combines_state_and_map(tmp_path):
    write_run(tmp_path / "run")
    st = LiveMap(tmp_path / "run").status()
    assert st["tracking"] == "tracking" and st["keeper"] is True and st["nearest_m"] == 2.5
    assert st["pose"]["y"] == 2.0 and st["sites"][0]["dist_m"] == 4.1 and st["product"]["blocks_written"] == 12
    write_run(tmp_path / "run2", keeper=False)
    st = LiveMap(tmp_path / "run2").status()
    assert st["keeper"] is False and st["sites"] == [] and st["pose"] == {"x": 1}


@pytest.fixture
def client(tmp_path):
    cfg = config.load(None, {"server": {"allowed_hosts": ["testserver"]},
                             "paths": {"flight_data": str(tmp_path / "data"), "workspace": str(tmp_path / "ws")},
                             "vsa_guard": {"autostart": False},
                             "missions": {"sim_api_key_file": str(tmp_path / "key")},
                             "live_map": {"run_dir": str(tmp_path / "run")}})
    console = Console(cfg, with_camera=False, with_fc=False)
    with TestClient(create_app(console, manage_lifecycle=False)) as c:
        yield c, tmp_path / "run"


def test_endpoints(client):
    c, run = client
    assert c.get("/api/status").json()["live_map"] is None
    assert c.get("/api/live_map/view").status_code == 204
    write_run(run)
    assert c.get("/api/status").json()["live_map"]["points"] == 900
    r = c.get("/api/live_map/view")
    assert r.status_code == 200 and r.content.startswith(b"LMV1")
    tag = r.headers["etag"]
    assert c.get("/api/live_map/view", headers={"If-None-Match": tag}).status_code == 304
    assert c.get("/api/live_map").json()["map"]["version"] == 7
    assert "default-src 'self'" in r.headers["content-security-policy"]


def test_preview_camera_is_not_started_while_the_live_map_holds_it(cfg):
    cam = Camera(cfg, EventLog(), live_map=lambda: True)
    started = []
    cam.preview = None
    import flight_console.camera as C
    orig = C.Child
    C.Child = lambda *a, **k: started.append(a) or orig(*a, **k)
    try:
        cam._start_preview()
    finally:
        C.Child = orig
    assert started == [] and cam.status()["source"] == "live map"


def test_reset_restarts_only_the_live_map_and_refuses_when_busy(client):
    import subprocess
    c, run = client
    console = c.app.state.console if hasattr(c.app.state, "console") else None
    lm = next(r.endpoint for r in c.app.routes if getattr(r, "path", "") == "/api/live_map/reset").__closure__
    calls = []
    from flight_console.live_map import LiveMap
    target = None
    for cell in lm:
        if hasattr(cell.cell_contents, "live_map"):
            target = cell.cell_contents
    assert target is not None
    target.live_map._run = lambda argv, **kw: calls.append(argv) or subprocess.CompletedProcess(argv, 0, "", "")
    r = c.post("/api/live_map/reset")
    assert r.status_code == 200 and calls == [["systemctl", "restart", "--no-block", "live-map.service"]]
    r = c.post("/api/live_map/reset")                       # again at once: refused, nothing run
    assert r.status_code == 409 and "just reset" in r.json()["detail"] and len(calls) == 1
    target.live_map.last_reset = 0
    target.vehicle.v["armed"] = True
    r = c.post("/api/live_map/reset")
    assert r.status_code == 409 and "armed" in r.json()["detail"] and len(calls) == 1
    target.vehicle.v["armed"] = False
    target.live_map._run = lambda argv, **kw: subprocess.CompletedProcess(argv, 1, "", "Access denied")
    r = c.post("/api/live_map/reset")
    assert r.status_code == 409 and "Access denied" in r.json()["detail"]
    assert isinstance(target.live_map, LiveMap)


def test_pause_and_resume_stop_and_start_only_the_live_map(tmp_path):
    import subprocess
    cfg = config.load(None, {"server": {"allowed_hosts": ["testserver"]},
                             "paths": {"flight_data": str(tmp_path / "data"), "workspace": str(tmp_path / "ws")},
                             "vsa_guard": {"autostart": False},
                             "missions": {"sim_api_key_file": str(tmp_path / "key")},
                             "live_map": {"run_dir": str(tmp_path / "run")}})
    console = Console(cfg, with_camera=False, with_fc=False)
    calls = []

    def run(argv, **kw):
        calls.append(argv)
        return subprocess.CompletedProcess(argv, 3 if argv[1] == "is-active" else 0, "inactive\n", "")
    console.live_map._run = run
    with TestClient(create_app(console, manage_lifecycle=False)) as c:
        assert c.post("/api/live_map/pause", json={"paused": True}).json()["paused"] is True
        assert c.post("/api/live_map/pause", json={"paused": False}).json()["paused"] is False
        assert [a for a in calls if a[1] != "is-active"] == [["systemctl", "stop", "--no-block", "live-map.service"],
                                                             ["systemctl", "start", "--no-block", "live-map.service"]]
        assert console.live_map.service() == "inactive"
        console.vehicle.v["armed"] = True
        r = c.post("/api/live_map/pause", json={"paused": True})
        assert r.status_code == 409 and "armed" in r.json()["detail"]
        texts = [e["text"] for e in console.events.since(0)]
        assert any("live map paused" in x for x in texts) and any("live map resumed" in x for x in texts)


def test_power_restarts_or_powers_off_only_when_idle(client):
    import subprocess, time
    c, _ = client
    target = next(cell.cell_contents for r in c.app.routes if getattr(r, "path", "") == "/api/system/power"
                  for cell in r.endpoint.__closure__ if hasattr(cell.cell_contents, "power"))
    calls = []
    target.power._run = lambda argv, **kw: calls.append(argv) or subprocess.CompletedProcess(argv, 0, "", "")
    target.power.delay_s = 0.05
    assert c.post("/api/system/power", json={"action": "halt"}).status_code == 400
    target.vehicle.v["armed"] = True
    r = c.post("/api/system/power", json={"action": "reboot"})
    assert r.status_code == 409 and "armed" in r.json()["detail"] and calls == []
    target.vehicle.v["armed"] = False
    r = c.post("/api/system/power", json={"action": "reboot"})
    assert r.status_code == 200
    time.sleep(0.3)
    assert calls == [["systemctl", "reboot", "--dry-run"], ["systemctl", "reboot"]]
    r = c.post("/api/system/power", json={"action": "poweroff"})        # one at a time
    assert r.status_code == 409 and "already" in r.json()["detail"]


def test_power_reports_a_refused_check(client):
    import subprocess
    c, _ = client
    target = next(cell.cell_contents for r in c.app.routes if getattr(r, "path", "") == "/api/system/power"
                  for cell in r.endpoint.__closure__ if hasattr(cell.cell_contents, "power"))
    target.power._run = lambda argv, **kw: subprocess.CompletedProcess(argv, 1, "", "Access denied")
    r = c.post("/api/system/power", json={"action": "poweroff"})
    assert r.status_code == 409 and "Access denied" in r.json()["detail"] and target.power.pending is None
