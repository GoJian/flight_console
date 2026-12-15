"""Stage C4 gate, SITL part, console side (ADR 0005; workspace record 0001).

The real console against the server's PX4 SITL through `fc-router sitl-stack --missions --modes
--start`: the next flight's mission is uploaded (C2) and started from the console (pilot-ready tick,
3 s hold); without the tick it is blocked; the other page is view-only. In the air the console's Hold
(C3) stops it and Continue resumes it; the mission's own Return lands it at home.

Run: .venv/bin/python -m pytest -m sitl -s tests/test_sitl_start.py
"""
from __future__ import annotations

import json
import subprocess
import time

import pytest
from fastapi.testclient import TestClient
from test_sitl_modes import FC_ROUTER, A, B, H, dist, offset, wait

from flight_console import config
from flight_console.app import Console, create_app

pytestmark = pytest.mark.sitl


def step(c, op, page=A, ready=False):
    p = c.post(f"/api/command/{op}/prepare", json={"pilot_ready": ready}, headers=H(page)).json()
    if not p.get("ok"):
        return p
    time.sleep(p["hold_s"])
    return c.post(f"/api/command/{op}/send", json={"token": p["token"], "pilot_ready": ready}, headers=H(page)).json()


@pytest.fixture(scope="module")
def stack(tmp_path_factory):
    tmp = tmp_path_factory.mktemp("c4")
    sock = tmp / "fc-command.sock"
    p = subprocess.Popen([str(FC_ROUTER / ".venv/bin/fc-router"), "sitl-stack", "--missions", "--modes", "--start",
                          "--socket", str(sock)], cwd=FC_ROUTER, stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)
    try:
        info = json.loads(p.stdout.readline() or "{}")
        assert info.get("ready") and info.get("start"), info
        cfg = config.load(None, {
            "server": {"allowed_hosts": ["testserver"]},
            "paths": {"flight_data": str(tmp / "data"), "workspace": str(tmp / "ws")},
            "vsa_guard": {"autostart": False},
            "missions": {"sim_api_key_file": str(tmp / "key")},
            "fc": {"source": f"udp:{info['console_port']}", "forward": {}},
            "commands": {"enabled": True, "socket": str(sock)},
        })
        console = Console(cfg, with_camera=False, with_fc=True)
        console.commands.router_status = lambda: {"state": "running", "fresh": True}
        console.fc.start()
        with TestClient(create_app(console, manage_lifecycle=False)) as c:
            end = time.time() + 30
            while time.time() < end and not (console.vehicle.snapshot().get("link_ok") and console.vehicle.v.get("lat")):
                time.sleep(0.5)
            assert c.post("/api/control/take", headers=H()).json()["ok"]
            if console.vehicle.snapshot().get("armed"):
                assert step(c, "disarm")["ok"]
            yield {"c": c, "console": console}
        console.fc.stop()
    finally:
        p.stdin.close()
        try:
            p.wait(60)
        except subprocess.TimeoutExpired:
            p.terminate()
            p.wait(10)


def failed(p):
    return [x["name"] for x in p.get("checks", []) if x["state"] == "fail"]


def test_start_hold_continue_from_the_console(stack):
    c, console = stack["c"], stack["console"]
    home = (console.vehicle.v["lat"], console.vehicle.v["lon"])
    pts = [home, offset(*home, 60, 0), offset(*home, 60, 60)]
    r = c.post("/api/missions/plan", json={"waypoints": [{"lat": a, "lon": b, "alt": 15} for a, b in pts],
                                           "cruiseSpeed": 5, "name": "c4", "simulate": False}, headers=H())
    assert r.status_code == 200, r.text
    p = step(c, "start", ready=True)
    assert "Mission on PX4" in failed(p), p                       # not uploaded yet
    time.sleep(2.1)
    r = step(c, "upload")
    print("\nupload:", r.get("text") or r)
    assert r["ok"], r
    time.sleep(2.1)
    assert "Pilot ready" in failed(step(c, "start", ready=False))
    p = c.post("/api/command/start/prepare", json={"pilot_ready": True}, headers=H(B)).json()
    assert not p["ok"] and "Control" in failed(p)                 # the other page
    p = c.post("/api/command/start/prepare", json={"pilot_ready": True}, headers=H()).json()
    print("checks:", "; ".join(f"{x['name']}: {x['state']}" for x in p["checks"]))
    assert p["ok"], failed(p)
    time.sleep(p["hold_s"])
    r = c.post("/api/command/start/send", json={"token": p["token"], "pilot_ready": True}, headers=H()).json()
    print("start:", r.get("text") or r)
    assert r["ok"], r
    v = wait(console, lambda v: v.get("armed") and (v.get("alt") or 0) > 10 and v.get("lat")
             and dist(home, (v["lat"], v["lon"])) > 25, 120, c)
    assert v, console.vehicle.snapshot()

    time.sleep(1.1)
    assert "Mode" in failed(step(c, "continue"))                  # in Mission, not Hold
    time.sleep(1.1)
    r = step(c, "hold")
    assert r["ok"], r
    v = wait(console, lambda v: (v.get("gs") or 9) < 0.5, 10, c)
    assert v, "did not stop"
    here = (v["lat"], v["lon"])
    wait(console, lambda v: False, 2.5, c)                        # the status shows Hold
    time.sleep(1.1)
    r = step(c, "continue")
    print("continue:", r.get("text") or r)
    assert r["ok"], r
    v = wait(console, lambda v: dist(here, (v["lat"], v["lon"])) > 10, 30, c)
    assert v, "did not move on after Continue"

    v = wait(console, lambda v: v.get("armed") is False, 240, c)
    assert v, f"the mission did not end landed: {console.vehicle.snapshot()}"
    print(f"landed {dist(home, (v['lat'], v['lon'])):.1f} m from home")
    assert dist(home, (v["lat"], v["lon"])) < 5
