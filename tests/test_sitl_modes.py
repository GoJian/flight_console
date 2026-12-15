"""Stage C3 gate, SITL part, console side (ADR 0004; workspace record 0001).

The real console against the server's PX4 SITL through `fc-router sitl-stack --missions --modes`:
the next flight's mission is uploaded from the console (C2), the pilot's role (arm, start) is played
through QGC's endpoint, then in the air the console's Hold, Return and Land are used, each after its
checks and the 0.5 s hold; a second page stays view-only; the drone lands where Land was pressed.

Run: .venv/bin/python -m pytest -m sitl -s tests/test_sitl_modes.py
"""
from __future__ import annotations

import json
import math
import subprocess
import time
from pathlib import Path

import pytest
from fastapi.testclient import TestClient
from pymavlink import mavutil
from pymavlink.dialects.v20 import common as mav

from flight_console import config
from flight_console.app import Console, create_app

pytestmark = pytest.mark.sitl
FC_ROUTER = Path(__file__).resolve().parents[2] / "fc_router"
A, B = "page-a-" + "a" * 16, "page-b-" + "b" * 16


def H(page=A):
    return {"X-Console-Client": page, "Origin": "http://testserver"}


def offset(lat, lon, n, e):
    return lat + n / 111320.0, lon + e / (111320.0 * math.cos(math.radians(lat)))


def dist(a, b):
    return math.hypot((a[0] - b[0]) * 111320.0, (a[1] - b[1]) * 111320.0 * math.cos(math.radians(a[0])))


@pytest.fixture(scope="module")
def stack(tmp_path_factory):
    tmp = tmp_path_factory.mktemp("c3")
    sock = tmp / "fc-command.sock"
    p = subprocess.Popen([str(FC_ROUTER / ".venv/bin/fc-router"), "sitl-stack", "--missions", "--modes",
                          "--socket", str(sock)], cwd=FC_ROUTER, stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)
    try:
        info = json.loads(p.stdout.readline() or "{}")
        assert info.get("ready") and info.get("modes"), info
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
        host, port = info["qgc"].rsplit(":", 1)
        gcs = mavutil.mavlink_connection(f"udpout:{host}:{port}", source_system=245, source_component=190)
        with TestClient(create_app(console, manage_lifecycle=False)) as c:
            end = time.time() + 30
            while time.time() < end and not (console.vehicle.snapshot().get("link_ok") and console.vehicle.v.get("lat")):
                time.sleep(0.5)
            assert c.post("/api/control/take", headers=H()).json()["ok"]
            if console.vehicle.snapshot().get("armed"):
                assert step(c, "disarm")["ok"]
            yield {"c": c, "console": console, "gcs": gcs}
        console.fc.stop()
    finally:
        p.stdin.close()
        try:
            p.wait(60)
        except subprocess.TimeoutExpired:
            p.terminate()
            p.wait(10)


def step(c, op, page=A):
    p = c.post(f"/api/command/{op}/prepare", headers=H(page)).json()
    if not p.get("ok"):
        return p
    time.sleep(p["hold_s"])
    return c.post(f"/api/command/{op}/send", json={"token": p["token"]}, headers=H(page)).json()


def gcs_cmd(gcs, cmd, *params):
    p = list(params) + [0] * (7 - len(params))
    for _ in range(5):
        gcs.mav.heartbeat_send(mav.MAV_TYPE_GCS, mav.MAV_AUTOPILOT_INVALID, 0, 0, 0)
        gcs.mav.command_long_send(1, 1, cmd, 0, *p)
        a = gcs.recv_match(type="COMMAND_ACK", blocking=True, timeout=1.0)
        if a is not None and a.command == cmd and a.target_system == 245:
            return a
    return None


def wait(console, cond, timeout, c=None):
    """Like the page: it polls the status (every 2 s), which keeps its control."""
    end = time.time() + timeout
    while time.time() < end:
        if c is not None:
            c.get("/api/command/status", headers=H())
        v = console.vehicle.snapshot()
        if cond(v):
            return v
        time.sleep(0.3)
    return None


def test_hold_return_land_from_the_console(stack):
    c, console, gcs = stack["c"], stack["console"], stack["gcs"]
    home = (console.vehicle.v["lat"], console.vehicle.v["lon"])
    p = step(c, "hold")
    assert not p["ok"] and any(x["name"] == "Armed" and x["state"] == "fail" for x in p["checks"])
    pts = [home, offset(*home, 80, 0), offset(*home, 80, 80)]
    r = c.post("/api/missions/plan", json={"waypoints": [{"lat": a, "lon": b, "alt": 15} for a, b in pts],
                                           "cruiseSpeed": 5, "name": "c3", "simulate": False}, headers=H())
    assert r.status_code == 200, r.text
    time.sleep(2.1)
    r = step(c, "upload")
    print("\nupload:", r.get("text") or r)
    assert r["ok"], r
    # the pilot's part, through QGC's endpoint
    for _ in range(10):
        a = gcs_cmd(gcs, mav.MAV_CMD_COMPONENT_ARM_DISARM, 1)
        if a is not None and a.result == 0:
            break
        time.sleep(2)
    a = gcs_cmd(gcs, mav.MAV_CMD_MISSION_START, 0, 0)
    assert a is not None and a.result == 0, a
    v = wait(console, lambda v: v.get("armed") and (v.get("alt") or 0) > 10 and v.get("lat")
             and dist(home, (v["lat"], v["lon"])) > 40, 120, c)
    assert v, console.vehicle.snapshot()

    p = c.post("/api/command/hold/prepare", headers=H(B)).json()               # the other page
    assert not p["ok"] and "token" not in p

    time.sleep(1.1)
    r = step(c, "hold")
    print("hold:", r.get("text") or r)
    assert r["ok"], r
    v = wait(console, lambda v: (v.get("gs") or 9) < 0.5, 10, c)
    assert v, f"did not stop: {console.vehicle.snapshot().get('gs')}"
    here = (v["lat"], v["lon"])
    wait(console, lambda v: False, 4, c)
    v = console.vehicle.snapshot()
    print(f"stopped at {dist(home, here):.0f} m from home, drift {dist(here, (v['lat'], v['lon'])):.1f} m, mode {v.get('mode')}")
    assert dist(here, (v["lat"], v["lon"])) < 3

    time.sleep(1.1)
    d0 = dist(home, (v["lat"], v["lon"]))
    r = step(c, "return")
    print("return:", r.get("text") or r)
    assert r["ok"], r
    v = wait(console, lambda v: dist(home, (v["lat"], v["lon"])) < d0 - 15, 60, c)
    assert v, "not heading home"

    time.sleep(1.1)
    r = step(c, "land")
    where = (console.vehicle.v["lat"], console.vehicle.v["lon"])
    print("land:", r.get("text") or r)
    assert r["ok"], r
    v = wait(console, lambda v: v.get("armed") is False, 120, c)
    assert v, "did not land and disarm"
    print(f"landed {dist(home, (v['lat'], v['lon'])):.0f} m from home (Land pressed at {dist(home, where):.0f} m)")
    assert dist(home, (v["lat"], v["lon"])) > 10 and dist(where, (v["lat"], v["lon"])) < 15
