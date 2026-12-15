"""Stage C2 gate, SITL part, console side (ADR 0003; workspace record 0001).

The real console (missions, HTTP API, telemetry) against the server's PX4 SITL through fc_router's
`fc-router sitl-stack --missions` (router with mission messages on the command endpoint + fc-command),
run as a process:

- a mission planned on the map is uploaded from the page that has control, after the hold;
  fc-command reads it back, and PX4's copy read independently through QGC's endpoint is the same;
- a mission edited between the checks and the hold is not sent;
- a mission too far from the drone is blocked by fc-command's checks, shown on the page, not sent.

Run: .venv/bin/python -m pytest -m sitl -s tests/test_sitl_upload.py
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
A = "page-a-" + "a" * 16


def H(page=A):
    return {"X-Console-Client": page, "Origin": "http://testserver"}


@pytest.fixture(scope="module")
def stack(tmp_path_factory):
    tmp = tmp_path_factory.mktemp("c2")
    sock = tmp / "fc-command.sock"
    p = subprocess.Popen([str(FC_ROUTER / ".venv/bin/fc-router"), "sitl-stack", "--missions", "--socket", str(sock)],
                         cwd=FC_ROUTER, stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)
    try:
        info = json.loads(p.stdout.readline() or "{}")
        assert info.get("ready") and info.get("missions"), info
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
            if console.vehicle.snapshot().get("armed"):            # the simulator armed it at start
                r = step(c, "disarm")
                assert r["ok"], r
            yield {"c": c, "console": console, "gcs": gcs}
        console.fc.stop()
    finally:
        p.stdin.close()
        try:
            p.wait(60)
        except subprocess.TimeoutExpired:
            p.terminate()
            p.wait(10)


def step(c, op, edit=None):
    p = c.post(f"/api/command/{op}/prepare", headers=H()).json()
    if not p.get("ok"):
        return p
    if edit:
        edit()
    time.sleep(max(p["hold_s"], 2.1))                 # the hold; fc-command wants 2 s between commands
    return c.post(f"/api/command/{op}/send", json={"token": p["token"]}, headers=H()).json()


def offset(lat, lon, n, e):
    return lat + n / 111320.0, lon + e / (111320.0 * math.cos(math.radians(lat)))


def plan(c, console, far=False, name="sitl box"):
    lat, lon = console.vehicle.v["lat"], console.vehicle.v["lon"]
    pts = [(lat, lon), offset(lat, lon, 40, 0), offset(lat, lon, 40, 3000 if far else 30)]
    body = {"waypoints": [{"lat": a, "lon": b, "alt": 15} for a, b in pts], "cruiseSpeed": 5, "name": name,
            "simulate": False}
    r = c.post("/api/missions/plan", json=body, headers=H())
    assert r.status_code == 200, r.text
    return r.json()


def px4_mission(gcs) -> list:
    """PX4's mission read through QGC's endpoint (independent of fc-command)."""
    for _ in range(3):
        gcs.mav.heartbeat_send(mav.MAV_TYPE_GCS, mav.MAV_AUTOPILOT_INVALID, 0, 0, 0)
        gcs.mav.mission_request_list_send(1, 1, 0)
        c = gcs.recv_match(type="MISSION_COUNT", blocking=True, timeout=3)
        if c is not None and c.target_system == 245:
            break
    assert c is not None
    out = []
    for seq in range(c.count):
        it = None
        for _ in range(3):
            gcs.mav.mission_request_int_send(1, 1, seq, 0)
            it = gcs.recv_match(type="MISSION_ITEM_INT", blocking=True, timeout=1.5)
            if it is not None and it.seq == seq and it.target_system == 245:
                break
            it = None
        assert it is not None, f"item {seq}"
        out.append((it.command, round(it.x / 1e7, 6), round(it.y / 1e7, 6), round(it.z, 1)))
    gcs.mav.mission_ack_send(1, 1, 0, 0)
    return out


def test_upload_from_the_map(stack):
    c, console, gcs = stack["c"], stack["console"], stack["gcs"]
    m = plan(c, console)
    r = step(c, "upload")
    print("\nupload:", r.get("text") or r)
    assert r["ok"], r
    st = c.get("/api/command/status", headers=H()).json()
    assert st["px4_mission"]["id"] == m["id"]
    items = console.missions.fc_items(m["id"])
    want = [(i["command"], round(i["params"][4], 6), round(i["params"][5], 6), round(i["params"][6], 1))
            if i["command"] in (16, 22) else (i["command"], 0.0, 0.0, 0.0) for i in items]
    got = [(cmd, la, lo, z) if cmd in (16, 22) else (cmd, 0.0, 0.0, 0.0) for cmd, la, lo, z in px4_mission(gcs)]
    print("PX4 holds:", got)
    assert got == want


def test_mission_edited_after_the_checks_is_not_sent(stack):
    c, console, gcs = stack["c"], stack["console"], stack["gcs"]
    before = px4_mission(gcs)
    r = step(c, "upload", edit=lambda: plan(c, console, name="edited after the checks"))
    print("\nedited:", r.get("error"))
    assert not r["ok"] and "the mission changed" in r["error"]
    assert px4_mission(gcs) == before


def test_too_far_is_blocked_by_fc_command(stack):
    c, console, gcs = stack["c"], stack["console"], stack["gcs"]
    before = px4_mission(gcs)
    plan(c, console, far=True, name="3 km away")
    p = c.post("/api/command/upload/prepare", headers=H()).json()
    fails = {x["name"]: x["text"] for x in p["checks"] if x["state"] == "fail"}
    print("\nfar:", fails)
    assert not p["ok"] and "m from home" in fails.get("fc-command checks", "")
    assert px4_mission(gcs) == before
