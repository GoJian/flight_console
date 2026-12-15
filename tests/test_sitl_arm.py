"""Stage C1 gate, SITL part, console side (ADR 0002 §6; workspace record 0001).

The real console (HTTP API, Vehicle fed by the router's console endpoint) against the server's
PX4 SITL through fc_router's `fc-router sitl-stack` (router with the command endpoint +
fc-command), run as a process (components are not imported across repos):

- arm accepted and disarm, from the page that has control, after the hold;
- arm denied by PX4, shown with its result;
- a lost link between the two steps: refused, nothing sent;
- two pages at once: the second is view-only;
- a token replayed or late: refused, nothing sent.

Run: .venv/bin/python -m pytest -m sitl -s tests/test_sitl_arm.py
"""
from __future__ import annotations

import json
import os
import signal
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


@pytest.fixture(scope="module")
def stack(tmp_path_factory):
    tmp = tmp_path_factory.mktemp("c1")
    sock = tmp / "fc-command.sock"
    p = subprocess.Popen([str(FC_ROUTER / ".venv/bin/fc-router"), "sitl-stack", "--socket", str(sock)],
                         cwd=FC_ROUTER, stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)
    try:
        line = p.stdout.readline()
        assert line, "sitl-stack did not start"
        info = json.loads(line)
        assert info["ready"], info
        cfg = config.load(None, {
            "server": {"allowed_hosts": ["testserver"]},
            "paths": {"flight_data": str(tmp / "data"), "workspace": str(tmp / "ws")},
            "vsa_guard": {"autostart": False},
            "missions": {"sim_api_key_file": str(tmp / "key")},
            "fc": {"source": f"udp:{info['console_port']}", "forward": {}},
            "commands": {"enabled": True, "socket": str(sock)},
        })
        console = Console(cfg, with_camera=False, with_fc=True)
        # the SITL stack runs the router without fc_router's supervisor (no /run/fc-router/status.json of its own)
        console.commands.router_status = lambda: {"state": "running", "fresh": True}
        console.fc.start()
        app = create_app(console, manage_lifecycle=False)
        host, port = info["qgc"].rsplit(":", 1)
        gcs = mavutil.mavlink_connection(f"udpout:{host}:{port}", source_system=245, source_component=190)
        with TestClient(app) as client:
            end = time.time() + 30
            while time.time() < end and not (console.vehicle.snapshot().get("link_ok")
                                             and console.vehicle.snapshot().get("landed")):
                time.sleep(0.5)
            yield {"c": client, "console": console, "info": info, "gcs": gcs}
        console.fc.stop()
    finally:
        p.stdin.close()
        try:
            p.wait(60)
        except subprocess.TimeoutExpired:
            p.terminate()
            p.wait(10)


def H(page):
    return {"X-Console-Client": page, "Origin": "http://testserver"}


def armed(stack):
    return bool(stack["console"].vehicle.snapshot().get("armed"))


def wait_armed(stack, want, timeout=6.0):
    end = time.time() + timeout
    while time.time() < end and armed(stack) is not want:
        time.sleep(0.2)
    return armed(stack) is want


def do(stack, op, page=A, hold=None):
    c = stack["c"]
    p = c.post(f"/api/command/{op}/prepare", headers=H(page)).json()
    if not p.get("ok"):
        return p
    time.sleep(p["hold_s"] if hold is None else hold)
    time.sleep(2.1)                                  # fc-command: 2 s between commands
    return c.post(f"/api/command/{op}/send", json={"token": p["token"]}, headers=H(page)).json()


def fc_last(stack):
    return stack["c"].get("/api/command/status", headers=H(A)).json()["last"]


def test_telemetry_and_control(stack):
    c = stack["c"]
    v = stack["console"].vehicle.snapshot()
    print("\nstack:", stack["info"], "\nfc link:", stack["console"].fc.status, "\nvehicle:", {k: v.get(k) for k in ("link_ok", "hb_age", "landed", "armed", "mode")})
    assert v["link_ok"] and v["landed"] == "ON_GROUND"
    assert c.post("/api/control/take", headers=H(A)).json()["ok"]
    st = c.get("/api/command/status", headers=H(A)).json()
    assert st["controller"]["mine"] and st["fc_command"] and st["fc_enabled"]


def test_disarm_then_arm_then_disarm(stack):
    if armed(stack):                                   # the simulator armed it at start
        r = do(stack, "disarm")
        print("\ndisarm:", r.get("text") or r)
        assert r["ok"] and wait_armed(stack, False)
    r = do(stack, "arm")
    print("arm:", r.get("text") or r)
    assert r["ok"] and wait_armed(stack, True)
    r = do(stack, "disarm")
    print("disarm:", r.get("text") or r)
    assert r["ok"] and wait_armed(stack, False)


def test_second_page_is_view_only(stack):
    c = stack["c"]
    r = c.post("/api/control/take", headers=H(B)).json()
    assert not r["ok"] and "has control" in r["error"]
    p = c.post("/api/command/arm/prepare", headers=H(B)).json()
    assert not p["ok"] and "token" not in p
    assert c.get("/api/command/status", headers=H(B)).json()["controller"]["mine"] is False


def test_token_replayed_or_late_sends_nothing(stack):
    c = stack["c"]
    assert not armed(stack)
    time.sleep(2.1)
    p = c.post("/api/command/arm/prepare", headers=H(A)).json()
    assert p["ok"], p
    time.sleep(2.0)
    r = c.post("/api/command/arm/send", json={"token": p["token"]}, headers=H(A)).json()
    assert r["ok"] and wait_armed(stack, True)
    last = fc_last(stack)
    replay = c.post("/api/command/arm/send", json={"token": p["token"]}, headers=H(A)).json()
    assert not replay["ok"] and "no such token" in replay["error"]
    r = do(stack, "disarm")
    assert r["ok"] and wait_armed(stack, False)
    p = c.post("/api/command/arm/prepare", headers=H(A)).json()
    for _ in range(11):                               # the page stays alive, the token ages
        time.sleep(1)
        c.get("/api/command/status", headers=H(A))
    late = c.post("/api/command/arm/send", json={"token": p["token"]}, headers=H(A)).json()
    print("\nreplay:", replay["error"], "| late:", late["error"])
    assert not late["ok"] and "expired" in late["error"]
    assert not armed(stack)
    assert last is not None


def test_link_lost_between_the_steps(stack):
    c, info = stack["c"], stack["info"]
    time.sleep(2.1)
    p = c.post("/api/command/arm/prepare", headers=H(A)).json()
    assert p["ok"], p
    os.kill(info["router_pid"], signal.SIGSTOP)        # the link to PX4 freezes
    try:
        time.sleep(3.5)
        r = c.post("/api/command/arm/send", json={"token": p["token"]}, headers=H(A)).json()
        print("\nlink lost:", r["error"])
        assert not r["ok"] and ("PX4 link" in r["error"] or "changed" in r["error"])
    finally:
        os.kill(info["router_pid"], signal.SIGCONT)
    end = time.time() + 10
    while time.time() < end and not stack["console"].vehicle.snapshot()["link_ok"]:
        time.sleep(0.2)
    assert not armed(stack)


def test_px4_denies_and_the_page_is_told(stack):
    """AUTO.LAND is not armable: PX4's answer reaches the operator."""
    gcs = stack["gcs"]
    for _ in range(3):
        gcs.mav.heartbeat_send(mav.MAV_TYPE_GCS, mav.MAV_AUTOPILOT_INVALID, 0, 0, 0)
        gcs.mav.command_long_send(1, 1, mav.MAV_CMD_DO_SET_MODE, 0, mav.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 4, 6, 0, 0, 0, 0)
        time.sleep(0.5)
    end = time.time() + 5
    while time.time() < end and stack["console"].vehicle.snapshot().get("mode") not in ("LAND", "AUTO.LAND", "AUTO_LAND"):
        time.sleep(0.2)
    print("\nmode:", stack["console"].vehicle.snapshot().get("mode"))
    try:
        r = do(stack, "arm")
        print("arm in LAND:", r.get("text") or r)
        assert not r["ok"] and "not done" in r["text"]
        assert not armed(stack)
    finally:
        gcs.mav.command_long_send(1, 1, mav.MAV_CMD_DO_SET_MODE, 0, mav.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 4, 3, 0, 0, 0, 0)
