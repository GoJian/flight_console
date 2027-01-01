"""Hold / Return / Land pressed in a real browser (ADR 0004 UI change, 2027-01-01), against PX4 SITL.

The console serves its page on a local port (uvicorn) against the server's PX4 SITL through
`fc-router sitl-stack --missions --modes`; headless Chromium, driven over the DevTools protocol, takes
control and presses the real buttons with mouse events: a short press on Hold sends nothing; a full
press-and-hold on Hold stops the drone, on Return heads it home, on Land lands it where it is. The pilot's
part (arm, mission start) goes through QGC's endpoint, as in test_sitl_modes.

Run: .venv/bin/python -m pytest -m sitl -s tests/test_sitl_browser_modes.py
"""
from __future__ import annotations

import asyncio
import itertools
import json
import os
import shutil
import socket
import subprocess
import threading
import time
import urllib.request
from pathlib import Path

import httpx
import pytest
import uvicorn
import websockets
from pymavlink import mavutil
from pymavlink.dialects.v20 import common as mav

from flight_console import config
from flight_console.app import Console, create_app
from test_sitl_modes import A, FC_ROUTER, dist, gcs_cmd, offset

pytestmark = pytest.mark.sitl
CHROMIUM = shutil.which("chromium") or "/snap/bin/chromium"
PROFILE = Path.home() / "snap" / "chromium" / "common" / "sitl-cdp-profile"   # snap chromium writes only here


def free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


class Page:
    """A minimal DevTools-protocol client for one page."""

    def __init__(self, ws):
        self.ws, self.ids = ws, itertools.count(1)

    async def call(self, method, **params):
        i = next(self.ids)
        await self.ws.send(json.dumps({"id": i, "method": method, "params": params}))
        while True:
            m = json.loads(await self.ws.recv())
            if m.get("id") == i:
                if "error" in m:
                    raise RuntimeError(f"{method}: {m['error']}")
                return m.get("result", {})

    async def js(self, expr):
        r = await self.call("Runtime.evaluate", expression=expr, returnByValue=True, awaitPromise=True)
        return r.get("result", {}).get("value")

    async def until(self, expr, timeout, what):
        end = time.time() + timeout
        while time.time() < end:
            if await self.js(expr):
                return
            await asyncio.sleep(0.2)
        raise AssertionError(f"timed out waiting for {what}; note: {await self.note()}")

    async def note(self):
        return await self.js("document.getElementById('cmd-note').textContent")

    async def press(self, button_id, hold_s):
        r = await self.js(f"(() => {{ const b = document.getElementById('{button_id}'); b.scrollIntoView({{block: 'center'}});"
                          " const r = b.getBoundingClientRect(); return [r.x + r.width / 2, r.y + r.height / 2]; })()")
        x, y = r
        await self.call("Input.dispatchMouseEvent", type="mouseMoved", x=x, y=y)
        await self.call("Input.dispatchMouseEvent", type="mousePressed", x=x, y=y, button="left", clickCount=1)
        await asyncio.sleep(hold_s)
        await self.call("Input.dispatchMouseEvent", type="mouseReleased", x=x, y=y, button="left", clickCount=1)


@pytest.fixture(scope="module")
def served(tmp_path_factory):
    tmp = tmp_path_factory.mktemp("browser")
    sock = tmp / "fc-command.sock"
    p = subprocess.Popen([str(FC_ROUTER / ".venv/bin/fc-router"), "sitl-stack", "--missions", "--modes",
                          "--socket", str(sock)], cwd=FC_ROUTER, stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)
    server = None
    try:
        info = json.loads(p.stdout.readline() or "{}")
        assert info.get("ready") and info.get("modes"), info
        port = free_port()
        cfg = config.load(None, {
            "server": {"allowed_hosts": ["127.0.0.1"]},
            "paths": {"flight_data": str(tmp / "data"), "workspace": str(tmp / "ws")},
            "vsa_guard": {"autostart": False},
            "missions": {"sim_api_key_file": str(tmp / "key")},
            "fc": {"source": f"udp:{info['console_port']}", "forward": {}},
            "commands": {"enabled": True, "socket": str(sock)},
        })
        console = Console(cfg, with_camera=False, with_fc=True)
        console.commands.router_status = lambda: {"state": "running", "fresh": True}
        console.fc.start()
        server = uvicorn.Server(uvicorn.Config(create_app(console, manage_lifecycle=False), host="127.0.0.1",
                                               port=port, log_level="warning"))
        threading.Thread(target=server.run, daemon=True).start()
        base = f"http://127.0.0.1:{port}"
        end = time.time() + 30
        while time.time() < end and not (console.vehicle.snapshot().get("link_ok") and console.vehicle.v.get("lat")):
            time.sleep(0.5)
        host, gport = info["qgc"].rsplit(":", 1)
        gcs = mavutil.mavlink_connection(f"udpout:{host}:{gport}", source_system=245, source_component=190)
        yield {"base": base, "console": console, "gcs": gcs}
    finally:
        if server is not None:
            server.should_exit = True
        p.stdin.close()
        try:
            p.wait(60)
        except subprocess.TimeoutExpired:
            p.terminate()
            p.wait(10)


def api(base, op_path, body=None, method="POST"):
    h = {"X-Console-Client": A, "Origin": base}
    r = httpx.request(method, f"{base}/api/{op_path}", json=body, headers=h, timeout=120)
    return r.json()


def api_step(base, op):
    p = api(base, f"command/{op}/prepare", {})
    assert p.get("ok"), [c for c in p.get("checks", []) if c["state"] == "fail"] or p
    time.sleep(p["hold_s"])
    return api(base, f"command/{op}/send", {"token": p["token"]})


def test_hold_return_land_pressed_in_the_browser(served):
    base, console, gcs = served["base"], served["console"], served["gcs"]
    home = (console.vehicle.v["lat"], console.vehicle.v["lon"])
    # the next flight's mission, uploaded through the API by another client, which then lets go of control
    assert api(base, "control/take")["ok"]
    if console.vehicle.snapshot().get("armed"):            # a previous run may have left SITL armed on the ground
        assert api_step(base, "disarm")["ok"]
        time.sleep(1.5)
    pts = [home, offset(*home, 80, 0), offset(*home, 80, 80)]
    r = httpx.post(f"{base}/api/missions/plan", json={"waypoints": [{"lat": a, "lon": b, "alt": 15} for a, b in pts],
                   "cruiseSpeed": 5, "name": "browser", "simulate": False},
                   headers={"X-Console-Client": A, "Origin": base}, timeout=60)
    assert r.status_code == 200, r.text
    time.sleep(2.1)
    r = api_step(base, "upload")
    assert r["ok"], r
    assert api(base, "control/release").get("ok", True)

    PROFILE.mkdir(parents=True, exist_ok=True)
    dport = free_port()
    chrome = subprocess.Popen([CHROMIUM, "--headless=new", "--disable-gpu", "--no-sandbox", f"--remote-debugging-port={dport}",
                               f"--user-data-dir={PROFILE}", "--window-size=1400,1000", "about:blank"],
                              stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
    try:
        asyncio.run(_drive(base, dport, console, gcs, home))
    finally:
        os.killpg(chrome.pid, 15)
        chrome.wait(20)


async def _drive(base, dport, console, gcs, home):
    end = time.time() + 30
    while True:
        try:
            targets = json.load(urllib.request.urlopen(f"http://127.0.0.1:{dport}/json", timeout=2))
            ws_url = next(t["webSocketDebuggerUrl"] for t in targets if t["type"] == "page")
            break
        except Exception:   # noqa: BLE001 - chromium still starting
            if time.time() > end:
                raise
            await asyncio.sleep(0.5)
    async with websockets.connect(ws_url, max_size=None) as ws:
        pg = Page(ws)
        await pg.call("Page.navigate", url=base + "/")
        await pg.until("document.readyState === 'complete' && !!document.getElementById('btn-control')", 20, "the page")
        await pg.until("!document.getElementById('btn-control').disabled", 20, "Take control enabled")
        await pg.press("btn-control", 0.05)
        await pg.until("document.getElementById('btn-control').textContent.includes('Release')", 10, "control taken")
        await pg.until("!document.getElementById('modebtns').hidden", 10, "the mode buttons")
        assert await pg.js("document.getElementById('btn-hold').disabled"), "Hold usable while disarmed"

        # the pilot's part, through QGC's endpoint: arm, start the mission
        for _ in range(10):
            a = gcs_cmd(gcs, mav.MAV_CMD_COMPONENT_ARM_DISARM, 1)
            if a is not None and a.result == 0:
                break
            await asyncio.sleep(2)
        a = gcs_cmd(gcs, mav.MAV_CMD_MISSION_START, 0, 0)
        assert a is not None and a.result == 0, a
        end = time.time() + 120
        while True:
            v = console.vehicle.snapshot()
            if v.get("armed") and (v.get("alt") or 0) > 10 and v.get("lat") and dist(home, (v["lat"], v["lon"])) > 40:
                break
            assert time.time() < end, v
            await asyncio.sleep(0.5)
        await pg.until("!document.getElementById('btn-hold').disabled", 10, "Hold enabled in flight")
        print(f"\nin the air, mode {v.get('mode')}, {dist(home, (v['lat'], v['lon'])):.0f} m from home")

        # a short press sends nothing
        mode0 = console.vehicle.snapshot().get("mode")
        await pg.press("btn-hold", 0.2)
        await asyncio.sleep(1.5)
        note = await pg.note()
        print("short press:", note)
        assert "nothing sent" in note, note
        assert console.vehicle.snapshot().get("mode") == mode0 and (console.vehicle.snapshot().get("gs") or 0) > 1

        # Hold: press and hold until the fill completes
        await pg.press("btn-hold", 1.2)
        await pg.until("document.getElementById('cmd-note').classList.contains('good')", 15, "Hold accepted")
        print("hold:", await pg.note())
        end = time.time() + 10
        while (console.vehicle.snapshot().get("gs") or 9) > 0.5:
            assert time.time() < end, f"did not stop: {console.vehicle.snapshot().get('gs')}"
            await asyncio.sleep(0.3)
        v = console.vehicle.snapshot()
        print(f"stopped, mode {v.get('mode')}, {dist(home, (v['lat'], v['lon'])):.0f} m from home")

        # Return: heads home
        await asyncio.sleep(1.2)
        d0 = dist(home, (v["lat"], v["lon"]))
        await pg.press("btn-return", 1.2)
        await pg.until("document.getElementById('cmd-note').classList.contains('good')", 15, "Return accepted")
        print("return:", await pg.note())
        end = time.time() + 60
        while dist(home, (console.vehicle.v["lat"], console.vehicle.v["lon"])) > d0 - 15:
            assert time.time() < end, "not heading home"
            await asyncio.sleep(0.5)

        # Land: where it is
        await asyncio.sleep(1.2)
        where = (console.vehicle.v["lat"], console.vehicle.v["lon"])
        await pg.press("btn-land", 1.2)
        await pg.until("document.getElementById('cmd-note').classList.contains('good')", 15, "Land accepted")
        print("land:", await pg.note())
        end = time.time() + 120
        while console.vehicle.snapshot().get("armed") is not False:
            assert time.time() < end, "did not land and disarm"
            await asyncio.sleep(0.5)
        v = console.vehicle.snapshot()
        print(f"landed {dist(home, (v['lat'], v['lon'])):.0f} m from home (Land pressed at {dist(home, where):.0f} m)")
        assert dist(home, (v["lat"], v["lon"])) > 10 and dist(where, (v["lat"], v["lon"])) < 15
