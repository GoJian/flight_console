"""Arm/disarm from the console (ADR 0002 §2-5): control, checks, one-time tokens, send once."""
import pytest
from fastapi.testclient import TestClient

from flight_console.app import Console, create_app
from flight_console.commands import CommandControl
from flight_console.events import EventLog

A, B = "a" * 20, "b" * 20                      # two pages


class Clock:
    def __init__(self):
        self.t = 1000.0

    def __call__(self):
        return self.t


class FakeFc:
    """fc-command over its socket: status, and arm/disarm results."""

    def __init__(self, enabled=True, rc=True, accept=True, missions=True, mission_problems=(), modes=True,
                 px4_mode=(4, 4), start=True, px4_mission=None):
        self.enabled, self.rc, self.accept = enabled, rc, accept
        self.missions, self.mission_problems = missions, list(mission_problems)
        self.sent, self.checked = [], []
        self.modes, self.px4_mode = modes, px4_mode
        self.start, self.px4_mission = start, px4_mission

    def __call__(self, path, req, timeout=10.0):
        if req["op"] == "status":
            return {"ok": True, "enabled": self.enabled, "require_rc": True, "vehicle": {"rc_ok": self.rc},
                    "missions": self.missions, "modes": self.modes, "px4_mode": list(self.px4_mode),
                    "start": self.start, "px4_mission": self.px4_mission}
        if req["op"] == "check_mission":
            self.checked.append(req)
            return {"ok": not self.mission_problems, "problems": self.mission_problems}
        self.sent.append(req)
        if req["op"] in ("hold", "return", "land"):
            names = {"hold": "Hold (AUTO.LOITER)", "return": "Return (AUTO.RTL)", "land": "Land (AUTO.LAND)"}
            return ({"ok": True, "ack": "MAV_RESULT_ACCEPTED", "mode": names[req["op"]]} if self.accept else
                    {"ok": False, "ack": "MAV_RESULT_ACCEPTED", "note": "accepted, but PX4 did not report the mode within 3 s (the pilot may have switched)"})
        if req["op"] == "start_mission":
            return ({"ok": True, "steps": [{"step": "arm", "ack": "MAV_RESULT_ACCEPTED", "ok": True},
                                           {"step": "mission_start", "ack": "MAV_RESULT_ACCEPTED", "ok": True}]}
                    if self.accept else {"ok": False, "refused": "PX4's mission is not the console's (upload it again)"})
        if req["op"] == "continue_mission":
            return {"ok": True, "ack": "MAV_RESULT_ACCEPTED"} if self.accept else {"ok": False, "refused": "continue only from Hold"}
        if req["op"] == "upload_mission":
            return ({"ok": True, "count": len(req["items"]), "upload": {"result": "MAV_MISSION_ACCEPTED", "seconds": 0.4},
                     "readback": "same"} if self.accept else
                    {"ok": False, "upload": {"result": "MAV_MISSION_ACCEPTED"}, "readback": ["item 3: param 7 is 35.0, sent 30.0"]})
        if self.accept:
            return {"ok": True, "ack": "MAV_RESULT_ACCEPTED", "after": {"armed": req["op"] == "arm"}}
        return {"ok": False, "ack": "MAV_RESULT_DENIED", "texts": ["Arming denied: high throttle"]}


class FakeVehicle:
    """Like flight_console.vehicle.Vehicle: state in .v, link figures only in snapshot()."""

    def __init__(self, v):
        self.v = v

    def snapshot(self):
        return dict(self.v)


def ready_vehicle(**kw):
    v = {"armed": False, "mode": "MANUAL", "landed": "ON_GROUND", "hb_age": 0.4, "link_ok": True,
         "bat_pct": 80, "gps_fix": 0, "sats": 0, "ekf_ok": True, "loss_pct": 0.0}
    v.update(kw)
    return FakeVehicle(v)


@pytest.fixture
def cc(tmp_path):
    def make(fc=None, vehicle=None, router=None, enabled=True, mission="default"):
        clock = Clock()
        fc = fc or FakeFc()
        box = {"m": MISSION if mission == "default" else mission}
        c = CommandControl({"enabled": enabled, "socket": "/x"}, EventLog(tmp_path / "ev.jsonl"),
                           vehicle or ready_vehicle(), lambda: router or {"state": "running", "fresh": True},
                           clock=clock, client=fc, staged_mission=lambda: box["m"])
        c.box = box
        return c, clock, fc
    return make


MISSION = {"id": "m1", "name": "box", "simulated": True,
           "items": [{"command": 22, "frame": 3, "params": [0, 0, 0, None, 29.5, -95.0, 20]},
                     {"command": 16, "frame": 3, "params": [0, 0, 0, None, 29.501, -95.0, 20]},
                     {"command": 20, "frame": 2, "params": [0] * 7}]}


def arm(c, clock, client=A, who="1.2.3.4", hold=2.0):
    p = c.prepare("arm", client, who)
    assert p["ok"], p
    clock.t += hold
    c._fc = (0.0, None)                         # status cache: re-ask
    return c.send("arm", p["token"], client, who)


def test_arm_happy_path_sends_once(cc):
    c, clock, fc = cc()
    assert c.take(A, "1.2.3.4")["ok"]
    r = arm(c, clock)
    assert r["ok"] and len(fc.sent) == 1 and fc.sent[0]["op"] == "arm" and "1.2.3.4" in fc.sent[0]["who"]


def test_needs_control_and_only_one_page_has_it(cc):
    c, clock, fc = cc()
    p = c.prepare("arm", A, "1.2.3.4")
    assert not p["ok"] and "token" not in p
    assert c.take(A, "1.2.3.4")["ok"]
    assert not c.take(B, "5.6.7.8")["ok"]                       # B is view-only
    assert not c.prepare("arm", B, "5.6.7.8")["ok"]
    c.release(A, "1.2.3.4")
    assert c.take(B, "5.6.7.8")["ok"]


def test_silent_controller_loses_control(cc):
    c, clock, fc = cc()
    c.take(A, "1.2.3.4")
    clock.t += 11
    assert c.take(B, "5.6.7.8")["ok"]


def test_token_is_one_use_and_bound_to_the_page(cc):
    c, clock, fc = cc()
    c.take(A, "1.2.3.4")
    p = c.prepare("arm", A, "1.2.3.4")
    clock.t += 2
    assert not c.send("arm", p["token"], B, "5.6.7.8")["ok"]    # another page: refused, and the token is gone
    assert not c.send("arm", p["token"], A, "1.2.3.4")["ok"]    # replay
    assert not fc.sent


def test_hold_too_short_and_token_late(cc):
    c, clock, fc = cc()
    c.take(A, "1.2.3.4")
    p = c.prepare("arm", A, "1.2.3.4")
    clock.t += 0.5
    assert "held" in c.send("arm", p["token"], A, "1.2.3.4")["error"]
    p = c.prepare("arm", A, "1.2.3.4")
    clock.t += 9
    c.touch(A)                                                  # page still there
    clock.t += 2
    assert "expired" in c.send("arm", p["token"], A, "1.2.3.4")["error"]
    assert not fc.sent


def test_state_change_between_steps_refuses(cc):
    veh = ready_vehicle()
    c, clock, fc = cc(vehicle=veh)
    c.take(A, "1.2.3.4")
    p = c.prepare("arm", A, "1.2.3.4")
    veh.v["mode"] = "POSCTL"                                    # pilot moved the mode switch
    clock.t += 2
    assert "changed" in c.send("arm", p["token"], A, "1.2.3.4")["error"]
    assert not fc.sent


def test_link_lost_between_steps_refuses(cc):
    veh = ready_vehicle()
    c, clock, fc = cc(vehicle=veh)
    c.take(A, "1.2.3.4")
    p = c.prepare("arm", A, "1.2.3.4")
    veh.v.update(hb_age=5.0, link_ok=False)
    clock.t += 2
    c._fc = (0.0, None)
    assert "PX4 link" in c.send("arm", p["token"], A, "1.2.3.4")["error"]
    assert not fc.sent


@pytest.mark.parametrize("kw, name", [
    ({"fc": FakeFc(rc=False)}, "RC transmitter"),
    ({"fc": FakeFc(enabled=False)}, "fc-command"),
    ({"router": {"state": "tx_stuck", "fresh": True}}, "Router"),
    ({"vehicle": ready_vehicle(bat_pct=12)}, "Battery"),
    ({"vehicle": ready_vehicle(landed="IN_AIR")}, "On the ground"),
    ({"vehicle": ready_vehicle(armed=True)}, "Disarmed"),
    ({"enabled": False}, "Console commands"),
])
def test_each_failed_check_blocks_arm(cc, kw, name):
    c, clock, fc = cc(**kw)
    c.take(A, "1.2.3.4")
    p = c.prepare("arm", A, "1.2.3.4")
    assert not p["ok"] and "token" not in p
    assert any(x["name"] == name and x["state"] == "fail" for x in p["checks"]), p["checks"]


def test_unknown_battery_and_no_gps_only_warn(cc):
    c, clock, fc = cc(vehicle=ready_vehicle(bat_pct=None, gps_fix=0))
    c.take(A, "1.2.3.4")
    p = c.prepare("arm", A, "1.2.3.4")
    assert p["ok"]
    states = {x["name"]: x["state"] for x in p["checks"]}
    assert states["Battery"] == "warn" and states["GPS / EKF"] == "warn"


def test_denied_is_reported(cc):
    c, clock, fc = cc(fc=FakeFc(accept=False))
    c.take(A, "1.2.3.4")
    r = arm(c, clock)
    assert not r["ok"] and "high throttle" in r["text"] and len(fc.sent) == 1


def test_disarm_shorter_hold(cc):
    c, clock, fc = cc(vehicle=ready_vehicle(armed=True))
    c.take(A, "1.2.3.4")
    p = c.prepare("disarm", A, "1.2.3.4")
    assert p["ok"] and p["hold_s"] == 1.0
    clock.t += 1.0
    assert c.send("disarm", p["token"], A, "1.2.3.4")["ok"]


def test_api(cfg, monkeypatch):
    console = Console(cfg, with_camera=False, with_fc=False)
    fc = FakeFc()
    console.commands.client = fc
    console.commands.enabled = True
    console.commands.router_status = lambda: {"state": "running", "fresh": True}
    import time as _t
    v = ready_vehicle().v
    for k in ("hb_age", "link_ok", "loss_pct"):
        v.pop(k)
    console.vehicle.v.update(v)
    console.vehicle.t["hb"] = _t.time()                        # the real Vehicle computes hb_age from this
    console.commands.hold_s = 0.0
    app = create_app(console, manage_lifecycle=False)
    h = {"X-Console-Client": A, "Origin": "http://testserver"}
    with TestClient(app) as c:
        assert c.post("/api/control/take", headers={"Origin": "http://testserver"}).status_code == 400   # no page id
        assert c.post("/api/control/take", headers=h).json()["ok"]
        st = c.get("/api/command/status", headers=h).json()
        assert st["controller"]["mine"] and st["fc_enabled"]
        p = c.post("/api/command/arm/prepare", headers=h).json()
        assert p["ok"]
        r = c.post("/api/command/arm/send", json={"token": p["token"]}, headers=h).json()
        assert r["ok"] and len(fc.sent) == 1
        assert c.post("/api/command/takeoff/prepare", headers=h).status_code == 404
        assert c.post("/api/command/arm/send", json={"token": p["token"]},
                      headers={**h, "Origin": "http://evil.example.com"}).status_code == 403


# ---- mission upload (ADR 0003, stage C2) -------------------------------------------------------------
def upload(c, clock, client=A, who="1.2.3.4", hold=1.0):
    p = c.prepare("upload", client, who)
    assert p["ok"], p
    clock.t += hold
    c._fc = (0.0, None)
    return c.send("upload", p["token"], client, who)


def test_upload_sends_the_staged_mission(cc):
    c, clock, fc = cc()
    c.take(A, "1.2.3.4")
    r = upload(c, clock)
    assert r["ok"] and "read back the same (3 items" in r["text"]
    sent = [x for x in fc.sent if x["op"] == "upload_mission"]
    assert len(sent) == 1 and sent[0]["items"] == MISSION["items"] and sent[0]["mission"] == {"id": "m1", "name": "box"}
    assert c._fc == (0.0, None)                                  # status re-asked after a send


@pytest.mark.parametrize("make_kw, name", [
    (dict(mission=None), "Mission"),
    (dict(fc=FakeFc(missions=False)), "fc-command"),
    (dict(fc=FakeFc(mission_problems=["item 2: 2400 m from home (at most 1500 m)"])), "fc-command checks"),
    (dict(vehicle=ready_vehicle(armed=True)), "Disarmed"),
    (dict(vehicle=ready_vehicle(landed="IN_AIR")), "On the ground"),
])
def test_upload_blocked(cc, make_kw, name):
    c, clock, fc = cc(**make_kw)
    c.take(A, "1.2.3.4")
    p = c.prepare("upload", A, "1.2.3.4")
    assert not p["ok"] and "token" not in p
    assert [x for x in p["checks"] if x["state"] == "fail"][0]["name"] == name
    assert not fc.sent


def test_upload_unsimulated_only_warns_and_problems_are_shown(cc):
    c, clock, fc = cc(mission={**MISSION, "simulated": False})
    c.take(A, "1.2.3.4")
    p = c.prepare("upload", A, "1.2.3.4")
    assert p["ok"] and {x["name"]: x["state"] for x in p["checks"]}["Simulated"] == "warn"
    c2, _, _ = cc(fc=FakeFc(mission_problems=["a", "b", "c", "d", "e", "f"]))
    c2.take(A, "1.2.3.4")
    txt = {x["name"]: x["text"] for x in c2.prepare("upload", A, "1.2.3.4")["checks"]}["fc-command checks"]
    assert txt == "a; b; c; d (+2 more)"


def test_mission_changed_after_the_checks_refuses(cc):
    c, clock, fc = cc()
    c.take(A, "1.2.3.4")
    p = c.prepare("upload", A, "1.2.3.4")
    c.box["m"] = {**MISSION, "items": MISSION["items"][:1] + MISSION["items"][2:]}     # edited on the map
    clock.t += 1.0
    r = c.send("upload", p["token"], A, "1.2.3.4")
    assert not r["ok"] and "the mission changed" in r["error"] and not fc.sent


def test_arm_token_cannot_upload(cc):
    c, clock, fc = cc()
    c.take(A, "1.2.3.4")
    p = c.prepare("arm", A, "1.2.3.4")
    clock.t += 2.0
    r = c.send("upload", p["token"], A, "1.2.3.4")
    assert not r["ok"] and "another command" in r["error"] and not fc.sent


def test_read_back_mismatch_is_shown(cc):
    c, clock, fc = cc(fc=FakeFc(accept=False))
    c.take(A, "1.2.3.4")
    r = upload(c, clock)
    assert not r["ok"] and "read back differs: item 3" in r["text"]


# ---- hold / return / land (ADR 0004, stage C3) ------------------------------------------------------
def flying(**kw):
    return ready_vehicle(**{"armed": True, "landed": "IN_AIR", "mode": "MISSION", **kw})


def mode_op(c, clock, op, client=A, who="1.2.3.4", hold=0.5):
    p = c.prepare(op, client, who)
    assert p["ok"], p
    assert p["hold_s"] == 0.5
    clock.t += hold
    c._fc = (0.0, None)
    return c.send(op, p["token"], client, who)


@pytest.mark.parametrize("op", ["hold", "return", "land"])
def test_modes_in_flight(cc, op):
    c, clock, fc = cc(vehicle=flying())
    c.take(A, "1.2.3.4")
    r = mode_op(c, clock, op)
    assert r["ok"] and "PX4 accepted" in r["text"] and fc.sent == [fc.sent[0]] and fc.sent[0]["op"] == op


def test_modes_need_no_rc_and_no_battery_check(cc):
    c, clock, fc = cc(vehicle=flying(bat_pct=5), fc=FakeFc(rc=False))
    c.take(A, "1.2.3.4")
    p = c.prepare("return", A, "1.2.3.4")
    states = {x["name"]: x["state"] for x in p["checks"]}
    assert p["ok"] and states["RC transmitter"] == "warn" and "Battery" not in states and "On the ground" not in states


@pytest.mark.parametrize("kw, name", [
    (dict(vehicle=ready_vehicle()), "Armed"),                                 # disarmed on the ground
    (dict(vehicle=flying(), fc=FakeFc(modes=False)), "fc-command"),
    (dict(vehicle=flying(), fc=FakeFc(px4_mode=(4, 3))), "Mode"),            # already in Hold
])
def test_hold_blocked(cc, kw, name):
    c, clock, fc = cc(**kw)
    c.take(A, "1.2.3.4")
    p = c.prepare("hold", A, "1.2.3.4")
    assert not p["ok"] and [x for x in p["checks"] if x["state"] == "fail"][0]["name"] == name and not fc.sent


def test_landed_state_change_does_not_void_a_mode_token(cc):
    v = flying(landed="TAKEOFF")
    c, clock, fc = cc(vehicle=v)
    c.take(A, "1.2.3.4")
    p = c.prepare("hold", A, "1.2.3.4")
    v.v["landed"] = "IN_AIR"
    clock.t += 0.5
    assert c.send("hold", p["token"], A, "1.2.3.4")["ok"]
    p = c.prepare("land", A, "1.2.3.4")
    v.v["mode"] = "RTL"                                                      # the mode changed: check again
    clock.t += 0.5
    r = c.send("land", p["token"], A, "1.2.3.4")
    assert not r["ok"] and "state changed" in r["error"]


def test_pilot_took_over_is_shown(cc):
    c, clock, fc = cc(vehicle=flying(), fc=FakeFc(accept=False))
    c.take(A, "1.2.3.4")
    r = mode_op(c, clock, "land")
    assert not r["ok"] and "pilot may have switched" in r["text"]
