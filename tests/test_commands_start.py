"""Start and continue the mission from the console (ADR 0005, C4): checks, pilot-ready tick, 3 s hold,
token bound to the mission, one request to fc-command."""
import pytest
from test_commands import MISSION, A, B, FakeFc, cc, ready_vehicle  # noqa: F401  (fixture)

ON_PX4 = {"id": "m1", "digest": "abc"}


def ground(**kw):
    return ready_vehicle(**{"gps_fix": 3, "sats": 12, "bat_pct": 80, **kw})


def start_fc(**kw):
    return FakeFc(**{"px4_mode": (4, 3), "px4_mission": ON_PX4, **kw})


def start(c, clock, client=A, who="1.2.3.4", hold=3.0, ready=True):
    p = c.prepare("start", client, who, pilot_ready=ready)
    assert p["ok"], [x for x in p["checks"] if x["state"] == "fail"]
    assert p["hold_s"] == 3.0
    clock.t += hold
    return c.send("start", p["token"], client, who, pilot_ready=ready)


def test_start_sends_the_staged_mission_once(cc):  # noqa: F811
    c, clock, fc = cc(fc=start_fc(), vehicle=ground())
    c.take(A, "1.2.3.4")
    r = start(c, clock)
    assert r["ok"] and "started" in r["text"], r
    assert len(fc.sent) == 1
    req = fc.sent[0]
    assert req["op"] == "start_mission" and req["items"] == MISSION["items"] and req["mission"]["id"] == "m1"


@pytest.mark.parametrize("make, vkw, ready, name", [
    ({"start": False}, {}, True, "fc-command"),
    ({"px4_mission": None}, {}, True, "Mission on PX4"),
    ({"px4_mission": {"id": "other"}}, {}, True, "Mission on PX4"),
    ({"px4_mode": (4, 4)}, {}, True, "Mode"),
    ({"rc": False}, {}, True, "RC transmitter"),
    ({}, {}, False, "Pilot ready"),
    ({}, {"bat_pct": 59}, True, "Battery"),
    ({}, {"bat_pct": None}, True, "Battery"),
    ({}, {"gps_fix": 2}, True, "GPS"),
    ({}, {"landed": "IN_AIR"}, True, "On the ground"),
])
def test_start_blocked(cc, make, vkw, ready, name):  # noqa: F811
    c, clock, fc = cc(fc=start_fc(**make), vehicle=ground(**vkw))
    c.take(A, "1.2.3.4")
    p = c.prepare("start", A, "1.2.3.4", pilot_ready=ready)
    assert not p["ok"] and "token" not in p
    assert name in [x["name"] for x in p["checks"] if x["state"] == "fail"]


def test_start_needs_its_longer_hold_and_the_tick_at_send(cc):  # noqa: F811
    c, clock, fc = cc(fc=start_fc(), vehicle=ground())
    c.take(A, "1.2.3.4")
    p = c.prepare("start", A, "1.2.3.4", pilot_ready=True)
    clock.t += 2.0                                                # Arm's hold is not enough
    assert "not held long enough" in c.send("start", p["token"], A, "1.2.3.4", pilot_ready=True)["error"]
    p = c.prepare("start", A, "1.2.3.4", pilot_ready=True)
    clock.t += 3.0
    assert "pilot-ready" in c.send("start", p["token"], A, "1.2.3.4", pilot_ready=False)["error"]
    assert fc.sent == []


def test_mission_changed_after_the_checks_refuses_start(cc):  # noqa: F811
    c, clock, fc = cc(fc=start_fc(), vehicle=ground())
    c.take(A, "1.2.3.4")
    p = c.prepare("start", A, "1.2.3.4", pilot_ready=True)
    c.box["m"] = {**MISSION, "items": MISSION["items"][:2] + [MISSION["items"][1], MISSION["items"][2]]}
    clock.t += 3.0
    assert "mission changed" in c.send("start", p["token"], A, "1.2.3.4", pilot_ready=True)["error"]
    assert fc.sent == []


def test_second_page_and_other_tokens(cc):  # noqa: F811
    c, clock, fc = cc(fc=start_fc(), vehicle=ground())
    c.take(A, "1.2.3.4")
    assert not c.prepare("start", B, "5.6.7.8", pilot_ready=True)["ok"]      # view-only page
    p = c.prepare("arm", A, "1.2.3.4")
    clock.t += 3.0
    assert "another command" in c.send("start", p["token"], A, "1.2.3.4", pilot_ready=True)["error"]


def test_refusal_from_fc_command_is_shown(cc):  # noqa: F811
    c, clock, fc = cc(fc=start_fc(accept=False), vehicle=ground())
    c.take(A, "1.2.3.4")
    r = start(c, clock)
    assert not r["ok"] and "not the console's" in r["text"]


def test_continue_from_hold_in_the_air(cc):  # noqa: F811
    c, clock, fc = cc(fc=start_fc(px4_mode=(4, 3)), vehicle=ground(armed=True, landed="IN_AIR", mode="HOLD"))
    c.take(A, "1.2.3.4")
    p = c.prepare("continue", A, "1.2.3.4")
    assert p["ok"] and p["hold_s"] == 0.5, p
    clock.t += 0.5
    r = c.send("continue", p["token"], A, "1.2.3.4")
    assert r["ok"] and fc.sent[0]["op"] == "continue_mission" and fc.sent[0]["items"] == MISSION["items"]


@pytest.mark.parametrize("fkw, vkw, name", [
    ({"px4_mode": (4, 5)}, {}, "Mode"),
    ({}, {"landed": "ON_GROUND"}, "In the air"),
    ({}, {"armed": False}, "In the air"),
    ({"px4_mission": None}, {}, "Mission on PX4"),
])
def test_continue_blocked(cc, fkw, vkw, name):  # noqa: F811
    c, clock, fc = cc(fc=start_fc(**{"px4_mode": (4, 3), **fkw}),
                      vehicle=ground(**{"armed": True, "landed": "IN_AIR", **vkw}))
    c.take(A, "1.2.3.4")
    p = c.prepare("continue", A, "1.2.3.4")
    assert not p["ok"] and name in [x["name"] for x in p["checks"] if x["state"] == "fail"]
