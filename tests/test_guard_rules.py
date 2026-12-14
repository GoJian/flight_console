"""Setting the guard's rules from the console. Uses the real vsa_guard (sibling repo) as validator."""
from pathlib import Path

import pytest
from fastapi.testclient import TestClient

from flight_console import config
from flight_console.app import Console, create_app

WS = Path(__file__).resolve().parents[2]
pytestmark = pytest.mark.skipif(not (WS / "vsa_guard" / ".venv" / "bin" / "vsa-guard").exists(),
                                reason="needs vsa_guard with its .venv next to flight_console")


@pytest.fixture
def setup(tmp_path):
    cfg = config.load(None, {"server": {"allowed_hosts": ["testserver"]},
                             "paths": {"flight_data": str(tmp_path / "data"), "workspace": str(WS)},
                             "vsa_guard": {"autostart": False}})
    console = Console(cfg, with_camera=False, with_fc=False)
    with TestClient(create_app(console, manage_lifecycle=False)) as c:
        yield c, console


def test_read_edit_conflict_lock_and_history(setup):
    c, console = setup
    default = (WS / "vsa_guard" / "config" / "rules.yaml").read_text()
    g = c.get("/api/guard/rules").json()
    assert g["ok"] and g["editable"] and g["rules"][0]["checks"] == "altitude min 2.0 m"
    assert "obstacle_distance" in g["schema"]["metrics"]
    rules = g["rules"]
    rules[0]["value"] = 3                                  # altitude min 2 -> 3
    rules.append({"metric": "altitude", "operator": "max", "value": 40, "tier": "absolute", "text": ""})
    r = c.post("/api/guard/rules", json={"rules": rules, "base_version": g["version"], "note": "test field"})
    assert r.status_code == 200, r.text
    new = r.json()
    assert new["version"] != g["version"] and new["rules"][0]["value"] == 3.0
    assert new["rules"][-1]["text"] == "Stay below 40 m altitude"           # description filled in
    assert "altitude min 2.0 m → 3.0" in new["changes"][0]["summary"] and new["changes"][0]["note"] == "test field"
    assert len(list(console.guard_rules.history.iterdir())) == 1
    assert any("rules changed by" in e["text"] for e in console.events.since(0))
    # a second page still holding the old version is refused
    r = c.post("/api/guard/rules", json={"rules": rules, "base_version": g["version"]})
    assert r.status_code == 409 and "changed meanwhile" in r.json()["detail"]
    # vsa_guard refuses a file without an absolute speed rule; nothing changes
    no_speed = [x for x in new["rules"] if x["metric"] != "speed"]
    r = c.post("/api/guard/rules", json={"rules": no_speed, "base_version": new["version"]})
    assert r.status_code == 400 and "speed" in r.json()["detail"]
    assert c.get("/api/guard/rules").json()["version"] == new["version"]
    bad = [dict(new["rules"][0], value="abc")] + new["rules"][1:]
    assert c.post("/api/guard/rules", json={"rules": bad, "base_version": new["version"]}).status_code == 400
    # armed: locked
    console.vehicle.v["armed"] = True
    r = c.post("/api/guard/rules/default", json={"base_version": new["version"]})
    assert r.status_code == 409 and "armed" in r.json()["detail"]
    assert c.get("/api/guard/rules").json()["editable"] is False
    console.vehicle.v["armed"] = False
    r = c.post("/api/guard/rules/default", json={"base_version": new["version"]})
    assert r.status_code == 200 and r.json()["rules"][0]["value"] == 2.0
    # vsa_guard's own reviewed file is never touched
    assert (WS / "vsa_guard" / "config" / "rules.yaml").read_text() == default
