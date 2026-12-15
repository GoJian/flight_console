import json

from flight_console.app import router_status


def test_no_router_is_none(tmp_path):
    assert router_status(tmp_path / "missing.json") is None


def test_router_state_and_freshness(tmp_path):
    p = tmp_path / "status.json"
    p.write_text(json.dumps({"state": "tx_stuck", "stalls": 4, "updated": 100.0}))
    st = router_status(p, now=102.0)
    assert st["state"] == "tx_stuck" and st["fresh"]
    assert not router_status(p, now=110.0)["fresh"]


def test_garbage_is_none(tmp_path):
    p = tmp_path / "status.json"
    p.write_text("{not json")
    assert router_status(p) is None
