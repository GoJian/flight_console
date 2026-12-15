"""Event channels (Flight / Guard / System tabs) and the guard's capped buffer and file."""
import json

from flight_console.events import EventLog, channel


def test_channels():
    assert channel("guard") == "guard"
    assert channel("px4") == channel("fc") == channel("command") == "flight"
    assert channel("recorder") == channel("live map") == channel("aeroslam") == "system"


def test_guard_events_are_capped_in_memory_and_on_disk(tmp_path):
    log = EventLog(tmp_path / "events.jsonl", guard_keep=50, guard_max_bytes=4000)
    log.add("px4", "armed", "notice")
    for i in range(400):
        log.add("guard", f"violation: rule {i}", "warning", tag="R")
    log.add("recorder", "camera recording")
    main = [json.loads(x) for x in (tmp_path / "events.jsonl").read_text().splitlines()]
    assert [e["source"] for e in main] == ["px4", "recorder"]            # no guard flood in the main log
    g = tmp_path / "guard_events.jsonl"
    assert g.stat().st_size <= 4000 + 200 and (tmp_path / "guard_events.jsonl.1").exists()
    assert not (tmp_path / "guard_events.jsonl.1.1").exists()            # one older file, no more
    ev = log.since(0, limit=40)
    assert [e["ch"] for e in ev if e["ch"] != "guard"] == ["flight", "system"]   # never pushed out
    assert sum(e["ch"] == "guard" for e in ev) == 20                     # guard gets at most half
    assert [e["seq"] for e in ev] == sorted(e["seq"] for e in ev)
    assert len(log.since(0, limit=10_000)) == 52                         # 50 guard kept + 2 others


def test_recent_events_come_back_after_a_restart(tmp_path):
    log = EventLog(tmp_path / "events.jsonl")
    log.add("px4", "armed", "notice")
    log.add("guard", "violation: x", "warning", tag="X")
    log.add("recorder", "camera recording")
    again = EventLog(tmp_path / "events.jsonl")
    ev = again.since(0)
    assert [e["text"] for e in ev] == ["armed", "violation: x", "camera recording"]
    assert [e["seq"] for e in ev] == [1, 2, 3] and again.last_seq == 3
    assert again.add("console", "started")["seq"] == 4
