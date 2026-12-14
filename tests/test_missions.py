import math
import json
import struct
import threading
from http.server import BaseHTTPRequestHandler, HTTPServer

import pytest

from flight_console.events import EventLog
from flight_console.missions import Missions, diff_summary, flight_summary, ned_from

LAT0, LON0 = 29.5593, -95.0890
WPS = [{"lat": LAT0, "lon": LON0, "alt": 5},
       {"lat": LAT0 + 0.0001, "lon": LON0, "alt": 8, "holdTimeS": 2, "acceptRadiusM": 1},
       {"lat": LAT0 + 0.0001, "lon": LON0 + 0.0001, "alt": 8, "speedMps": 3}]
SIM_RUN = {"id": "r42", "name": "square", "status": "completed",
           "spec": {"mission": {"waypoints": WPS, "cruiseSpeed": 5, "launchHeadingDeg": 90},
                    "vehicle": {"massKg": 3.0}},
           "summary": {"flightTimeS": 60.0, "distanceFlownM": 40.0, "maxAltRelM": 8.2, "maxGroundSpeedMps": 5.1,
                       "energyUsedWh": 4.0, "minBatteryVoltageV": 22.1, "waypointsReached": 3}}
CSV = ("# AeroMosaix telemetry\nsim_time_s,rel_north_m,rel_east_m,rel_down_m\n"
       + "".join(f"{i * 0.5},{min(i, 11)},{max(i - 11, 0)},-8\n" for i in range(30))).encode()


class FakeSim(BaseHTTPRequestHandler):
    posted: list = []

    def _send(self, code, body, ctype="application/json"):
        data = body if isinstance(body, bytes) else json.dumps(body).encode()
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        if self.headers.get("Authorization") != "Bearer test-key-123456789":
            return self._send(401, {"error": "bad key"})
        if self.path.startswith("/api/v1/runs?"):
            return self._send(200, {"runs": [SIM_RUN]})
        if self.path == "/api/v1/runs/r42":
            return self._send(200, SIM_RUN)
        if self.path == "/api/v1/runs/r43":
            return self._send(200, {**SIM_RUN, "id": "r43"})
        if self.path.endswith("/telemetry.csv"):
            return self._send(200, CSV, "text/csv")
        self._send(404, {"error": "no"})

    def do_POST(self):
        spec = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
        FakeSim.posted.append(spec)
        self._send(202, {"id": "r43", "status": "queued"})

    def log_message(self, *a):
        pass


@pytest.fixture
def sim(cfg, tmp_path):
    srv = HTTPServer(("127.0.0.1", 0), FakeSim)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    (tmp_path / "key").write_text("test-key-123456789\n")
    cfg["missions"]["sim_url"] = f"http://127.0.0.1:{srv.server_port}"
    yield Missions(cfg, EventLog())
    srv.shutdown()


def write_log(path, packets):
    with open(path, "wb") as fh:
        for t, raw in packets:
            fh.write(struct.pack("<dI", t, len(raw)) + raw)


def test_plan_export_and_import_round_trip(cfg):
    m = Missions(cfg, EventLog())
    mission = {"id": "m1", "name": "t", "waypoints": WPS, "cruiseSpeed": 5, "launchHeadingDeg": 90}
    m.save(mission)
    plan = json.loads(m.to_plan("m1"))
    cmds = [i["command"] for i in plan["mission"]["items"]]
    assert cmds == [22, 178, 16, 16, 178, 16, 20]      # takeoff, speed, wp, wp, speed change, wp, RTL
    assert plan["mission"]["plannedHomePosition"][:2] == [LAT0, LON0]
    back = m.import_plan(json.dumps(plan), "back")
    assert [(w["lat"], w["lon"], w["alt"]) for w in back["waypoints"]] == [(w["lat"], w["lon"], w["alt"]) for w in
                                                                          [WPS[0]] + WPS]
    assert back["cruiseSpeed"] == 5 and back["launchHeadingDeg"] == 90
    assert back["waypoints"][2]["holdTimeS"] == 2 and back["waypoints"][3]["speedMps"] == 3
    n, e = ned_from(LAT0, LON0, LAT0 + 0.0001, LON0)
    assert abs(n - 11.12) < 0.05 and abs(e) < 1e-9


def test_flight_summary_from_a_recorder_log(tmp_path, px4):
    pk = []
    t = 100.0
    pk.append((t, px4.heartbeat(False)))
    pk.append((t, px4.position(0, 0, 0, 0)))
    pk.append((t + 1, px4.heartbeat(True)))
    for i in range(1, 21):                              # 10 m north at 2 m/s, 4 m up
        pk.append((t + 1 + i * 0.25, px4.position(i, i * 0.5, 0, -4.0, vn=2.0)))
        pk.append((t + 1 + i * 0.25, px4.sys_status(16000, 1000)))
    pk.append((t + 7, px4.heartbeat(False)))
    log = tmp_path / "mavlink_log_x.bin"
    write_log(log, pk)
    r = flight_summary(log)
    s = r["summary"]
    assert s["flightTimeS"] == 6.0 and abs(s["distanceFlownM"] - 9.5) < 0.01
    assert s["maxAltRelM"] == 4.0 and s["maxGroundSpeedMps"] == 2.0
    assert abs(s["energyUsedWh"] - 16.0 * 10.0 * 4.75 / 3600) < 0.01
    rows = {d["field"]: d for d in diff_summary({"flightTimeS": 5.0}, s)}
    assert rows["flightTimeS"]["delta"] == 1.0 and rows["flightTimeS"]["delta_pct"] == 20.0


def test_sim_to_real_and_back(sim, tmp_path, px4, cfg):
    assert sim.sim.runs()[0]["id"] == "r42"
    m = sim.from_sim_run("r42")
    assert m["id"] == "sim-r42" and len(m["sim_track"]) == 30 and m["cruiseSpeed"] == 5
    sim.stage(m["id"])
    assert sim.staged()["name"] == "square"
    session = cfg.flight_data / "sessions" / "2026-12-14_120000"
    session.mkdir(parents=True)
    write_log(session / "mavlink_log_1.bin",
              [(1.0, px4.heartbeat(True))] + [(1 + i * 0.5, px4.position(i, i, 0, -8)) for i in range(12)]
              + [(8.0, px4.heartbeat(False))])
    rep = sim.compare(session)
    assert rep["mission"]["id"] == "sim-r42" and {r["field"] for r in rep["sim_vs_real"]} >= {"flightTimeS"}
    assert rep["track_error"]["max_m"] < 0.6
    assert (sim.reports / "2026-12-14_120000.json").exists()
    rep = sim.refly("2026-12-14_120000")
    spec = FakeSim.posted[-1]
    assert spec["mission"]["waypoints"] == WPS and spec["vehicle"] == {"massKg": 3.0}
    assert spec["metadata"]["session"] == "2026-12-14_120000"
    rep = sim.refly_update("2026-12-14_120000")
    assert rep["refly"]["status"] == "completed" and rep["refly_vs_real"]


def test_no_key_is_a_clear_error(cfg):
    m = Missions(cfg, EventLog())
    with pytest.raises(PermissionError, match="no simulator API key"):
        m.sim.runs()


def test_generated_mission_is_simulated_staged_and_recorded(sim, cfg):
    from flight_console.missions import gen_params, random_mission
    p = gen_params({"waypoints": 5, "radius_m": 60, "alt_m": 12, "speed_mps": 5, "seed": 11})
    a, b = random_mission(p, LAT0, LON0), random_mission(p, LAT0, LON0)
    assert a == b and len(a["waypoints"]) == 6 and a["waypoints"][0]["lat"] == LAT0       # WP1 = take-off
    assert all(math.hypot(n, e) <= 60.01 for n, e, _ in a["route_ne"])
    with pytest.raises(ValueError, match="waypoints must be from"):
        gen_params({"waypoints": 0})
    m = sim.generate({"waypoints": 3, "radius_m": 30, "seed": 5}, {"lat": LAT0, "lon": LON0, "from": "field"}, "tester")
    assert sim.staged_id == m["id"] and m["sim"]["run_id"] == "r43"                        # staged, submitted
    spec = FakeSim.posted[-1]
    assert spec["mission"]["waypoints"] == m["waypoints"] and spec["sim"]["speedFactor"] == 4
    assert spec["metadata"] == {"source": "flight_console", "mission": m["id"]}
    sim._poll(sim.get(m["id"]))                                                             # the run has ended
    done = sim.get(m["id"])
    assert done["sim"]["status"] == "completed" and done["summary"]["flightTimeS"] == 60.0 and len(done["sim_track"]) == 30
    rec = [x for x in sim.list() if x["id"] == m["id"]][0]
    assert rec["source"]["params"]["seed"] == 5 and rec["flown"] == []
    sim.delete(m["id"])
    assert sim.staged_id is None and not [x for x in sim.list() if x["id"] == m["id"]]


def test_generate_without_simulator_key_still_saves(cfg):
    m = Missions(cfg, EventLog())
    out = m.generate({"waypoints": 2, "seed": 3}, {"lat": LAT0, "lon": LON0}, "t")
    assert out["sim"]["status"] == "not sent" and "API key" in out["sim"]["error"] and m.staged_id == out["id"]


def test_mission_progress_follows_px4_mission_items(cfg):
    from flight_console.progress import MissionProgress
    m = Missions(cfg, EventLog())
    rec = m.save_planned({"waypoints": WPS, "cruiseSpeed": 5}, "t", simulate=False)
    pr = MissionProgress()
    pr.set_plan(("k", 1), rec["waypoints"], m.to_plan(rec["id"]))
    assert pr.update({"armed": False, "mode": "LOITER"})["state"] == "idle"
    plan_items = len(json.loads(m.to_plan(rec["id"]))["mission"]["items"])
    # flying to the 3rd waypoint (its NAV_WAYPOINT item), halfway along leg 2
    seq = [i for i, it in enumerate(json.loads(m.to_plan(rec["id"]))["mission"]["items"]) if it["command"] == 16][2]
    v = {"armed": True, "mode": "MISSION", "gps_fix": 3, "lat": LAT0 + 0.0001, "lon": LON0 + 0.00005, "wp": seq, "wp_total": plan_items}
    p = pr.update(v, now=100.0)
    assert p["state"] == "flying" and p["targetWaypoint"] == 3 and p["mismatch"] is None
    assert 4.5 < p["toNextM"] < 5.5 and 40 < p["percent"] < 80
    p = pr.update({**v, "mode": "RTL", "wp_total": plan_items + 2}, now=110.0)
    assert p["state"] == "returning" and p["targetWaypoint"] is None and p["percent"] == 100
    assert p["mismatch"] == {"px4_items": plan_items + 2, "plan_items": plan_items}
    assert pr.update({**v, "armed": False}, now=120.0)["state"] == "complete"


def test_save_planned_checks_and_names(cfg):
    m = Missions(cfg, EventLog())
    with pytest.raises(ValueError, match="at least one more"):
        m.save_planned({"waypoints": WPS[:1]}, simulate=False)
    with pytest.raises(ValueError, match="height"):
        m.save_planned({"waypoints": [WPS[0], dict(WPS[1], alt=0)]}, simulate=False)
    gen = {"kind": "generated", "params": {"waypoints": 2, "seed": 9}, "home": {"from": "field"}, "edited": True}
    rec = m.save_planned({"waypoints": WPS, "cruiseSpeed": 3, "source": gen}, "tester", simulate=False)
    assert rec["source"]["kind"] == "generated" and rec["source"]["edited"] and rec["source"]["params"]["seed"] == 9
    assert rec["name"].startswith("2 waypoints") and rec["name"].endswith("(edited)") and m.staged_id == rec["id"]
    assert rec["launchHeadingDeg"] == 0 and rec["waypoints"][1]["holdTimeS"] == 2


def test_mission_progress_idle_without_gps_and_unknown_total(cfg):
    from flight_console.progress import MissionProgress
    m = Missions(cfg, EventLog())
    rec = m.save_planned({"waypoints": WPS, "cruiseSpeed": 5}, simulate=False)
    pr = MissionProgress()
    pr.set_plan(1, rec["waypoints"], m.to_plan(rec["id"]))
    p = pr.update({"armed": False, "mode": "LOITER", "gps_fix": 0, "wp": 0, "wp_total": 65535})
    assert p["percent"] == 0 and p["mismatch"] is None and p["remainingM"] == 0
