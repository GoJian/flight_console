"""AeroSLAM jobs from the Sessions panel: Local (drone or a field workstation) and Remote."""
import os
import time

import pytest

from flight_console import config
from flight_console.events import EventLog
from flight_console.sessions import sessions_root
from flight_console.slam import Slam, local_url


@pytest.mark.parametrize("url, want", [
    ("192.168.8.20:3001", "http://192.168.8.20:3001"),
    ("http://10.0.0.5:3001/", "http://10.0.0.5:3001"),
    ("https://fieldlaptop.local:3001", "https://fieldlaptop.local:3001"),
    ("http://fieldlaptop:3001", "http://fieldlaptop:3001"),
    ("http://100.75.246.1:3001", "http://100.75.246.1:3001"),          # Tailscale
    ("", ""),
])
def test_workstation_address_must_be_local(url, want):
    assert local_url(url) == want


@pytest.mark.parametrize("url", ["https://slam.aeromosaix.cloud", "http://8.8.8.8:3001", "http://127.0.0.1:3001",
                                 "ftp://192.168.8.20", "http://user@192.168.8.20", "http://192.168.8.20/?x=1"])
def test_other_addresses_are_refused(url):
    with pytest.raises(ValueError):
        local_url(url)


@pytest.fixture
def slam(tmp_path):
    cfg = config.load(None, {"server": {"allowed_hosts": ["testserver"]},
                             "paths": {"flight_data": str(tmp_path / "data"), "workspace": str(tmp_path / "ws")},
                             "vsa_guard": {"autostart": False},
                             "missions": {"sim_api_key_file": str(tmp_path / "key")},
                             "aeroslam": {"python": str(tmp_path / "py")}})
    root = tmp_path / "ws" / "aeroslam"
    (root / "scripts").mkdir(parents=True)
    (root / "scripts" / "process_session.sh").write_text('echo "drone $@"\n')
    py = tmp_path / "py"
    py.write_text('#!/bin/sh\necho "upload $@"\n')
    os.chmod(py, 0o755)
    sessions_root(cfg).mkdir(parents=True, exist_ok=True)
    (sessions_root(cfg) / "s1").mkdir()
    cfg.state_dir.mkdir(parents=True, exist_ok=True)
    return lambda: Slam(cfg, EventLog())


def run(sl, kind):
    job = sl.submit(kind, "s1")
    end = time.time() + 10
    while time.time() < end and job["state"] == "running":
        time.sleep(0.05)
    return job


def test_local_runs_on_the_drone_by_default(slam):
    sl = slam()
    j = run(sl, "local")
    assert j["kind"] == "drone" and j["state"] == "done" and j["message"].startswith("drone ")


def test_local_on_the_workstation_and_remote(slam):
    sl = slam()
    with pytest.raises(RuntimeError, match="no workstation address"):
        sl.settings(local="workstation") and sl.submit("local", "s1")
    sl.settings(workstation_url="192.168.8.20:3001")
    j = run(sl, "local")
    assert j["kind"] == "workstation" and j["url"] == "http://192.168.8.20:3001"
    assert "upload_client.py http://192.168.8.20:3001 " in j["message"]
    j = run(sl, "remote")
    assert j["kind"] == "remote" and "https://slam.aeromosaix.cloud" in j["message"]
    again = slam()                                                # the setting survives a restart
    assert again.local == "workstation" and again.workstation_url == "http://192.168.8.20:3001"


def test_bad_settings_are_refused(slam):
    sl = slam()
    with pytest.raises(ValueError):
        sl.settings(workstation_url="https://slam.aeromosaix.cloud")
    with pytest.raises(ValueError):
        sl.settings(local="cloud")
    with pytest.raises(ValueError):
        sl.submit("elsewhere", "s1")


def test_remote_sends_the_drones_package_when_there_is_one(slam, tmp_path):
    sl = slam()
    j = run(sl, "remote")
    assert j["sends"] == "recording" and "--package" not in j["message"]
    out = tmp_path / "ws" / "aeroslam" / "outputs" / Slam.out_name("s1")
    out.mkdir(parents=True)
    (out / "package.json").write_text("{}")
    j = run(sl, "remote")
    assert j["sends"] == "package" and f"--package {out}" in j["message"]
