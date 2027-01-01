"""Configuration: config/console.yaml, with ~ expanded. Every key has a default here."""
from __future__ import annotations

import copy
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[2]
DEFAULT_CONFIG = REPO / "config" / "console.yaml"

DEFAULTS: dict = {
    "server": {
        "host": "0.0.0.0",
        "port": 8080,
        # loopback, private LANs, Tailscale (IPv4 CGNAT range and its IPv6 ULA prefix)
        "allow_networks": ["127.0.0.0/8", "::1/128", "10.0.0.0/8", "172.16.0.0/12",
                           "192.168.0.0/16", "169.254.0.0/16", "100.64.0.0/10",
                           "fd7a:115c:a1e0::/48", "fc00::/7", "fe80::/10"],
        # names the page may be opened by, besides localhost, <hostname>, <hostname>.local,
        # <hostname>.<tailnet>.ts.net and IP addresses (other names are refused: DNS rebinding)
        "allowed_hosts": [],
    },
    "fc": {
        "source": "/dev/ttyTHS1",   # serial device (opened read-only), or udp:<port> for SITL/replay
        "baud": 921600,
        "forward": {"recorder": 14560, "vsa_guard": 14551},
        "extra_forward": [],        # ["host:port", ...] one-way copies, e.g. a listening GCS
        "range_offset_m": 0.23,     # downward rangefinder reading with the landing gear on the ground (2027-01-01)
    },
    # arm/disarm through fc-command (ADR 0002; workspace record 0001 stage C1). Off by default:
    # enabling it on the vehicle is the C1 bench gate and sign-off.
    "commands": {
        "enabled": False,
        "socket": "/run/fc-command/command.sock",
        "hold_s": 2.0,              # the operator holds Arm this long
        "disarm_hold_s": 1.0, "upload_hold_s": 1.0, "mode_hold_s": 0.5,
        "start_hold_s": 3.0, "continue_hold_s": 0.5,     # C4 (ADR 0005)
        "start_min_battery_pct": 60,                      # shown here; fc-command enforces its own (60)
        "token_s": 10.0,            # the checked state is valid this long
        "control_timeout_s": 10.0,  # a controlling page silent this long loses control
        "min_battery_pct": 30,
    },
    "paths": {
        "workspace": "~/Flight_Autonomy",
        "flight_data": "~/Flight_Data",
    },
    "recorder": {
        "auto_record_on_arm": True,
        "stop_after_disarm_s": 10,
        "lidar": "auto",            # record the live map's lidar + IMU with the camera (flight_recorder ADR 0005) | off
    },
    "vsa_guard": {
        "autostart": True,
        "rules": None,              # None: vsa_guard's config/rules.yaml
        "restart_on_arm": True,     # evaluate each flight from its start
    },
    "camera": {
        "bridge_port": 14590,
        "preview_fps": 10,
        "preview_profile": "640x360x15",
        "serial": "",                    # the front RealSense's serial ("" = any; name it when two are connected)
        "ros_setup": ["/opt/ros/jazzy/setup.bash", "~/ros2_ws/install/setup.bash"],
    },
    "landing": {
        "profile": "auto",          # indoor | outdoor | auto (the live map's lidar says which; else indoor)
        "profiles": {},             # overrides, e.g. {"indoor": {"drift": [0.5, 0.15]}} (landing.py PROFILES)
    },
    "live_map": {
        "run_dir": "/run/live-map",  # live-map.service's files (live_map ADR 0002); read only
        "unit": "live-map.service",  # Reset map restarts it (polkit rule from install_service.sh)
        "reset_gap_s": 30,           # at most one reset per this many seconds
    },
    "aeroslam": {
        "python": "~/Flight_Autonomy/aeroslam/.venv/bin/python",
        "upload_url": "https://slam.aeromosaix.cloud",   # Remote: public 3D map hosting
        "workstation_url": "",          # Local on a field laptop running the same AeroSLAM service
    },
    "missions": {
        "sim_url": "https://sim.aeromosaix.cloud",
        "sim_api_key_file": "~/.config/aeromosaix/sim_api_key",
        "sim_speed_factor": 4,          # simulated time runs this much faster than real time
        "home": {},                     # {name, lat, lon}: a field to generate missions at without GPS
    },
}


def _merge(base: dict, over: dict) -> dict:
    out = copy.deepcopy(base)
    for k, v in (over or {}).items():
        out[k] = _merge(out[k], v) if isinstance(v, dict) and isinstance(out.get(k), dict) else v
    return out


class Config(dict):
    def path(self, section: str, key: str) -> Path:
        return Path(str(self[section][key])).expanduser()

    @property
    def workspace(self) -> Path:
        return self.path("paths", "workspace")

    @property
    def flight_data(self) -> Path:
        return self.path("paths", "flight_data")

    @property
    def state_dir(self) -> Path:
        d = self.flight_data / "console"
        d.mkdir(parents=True, exist_ok=True)
        return d


def load(path: str | Path | None = None, overrides: dict | None = None) -> Config:
    data: dict = {}
    p = Path(path) if path else DEFAULT_CONFIG
    if p.exists():
        data = yaml.safe_load(p.read_text()) or {}
    return Config(_merge(_merge(DEFAULTS, data), overrides or {}))
