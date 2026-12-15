import os
import socket

import pytest

os.environ.setdefault("MAVLINK20", "1")
from pymavlink.dialects.v20 import common as mavlink  # noqa: E402

from flight_console import config  # noqa: E402


def free_udp_port() -> int:
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(("127.0.0.1", 0))
    port = s.getsockname()[1]
    s.close()
    return port


@pytest.fixture
def cfg(tmp_path):
    return config.load(None, {"server": {"allowed_hosts": ["testserver"]},
                              "paths": {"flight_data": str(tmp_path / "data"), "workspace": str(tmp_path / "ws")},
                              "vsa_guard": {"autostart": False},
                              "missions": {"sim_api_key_file": str(tmp_path / "key")}})


class FakePX4:
    """Builds PX4-like MAVLink packets (bytes)."""

    def __init__(self):
        self.mav = mavlink.MAVLink(None, srcSystem=1, srcComponent=1)

    def _pack(self, msg) -> bytes:
        raw = msg.pack(self.mav)          # pack() does not advance the sequence number; send() would
        self.mav.seq = (self.mav.seq + 1) % 256
        return raw

    def heartbeat(self, armed: bool) -> bytes:
        base = mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | (mavlink.MAV_MODE_FLAG_SAFETY_ARMED if armed else 0)
        return self._pack(mavlink.MAVLink_heartbeat_message(mavlink.MAV_TYPE_QUADROTOR, mavlink.MAV_AUTOPILOT_PX4, base,
                                                 3 << 16, mavlink.MAV_STATE_STANDBY, 3))

    def position(self, ms: int, n: float, e: float, d: float, vn: float = 0.0, ve: float = 0.0) -> bytes:
        return self._pack(mavlink.MAVLink_local_position_ned_message(ms, n, e, d, vn, ve, 0))

    def sys_status(self, mv: int, ca: int) -> bytes:
        return self._pack(mavlink.MAVLink_sys_status_message(0, 0, 0, 300, mv, ca, 70, 0, 0, 0, 0, 0, 0))

    def statustext(self, text: str, severity: int = 4) -> bytes:
        return self._pack(mavlink.MAVLink_statustext_message(severity, text.encode()))


@pytest.fixture
def px4():
    return FakePX4()


def parse(packets: list[bytes]):
    p = mavlink.MAVLink(None)
    out = []
    for raw in packets:
        out += p.parse_buffer(raw) or []
    return out


def pytest_collection_modifyitems(config, items):
    """Simulator tests need fc_router beside this repository (and the server's PX4 SITL): skip them
    where it is missing (CI), even when selected."""
    from pathlib import Path
    if (Path(__file__).resolve().parents[2] / "fc_router").is_dir():
        return
    skip = pytest.mark.skip(reason="sitl: fc_router is not beside flight_console here")
    for it in items:
        if "sitl" in it.keywords:
            it.add_marker(skip)
