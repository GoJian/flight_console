"""Recording sessions in ~/Flight_Data/sessions (flight_recorder's layout; read-only here)."""
from __future__ import annotations

import json
from pathlib import Path

from .recorder_ctl import dir_size


def sessions_root(cfg) -> Path:
    return cfg.flight_data / "sessions"


def describe(path: Path, sizes: bool = True) -> dict:
    files = sorted(p.name for p in path.iterdir() if not p.name.startswith("."))
    camera = [f for f in files if f.startswith("realsense_")]
    mav = [f for f in files if f.startswith("mavlink_log_")]
    lidar = [f for f in files if f.startswith("lidar_")]       # flight_recorder ADR 0005
    manifest = {}
    try:
        manifest = json.loads((path / "manifest.json").read_text())
    except (OSError, ValueError):
        pass
    live = [p.name[len(".recording-"):-len(".lock")] for p in path.glob(".recording-*.lock")]
    other = [f for f in files if f not in camera and f not in mav and f not in lidar and f != "manifest.json"]
    return {"name": path.name, "path": str(path), "camera": camera, "mavlink": mav, "lidar": lidar,
            "other": len(other),
            "started": manifest.get("started"), "ended": manifest.get("ended"),
            "bytes": dir_size(path) if sizes else None, "recording": live}


def list_sessions(cfg, limit: int = 30) -> list[dict]:
    root = sessions_root(cfg)
    if not root.is_dir():
        return []
    dirs = sorted((p for p in root.iterdir() if p.is_dir() and not p.name.startswith(".")),
                  key=lambda p: p.name, reverse=True)[:limit]
    return [describe(p) for p in dirs]


def session_path(cfg, name: str) -> Path:
    """A session folder by name; refuses anything outside the sessions folder."""
    root = sessions_root(cfg).resolve()
    p = (root / name).resolve()
    if p.parent != root or not p.is_dir():
        raise FileNotFoundError(name)
    return p
