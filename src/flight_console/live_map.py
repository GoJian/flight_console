"""The live map, read from its files (live_map ADR 0001/0002). The console starts nothing here and
imports no ROS: live-map.service writes, the console reads.

  <run_dir>/state.json   aeromosaix.live_map/1: sensors, tracking, map rate, problems
  <run_dir>/map.json     aeromosaix.live_map.map/1: hazards, landing spots, the way home, product
  <run_dir>/view.bin     the 3D view (points around the drone), served as is to the page
"""
from __future__ import annotations

import json
import time
from pathlib import Path
from typing import Optional

STATE_SCHEMA = "aeromosaix.live_map/1"
MAP_SCHEMA = "aeromosaix.live_map.map/1"


def _read(path: Path, schema: str, now: float, max_age_s: float) -> Optional[dict]:
    try:
        d = json.loads(path.read_text())
    except (OSError, ValueError):
        return None
    if d.get("schema") != schema or now - float(d.get("time", 0)) > max_age_s:
        return None
    return d


class LiveMap:
    def __init__(self, run_dir: str | Path = "/run/live-map", max_age_s: float = 3.0):
        self.dir = Path(run_dir)
        self.max_age_s = max_age_s
        self._view = (None, None)        # (mtime_ns, bytes)

    def state(self, now: float | None = None) -> Optional[dict]:
        return _read(self.dir / "state.json", STATE_SCHEMA, now or time.time(), self.max_age_s)

    def map(self, now: float | None = None) -> Optional[dict]:
        return _read(self.dir / "map.json", MAP_SCHEMA, now or time.time(), self.max_age_s)

    def running(self, now: float | None = None) -> bool:
        return self.state(now) is not None

    def status(self, now: float | None = None) -> Optional[dict]:
        """What the page shows; None while the live map is not running."""
        now = now or time.time()
        st = self.state(now)
        if st is None:
            return None
        mp = self.map(now) or {}
        v = st.get("vslam") or {}
        haz = mp.get("hazards") or {}
        land = mp.get("landing") or {}
        prod = mp.get("product") or {}
        return {
            "ok": st.get("ok"), "problems": st.get("problems", []),
            "tracking": v.get("state"), "vo_hz": v.get("hz"), "pose": mp.get("pose") or v.get("pose"),
            "map_hz": (st.get("map") or {}).get("hz"),
            "sensors": st.get("sensors") or {}, "thermal": st.get("thermal"),
            "blocks": mp.get("blocks"), "points": mp.get("points"), "version": mp.get("version"),
            "nearest_m": haz.get("nearest_m"), "sectors": haz.get("sectors"),
            "up_m": haz.get("up_m"), "down_m": haz.get("down_m"),
            "sites": land.get("sites") or [], "home": mp.get("home"),
            "product": {k: prod.get(k) for k in ("dir", "writing", "stopped", "waiting", "blocks_written", "snapshots")}
            if prod else None,
            "moving": mp.get("moving"), "keeper": bool(mp),
        }

    def view(self) -> Optional[bytes]:
        p = self.dir / "view.bin"
        try:
            m = p.stat().st_mtime_ns
            if time.time() - m / 1e9 > self.max_age_s * 2:
                return None
            if m != self._view[0]:
                self._view = (m, p.read_bytes())
        except OSError:
            return None
        return self._view[1]
