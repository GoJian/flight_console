"""The live map, read from its files (live_map ADR 0001/0002). The console starts nothing here and
imports no ROS: live-map.service writes, the console reads. Its controls: Reset map (restart the
service: a fresh map, odometry from 0 again) and Pause / Resume (stop / start it, to save compute;
it starts again at boot), refused while recording or armed.

  <run_dir>/state.json   aeromosaix.live_map/1: sensors, tracking, map rate, problems
  <run_dir>/map.json     aeromosaix.live_map.map/1: hazards, landing spots, the way home, product
  <run_dir>/view.bin     the 3D view (points around the drone), served as is to the page
"""
from __future__ import annotations

import json
import subprocess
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
    def __init__(self, run_dir: str | Path = "/run/live-map", max_age_s: float = 3.0,
                 unit: str = "live-map.service", reset_gap_s: float = 30, run=subprocess.run):
        self.dir = Path(run_dir)
        self.max_age_s = max_age_s
        self._view = (None, None)        # (mtime_ns, bytes)
        self.unit, self.reset_gap_s, self._run = unit, reset_gap_s, run
        self.last_reset = 0.0
        self._svc = (0.0, None)          # (checked at, systemctl is-active)

    def service(self) -> Optional[str]:
        """systemd's state of the unit (active, inactive, activating, failed ...), checked every 2 s."""
        now = time.time()
        if now - self._svc[0] > 2.0:
            try:
                r = self._run(["systemctl", "is-active", self.unit], capture_output=True, text=True, timeout=5)
                self._svc = (now, (r.stdout or "").strip() or None)
            except (OSError, subprocess.SubprocessError):
                self._svc = (now, None)
        return self._svc[1]

    def pause(self, on: bool, refusal: Optional[str] = None) -> dict:
        """Pause (stop the service) or resume (start it). Nothing is lost: the saved map runs stay on
        disk; resuming starts a fresh map. The unit stays enabled, so a reboot starts it again."""
        if refusal:
            raise RuntimeError(refusal)
        verb = "stop" if on else "start"
        r = self._run(["systemctl", verb, "--no-block", self.unit], capture_output=True, text=True, timeout=15)
        if r.returncode != 0:
            raise RuntimeError(f"could not {verb} {self.unit}: {(r.stderr or r.stdout).strip()[:200]}")
        self._svc = (0.0, None)
        self._view = (None, None)
        return {"ok": True, "paused": on, "unit": self.unit}

    def reset(self, refusal: Optional[str] = None) -> dict:
        """Restart live-map.service: the map is cleared and odometry starts again at 0 where the drone
        is. The saved map run stays on disk; a new one starts. Allowed for this user by a polkit rule
        that names only this unit and the restart verb (install_service.sh)."""
        if refusal:
            raise RuntimeError(refusal)
        wait = self.last_reset + self.reset_gap_s - time.time()
        if wait > 0:
            raise RuntimeError(f"the map was just reset; again in {wait:.0f} s")
        r = self._run(["systemctl", "restart", "--no-block", self.unit], capture_output=True, text=True, timeout=15)
        if r.returncode != 0:
            raise RuntimeError(f"could not restart {self.unit}: {(r.stderr or r.stdout).strip()[:200]}")
        self.last_reset = time.time()
        self._view = (None, None)
        return {"ok": True, "unit": self.unit}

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
            "environment": (st.get("environment") or {}).get("class"),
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
