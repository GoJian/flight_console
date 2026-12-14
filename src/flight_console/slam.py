"""AeroSLAM on the drone: process finished sessions (aeroslam/scripts/process_session.sh) and
upload them to the map service (aeroslam/webapp/upload_client.py). One job at a time, at low
CPU priority, and not while recording or armed unless forced: the recorder comes first.

AeroSLAM is not real-time on the Orin (aeroslam README "Status and limits"); a live mode needs a
ROS 2 node and its own decision (ADR 0001 §6)."""
from __future__ import annotations

import json
import re
import threading
import time
from collections import deque
from pathlib import Path

from .proc import Child, clean_env
from .sessions import session_path


class Slam:
    def __init__(self, cfg, events, busy=lambda: False):
        self.cfg, self.events, self.busy = cfg, events, busy
        self.root = cfg.workspace / "aeroslam"
        self.python = Path(str(cfg["aeroslam"]["python"])).expanduser()
        self.upload_url = cfg["aeroslam"]["upload_url"]
        self.jobs: deque = deque(maxlen=50)
        self.child: Child | None = None
        self.current: dict | None = None
        self._lock = threading.Lock()
        self._file = cfg.state_dir / "slam_jobs.json"
        try:
            self.jobs.extend(json.loads(self._file.read_text()))
            for j in self.jobs:
                if j["state"] in ("running", "queued"):
                    j["state"], j["message"] = "interrupted", "console restarted"
        except (OSError, ValueError):
            pass

    @staticmethod
    def out_name(session: str) -> str:
        return "s_" + re.sub(r"[^A-Za-z0-9_-]", "_", session)

    def ready(self) -> str | None:
        """None if AeroSLAM can run, else why not."""
        if not (self.root / "scripts" / "process_session.sh").exists():
            return f"AeroSLAM not found at {self.root}"
        if not self.python.exists():
            return f"AeroSLAM environment missing ({self.python}); see flight_console README"
        return None

    def submit(self, kind: str, session: str, force: bool = False, who: str = "") -> dict:
        path = session_path(self.cfg, session)
        why = self.ready()
        if why:
            raise RuntimeError(why)
        if kind not in ("process", "upload"):
            raise ValueError(kind)
        with self._lock:
            if self.child and self.child.running:
                raise RuntimeError("an AeroSLAM job is running; wait for it to finish")
            if self.busy() and not force:
                raise RuntimeError("recording or armed: AeroSLAM waits so the recorder keeps the CPU "
                                   "(use force to run anyway)")
            name = self.out_name(session)
            job = {"id": f"{int(time.time())}-{kind}", "kind": kind, "session": session, "name": name,
                   "state": "running", "step": None, "progress": None, "message": None,
                   "started": time.time(), "ended": None, "by": who}
            env = clean_env()
            if kind == "process":
                env["PYTHON"] = str(self.python)
                argv = ["nice", "-n", "10", "bash", str(self.root / "scripts" / "process_session.sh"),
                        str(path), name]
            else:
                argv = ["nice", "-n", "5", str(self.python), str(self.root / "webapp" / "upload_client.py"),
                        self.upload_url, str(path), "--name", session, "--wait"]
            self.current = job
            self.jobs.appendleft(job)
            self.child = Child(f"aeroslam-{kind}", argv, env=env, cwd=str(self.root),
                               on_line=lambda line, j=job: self._line(j, line),
                               on_exit=lambda rc, j=job: self._exit(j, rc))
            self.child.start()
        self.events.add("aeroslam", f"{kind} started: {session}" + (f" (by {who})" if who else ""), "info")
        self._save()
        return job

    def cancel(self, who: str = "") -> None:
        if self.child and self.child.running:
            self.events.add("aeroslam", "job cancelled" + (f" (by {who})" if who else ""), "warning")
            if self.current:
                self.current["message"] = "cancelled"
            self.child.stop(timeout=10.0)

    def _line(self, job: dict, line: str) -> None:
        line = line.strip()
        if not line:
            return
        m = re.match(r"== (\d)/(\d) (.+)", line)
        if m:
            job["step"], job["progress"] = m.group(3), round(100 * (int(m.group(1)) - 1) / int(m.group(2)))
        for seg in line.split("\r"):
            m = re.search(r"(upload|processing|done|queued)\s+([\d.]+) %", seg)
            if m:
                job["step"], job["progress"] = m.group(1), float(m.group(2))
            if "map ready:" in seg:
                job["result_url"] = seg.split("map ready:", 1)[1].strip()
        job["message"] = line[-200:]

    def _exit(self, job: dict, rc: int) -> None:
        job["ended"] = time.time()
        if rc == 0:
            job["state"], job["progress"] = "done", 100
            out = self.root / "outputs" / job["name"]
            if job["kind"] == "process":
                try:
                    job["stats"] = json.loads((out / "stats.json").read_text())
                except (OSError, ValueError):
                    pass
                if (out / "web" / "index.html").exists():
                    job["viewer"] = f"/slam/{job['name']}/web/index.html"
        else:
            job["state"] = "cancelled" if job.get("message") == "cancelled" else "failed"
        self.events.add("aeroslam", f"{job['kind']} {job['state']}: {job['session']}",
                        "info" if rc == 0 else "error")
        self.current = None
        self._save()

    def _save(self) -> None:
        try:
            self._file.write_text(json.dumps(list(self.jobs), default=str))
        except OSError:
            pass

    def status(self) -> dict:
        return {"ready": self.ready() is None, "why": self.ready(), "running": bool(self.child and self.child.running),
                "current": self.current, "jobs": list(self.jobs)[:15], "upload_url": self.upload_url}
