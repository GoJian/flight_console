"""AeroSLAM for finished sessions, in three places (the Sessions panel's Local and Remote):
- **drone**: aeroslam/scripts/process_session.sh here, results in aeroslam/outputs/;
- **workstation**: a laptop in the field on the local network running the same AeroSLAM web service
  as the server; the session is uploaded to it (aeroslam/webapp/upload_client.py) and processed there;
- **remote**: uploaded to slam.aeromosaix.cloud (public 3D map hosting).
"Local" is the drone or the workstation (a setting kept in the console's state). One job at a time,
at low CPU priority, and not while recording or armed unless forced: the recorder comes first.

AeroSLAM is not real-time on the Orin (aeroslam README "Status and limits"); a live mode needs a
ROS 2 node and its own decision (ADR 0001 §6)."""
from __future__ import annotations

import ipaddress
import json
import re
from urllib.parse import urlsplit
import threading
import time
from collections import deque
from pathlib import Path

from .proc import Child, clean_env
from .sessions import session_path


TARGETS = ("drone", "workstation", "remote")
ALIASES = {"process": "drone", "upload": "remote"}          # the old job kinds
TS_NET = ipaddress.ip_network("100.64.0.0/10")             # Tailscale addresses


def local_url(url: str) -> str:
    """The workstation's URL, checked: http(s), on the local network (private or Tailscale address,
    a .local name, or a bare host name). Raises ValueError otherwise; '' clears it."""
    url = (url or "").strip().rstrip("/")
    if not url:
        return ""
    if "://" not in url:
        url = "http://" + url
    u = urlsplit(url)
    host = u.hostname or ""
    if u.scheme not in ("http", "https") or not host or u.username or u.query or u.fragment:
        raise ValueError("the workstation address must look like http://192.168.8.20:3001")
    try:
        ip = ipaddress.ip_address(host)
        ok = (ip.is_private and not ip.is_loopback) or ip in TS_NET
    except ValueError:
        ok = host.endswith(".local") or "." not in host
    if not ok:
        raise ValueError(f"{host} is not on the local network: the workstation must be a local address "
                         "(Remote is slam.aeromosaix.cloud)")
    return f"{u.scheme}://{u.netloc}{u.path}"


class Slam:
    def __init__(self, cfg, events, busy=lambda: False):
        self.cfg, self.events, self.busy = cfg, events, busy
        self.root = cfg.workspace / "aeroslam"
        self.python = Path(str(cfg["aeroslam"]["python"])).expanduser()
        self.upload_url = cfg["aeroslam"]["upload_url"]
        self._settings_file = cfg.state_dir / "slam_settings.json"
        self.local, self.workstation_url = "drone", ""
        try:
            self.workstation_url = local_url(str(cfg["aeroslam"].get("workstation_url") or ""))
        except ValueError:
            pass
        try:
            st = json.loads(self._settings_file.read_text())
            self.local = st["local"] if st.get("local") in ("drone", "workstation") else "drone"
            self.workstation_url = local_url(st.get("workstation_url", ""))
        except (OSError, ValueError, TypeError, KeyError):
            pass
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

    def settings(self, local: str | None = None, workstation_url: str | None = None, who: str = "") -> dict:
        """Where Local runs: the drone or the workstation (and its address)."""
        if local is not None:
            if local not in ("drone", "workstation"):
                raise ValueError("local is 'drone' or 'workstation'")
            self.local = local
        if workstation_url is not None:
            self.workstation_url = local_url(workstation_url)
        self._settings_file.write_text(json.dumps({"local": self.local, "workstation_url": self.workstation_url}))
        self.events.add("aeroslam", f"Local processing: {self.local}"
                        + (f" ({self.workstation_url})" if self.local == "workstation" else "")
                        + (f" (by {who})" if who else ""), "info")
        return self.status()

    def submit(self, kind: str, session: str, force: bool = False, who: str = "") -> dict:
        path = session_path(self.cfg, session)
        kind = ALIASES.get(kind, kind)
        if kind == "local":
            kind = self.local
        if kind not in TARGETS:
            raise ValueError(f"unknown target {kind}")
        why = self.ready()
        if why:
            raise RuntimeError(why)
        if kind == "workstation" and not self.workstation_url:
            raise RuntimeError("no workstation address set (Sessions panel, Local)")
        with self._lock:
            if self.child and self.child.running:
                raise RuntimeError("an AeroSLAM job is running; wait for it to finish")
            if self.busy() and not force:
                raise RuntimeError("recording or armed: AeroSLAM waits so the recorder keeps the CPU "
                                   "(use force to run anyway)")
            name = self.out_name(session)
            url = {"workstation": self.workstation_url, "remote": self.upload_url}.get(kind)
            job = {"id": f"{int(time.time())}-{kind}", "kind": kind, "session": session, "name": name, "url": url,
                   "state": "running", "step": None, "progress": None, "message": None,
                   "started": time.time(), "ended": None, "by": who}
            env = clean_env()
            if kind == "drone":
                env["PYTHON"] = str(self.python)
                env["SESSION"], env["PLACE"] = session, "drone"
                argv = ["nice", "-n", "10", "bash", str(self.root / "scripts" / "process_session.sh"),
                        str(path), name]
            else:
                pkg = self.root / "outputs" / name
                if kind == "remote" and (pkg / "package.json").is_file():
                    # processed on the drone: send the finished map, not the recording (ADR 0006)
                    job["sends"] = "package"
                    argv = ["nice", "-n", "5", str(self.python), str(self.root / "webapp" / "upload_client.py"),
                            url, "--package", str(pkg), "--name", session, "--wait"]
                else:
                    job["sends"] = "recording"
                    argv = ["nice", "-n", "5", str(self.python), str(self.root / "webapp" / "upload_client.py"),
                            url, str(path), "--name", session, "--wait"]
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
            if job["kind"] in ("drone", "process"):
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
                "current": self.current, "jobs": list(self.jobs)[:30], "upload_url": self.upload_url,
                "local": self.local, "workstation_url": self.workstation_url}
