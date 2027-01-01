"""Runs flight_recorder's camera, MAVLink and lidar recorders as independent processes
(flight_recorder ADR 0003: they join one session). The MAVLink recorder reads the console's UDP
copy of TELEM2 (ADR 0001 §2). The lidar (flight_recorder ADR 0005) goes with the camera: started
and stopped with it when the live map has a lidar publishing (`recorder.lidar: auto`, or `off`).
Optional auto-record: start them when PX4 arms, stop them a set time after it disarms."""
from __future__ import annotations

import os
import re
import threading
import time
from pathlib import Path

from .proc import Child, clean_env

KINDS = ("mavlink", "camera", "lidar")   # MAVLink first: it starts in a second, the camera needs several


def dir_size(path: Path) -> int:
    total = 0
    try:
        with os.scandir(path) as it:
            for e in it:
                try:
                    total += dir_size(Path(e.path)) if e.is_dir(follow_symlinks=False) \
                        else e.stat(follow_symlinks=False).st_size
                except OSError:
                    pass          # a file finalised or removed while we looked
    except OSError:
        pass
    return total


class RecorderControl:
    def __init__(self, cfg, events, camera=None, has_lidar=lambda: False):
        self.cfg, self.events, self.camera, self.has_lidar = cfg, events, camera, has_lidar
        self.lidar = str(cfg["recorder"].get("lidar", "auto"))
        self.exe = str(cfg.workspace / "flight_recorder" / ".venv" / "bin" / "flight-recorder")
        self.udp_port = int(cfg["fc"]["forward"]["recorder"])
        self.auto = bool(cfg["recorder"]["auto_record_on_arm"])
        self.stop_after_disarm_s = float(cfg["recorder"]["stop_after_disarm_s"])
        self.children: dict[str, Child] = {}
        self.state = {k: {"state": "idle", "session": None, "file": None, "error": None,
                          "result": None, "auto": False} for k in KINDS}
        self._lock = threading.Lock()
        self._disarm_timer: threading.Timer | None = None
        self._size = {"t": 0.0, "bytes": 0, "rate": 0.0, "session": None}

    # ---- control --------------------------------------------------------------------------
    def _session_for_start(self) -> Path:
        """The session a new recorder writes into: the running recorder's, else a new folder.
        Explicit (FLIGHT_SESSION_DIR), so two flights minutes apart never share a session
        (flight_recorder would otherwise join a session started less than 120 s ago)."""
        for k in KINDS:
            c, st = self.children.get(k), self.state[k]
            if c and c.running and st["session"]:
                return Path(st["session"])
        root = self.cfg.flight_data / "sessions"
        t = time.time()
        while True:
            path = root / time.strftime("%Y-%m-%d_%H%M%S", time.localtime(t))
            if not path.exists():
                return path
            t += 1

    def _with_lidar(self, kinds) -> list:
        """The lidar goes with the camera (ADR 0005), when the live map has one publishing."""
        kinds = [k for k in kinds if k != "lidar"]
        if "camera" in kinds and self.lidar == "auto" and self.has_lidar():
            kinds.append("lidar")
        return kinds

    def start(self, kinds=KINDS, auto: bool = False, who: str = "") -> dict:
        kinds = self._with_lidar(kinds)
        kinds = [k for k in KINDS if k in kinds]
        started = []
        with self._lock:
            session = self._session_for_start()
            for kind in kinds:
                if self.children.get(kind) and self.children[kind].running:
                    continue
                if kind == "camera" and self.camera:
                    self.camera.release_for_recording()
                argv = [self.exe, kind]
                if kind == "mavlink":
                    argv += ["--mavlink", f"udpin:127.0.0.1:{self.udp_port}"]
                st = self.state[kind]
                st.update(state="starting", file=None, error=None, result=None, auto=auto, session=str(session))
                env = clean_env()
                env["FLIGHT_DATA_DIR"] = str(self.cfg.flight_data)
                env["FLIGHT_SESSION_DIR"] = str(session)
                child = Child(f"rec-{kind}", argv, env=env,
                              on_line=lambda line, k=kind: self._line(k, line),
                              on_exit=lambda rc, k=kind: self._exit(k, rc))
                self.children[kind] = child
                child.start()
                started.append(kind)
        if started:
            self.events.add("recorder", f"{'auto-' if auto else ''}start: {', '.join(started)}"
                            + (f" (by {who})" if who else ""), "notice")
        return self.status()

    def stop(self, kinds=KINDS, who: str = "") -> dict:
        kinds = [k for k in kinds if k in KINDS] + (["lidar"] if "camera" in kinds else [])
        stopping = [k for k in kinds if self.children.get(k) and self.children[k].running]
        for k in stopping:
            self.state[k]["state"] = "stopping"
        if stopping:
            self.events.add("recorder", f"stop: {', '.join(stopping)}" + (f" (by {who})" if who else ""), "notice")
        threads = [threading.Thread(target=self.children[k].stop, kwargs={"timeout": 45.0}, daemon=True)
                   for k in stopping]
        for th in threads:
            th.start()
        return self.status()

    def stop_all_blocking(self) -> None:
        for k in KINDS:
            c = self.children.get(k)
            if c and c.running:
                c.stop(timeout=45.0)

    def set_auto(self, enabled: bool, who: str = "") -> dict:
        self.auto = bool(enabled)
        self.events.add("recorder", f"auto-record on arm {'on' if enabled else 'off'}"
                        + (f" (by {who})" if who else ""), "info")
        return self.status()

    # ---- arming -----------------------------------------------------------------------------
    def on_arm(self, armed: bool) -> None:
        if armed:
            if self._disarm_timer:
                self._disarm_timer.cancel()
                self._disarm_timer = None
            if self.auto:
                self.start(KINDS, auto=True)
        else:
            auto_kinds = [k for k in KINDS if self.state[k]["auto"] and self.children.get(k)
                          and self.children[k].running]
            if auto_kinds:
                self.events.add("recorder", f"disarmed: stopping in {self.stop_after_disarm_s:.0f} s", "info")
                self._disarm_timer = threading.Timer(self.stop_after_disarm_s, self.stop, args=(auto_kinds,))
                self._disarm_timer.daemon = True
                self._disarm_timer.start()

    # ---- output -------------------------------------------------------------------------------
    def _line(self, kind: str, line: str) -> None:
        st = self.state[kind]
        body = re.sub(r"^\d\d:\d\d:\d\d ", "", line)
        if body.startswith("session "):
            st["session"] = body.split(" ", 2)[1]
        elif kind == "camera" and re.search(r"recording (through ROS 2|from the live map \(\S+\)) to ", body):
            st["state"], st["file"] = "recording", body.rsplit(" ", 1)[-1].rstrip("/")
            self.events.add("recorder", "camera recording", "info")
        elif kind == "lidar" and "recording to" in body:
            st["state"], st["file"] = "recording", body.rsplit(" ", 1)[-1].rstrip("/")
            self.events.add("recorder", "lidar recording", "info")
        elif kind == "mavlink" and "logging to" in body:
            st["state"], st["file"] = "recording", body.rsplit(" ", 1)[-1]
            self.events.add("recorder", "MAVLink recording", "info")
        elif kind == "mavlink" and "still waiting for a HEARTBEAT" in body:
            st["state"] = "waiting"
        elif body.startswith(("camera: ", "mavlink: ", "lidar: ")) and "->" in body:
            st["result"] = body
        elif re.search(r"error|failed|did not come up|stopped before|exited early|another .* recorder", body, re.I):
            st["error"] = body
            self.events.add("recorder", f"{kind}: {body}", "error")

    def _exit(self, kind: str, rc: int) -> None:
        st = self.state[kind]
        st["state"] = "idle" if rc == 0 and not st["error"] else "failed"
        st["auto"] = False
        msg = st["result"] or st["error"] or f"exited with code {rc}"
        self.events.add("recorder", f"{kind} finished: {msg}", "info" if st["state"] == "idle" else "error")
        if kind == "camera" and self.camera:
            self.camera.recording_ended()

    # ---- status -------------------------------------------------------------------------------
    def status(self) -> dict:
        out = {"auto": self.auto, "stop_after_disarm_s": self.stop_after_disarm_s, "kinds": {}}
        session = None
        for k in KINDS:
            st = dict(self.state[k])
            c = self.children.get(k)
            st["running"] = bool(c and c.running)
            st["since"] = c.started if c and c.running else None
            st["tail"] = list(c.tail)[-3:] if c else []
            out["kinds"][k] = st
            if st["running"] and st["session"]:
                session = st["session"]
        out["session"] = session or self.state["camera"]["session"] or self.state["mavlink"]["session"]
        out["lidar"] = self.lidar
        now = time.time()
        if session and now - self._size["t"] > 2.0:
            size = dir_size(Path(session))
            if self._size["session"] == session and self._size["t"]:
                self._size["rate"] = max(size - self._size["bytes"], 0) / (now - self._size["t"])
            else:
                self._size["rate"] = 0.0
            self._size.update(t=now, bytes=size, session=session)
        if session:
            out["bytes"], out["bytes_per_s"] = self._size["bytes"], round(self._size["rate"])
        out["recording"] = any(out["kinds"][k]["running"] for k in KINDS)
        return out
