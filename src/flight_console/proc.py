"""Child processes the console runs (recorders, guard, camera, AeroSLAM jobs).

Each runs in its own process group so a stop reaches everything it started (`ros2 launch`
orphans its container on SIGTERM; SIGINT to the group stops it cleanly). Output lines go to a
callback and a short tail kept for the UI.
"""
from __future__ import annotations

import os
import signal
import subprocess
import threading
import time
from collections import deque


class Child:
    def __init__(self, name: str, argv: list[str], on_line=None, on_exit=None, env: dict | None = None,
                 cwd: str | None = None, stdin: bool = False):
        self.name, self.argv, self.on_line, self.on_exit = name, argv, on_line, on_exit
        self.env, self.cwd, self.want_stdin = env, cwd, stdin
        self.proc: subprocess.Popen | None = None
        self.tail: deque = deque(maxlen=200)
        self.started: float | None = None
        self.ended: float | None = None
        self.returncode: int | None = None
        self._lock = threading.Lock()

    def start(self) -> None:
        with self._lock:
            if self.running:
                return
            self.proc = subprocess.Popen(
                self.argv, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1,
                stdin=subprocess.PIPE if self.want_stdin else subprocess.DEVNULL,
                start_new_session=True, env=self.env, cwd=self.cwd)
            self.started, self.ended, self.returncode = time.time(), None, None
            threading.Thread(target=self._pump, name=f"{self.name}-out", daemon=True).start()

    def _pump(self) -> None:
        proc = self.proc
        for line in proc.stdout:
            line = line.rstrip("\n")
            self.tail.append(line)
            if self.on_line:
                try:
                    self.on_line(line)
                except Exception as exc:   # noqa: BLE001
                    self.tail.append(f"[console] line handler failed: {exc}")
        proc.wait()
        self.ended, self.returncode = time.time(), proc.returncode
        if self.on_exit:
            try:
                self.on_exit(proc.returncode)
            except Exception:   # noqa: BLE001
                pass

    @property
    def running(self) -> bool:
        return self.proc is not None and self.proc.poll() is None

    @property
    def pid(self) -> int | None:
        return self.proc.pid if self.proc else None

    def send(self, line: str) -> None:
        if self.running and self.proc.stdin:
            try:
                self.proc.stdin.write(line + "\n")
                self.proc.stdin.flush()
            except OSError:
                pass

    def stop(self, timeout: float = 40.0, sigint_first: bool = True) -> int | None:
        """SIGINT to the group, then SIGTERM after `timeout`, then SIGKILL after 5 s."""
        proc = self.proc
        if proc is None or proc.poll() is not None:
            return proc.returncode if proc else None
        steps = ([signal.SIGINT] if sigint_first else []) + [signal.SIGTERM, signal.SIGKILL]
        waits = ([timeout] if sigint_first else []) + [10.0, 5.0]
        for sig, wait in zip(steps, waits):
            try:
                os.killpg(proc.pid, sig)
            except ProcessLookupError:
                break
            try:
                proc.wait(wait)
                break
            except subprocess.TimeoutExpired:
                continue
        # the group may outlive its leader (e.g. a launch's container): finish it
        deadline = time.time() + 10
        while time.time() < deadline:
            try:
                os.killpg(proc.pid, 0)
            except ProcessLookupError:
                break
            time.sleep(0.2)
        else:
            try:
                os.killpg(proc.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
        return proc.poll()

    def info(self) -> dict:
        return {"running": self.running, "pid": self.pid, "started": self.started, "ended": self.ended,
                "returncode": self.returncode}


def ros_bash(setup_files: list[str], command: str) -> list[str]:
    """argv that sources ROS 2 setup files (in order, failing if one fails) and execs `command`."""
    files = " ".join(f'"{os.path.expanduser(f)}"' for f in setup_files)
    return ["bash", "-c", f'for f in {files}; do . "$f" || exit 90; done; exec {command}']


def clean_env() -> dict:
    """The console's environment without its own venv, for children with their own interpreters."""
    env = dict(os.environ)
    venv = env.pop("VIRTUAL_ENV", None)
    if venv:
        env["PATH"] = os.pathsep.join(p for p in env.get("PATH", "").split(os.pathsep)
                                      if not p.startswith(venv))
    env.pop("PYTHONHOME", None)
    env["PYTHONUNBUFFERED"] = "1"
    return env
