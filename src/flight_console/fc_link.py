"""The flight-controller link: reads PX4's MAVLink from TELEM2 and fans it out (ADR 0001 §2).

Listen-only by construction: the serial port is opened O_RDONLY, so this process holds no file
descriptor that could write to the flight controller. Each parsed packet is copied unchanged to
local UDP ports (flight_recorder, vsa_guard, optional extra listeners) with sendto() on a plain
UDP socket that is never connected to the flight controller.

`source` is a serial device path, or `udp:<port>` to read MAVLink from a local UDP port instead
(PX4 SITL, a replay, tests).
"""
from __future__ import annotations

import os
import select
import socket
import termios
import threading
import time

os.environ.setdefault("MAVLINK20", "1")
from pymavlink.dialects.v20 import common as mavlink  # noqa: E402

BAUDS = {57600: termios.B57600, 115200: termios.B115200, 230400: termios.B230400,
         460800: termios.B460800, 921600: termios.B921600}


def open_serial_readonly(path: str, baud: int) -> int:
    fd = os.open(path, os.O_RDONLY | os.O_NOCTTY | os.O_NONBLOCK)
    a = termios.tcgetattr(fd)
    a[0] = a[1] = a[3] = 0                                   # raw: no input/output/local processing
    a[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
    a[4] = a[5] = BAUDS[baud]
    a[6][termios.VMIN], a[6][termios.VTIME] = 0, 0
    termios.tcsetattr(fd, termios.TCSANOW, a)
    termios.tcflush(fd, termios.TCIFLUSH)
    return fd


class FcLink(threading.Thread):
    def __init__(self, source: str, baud: int, targets: list[tuple[str, int]], vehicle, events=None):
        super().__init__(name="fc-link", daemon=True)
        self.source, self.baud, self.vehicle, self.events = source, baud, vehicle, events
        self.targets = list(targets)
        self.stop_event = threading.Event()
        self.out = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.status = {"source": source, "baud": baud, "open": False, "error": None,
                       "bytes": 0, "bad_bytes": 0, "forwarded": 0, "targets": [f"{h}:{p}" for h, p in targets]}

    def _open(self):
        if self.source.startswith("udp:"):
            s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            s.bind(("127.0.0.1", int(self.source.split(":", 1)[1])))
            s.setblocking(False)
            return s.fileno(), (lambda: s.recv(65535)), s.close
        fd = open_serial_readonly(self.source, self.baud)
        return fd, (lambda: os.read(fd, 4096)), (lambda: os.close(fd))

    def run(self) -> None:
        backoff = 1.0
        while not self.stop_event.is_set():
            try:
                fd, read, close = self._open()
            except OSError as exc:
                if self.status["error"] != str(exc) and self.events:
                    self.events.add("fc", f"cannot open {self.source}: {exc}", "error")
                self.status.update(open=False, error=str(exc))
                self.stop_event.wait(backoff)
                backoff = min(backoff * 2, 10.0)
                continue
            backoff = 1.0
            self.status.update(open=True, error=None)
            if self.events:
                self.events.add("fc", f"listening on {self.source}"
                                + (f" @ {self.baud}" if not self.source.startswith("udp:") else "")
                                + " (read-only)", "info")
            parser = mavlink.MAVLink(None)
            parser.robust_parsing = True
            try:
                self._loop(fd, read, parser)
            except OSError as exc:
                self.status.update(open=False, error=str(exc))
                if self.events:
                    self.events.add("fc", f"link error on {self.source}: {exc}", "error")
            finally:
                close()

    def _loop(self, fd: int, read, parser) -> None:
        while not self.stop_event.is_set():
            r, _, _ = select.select([fd], [], [], 0.25)
            self.vehicle.tick()
            if not r:
                continue
            data = read()
            if not data:
                continue
            t = time.time()
            self.status["bytes"] += len(data)
            for m in parser.parse_buffer(data) or []:
                if m.get_type() == "BAD_DATA":
                    self.status["bad_bytes"] += len(m.get_msgbuf() or b"")
                    continue
                raw = m.get_msgbuf()
                if raw:
                    for target in self.targets:
                        try:
                            self.out.sendto(bytes(raw), target)
                        except OSError:
                            pass       # nobody listening on a local port is normal
                    self.status["forwarded"] += 1
                self.vehicle.feed(m, t)

    def stop(self) -> None:
        self.stop_event.set()
