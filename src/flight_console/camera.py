"""Camera preview: the ROS 2 bridge (ros/preview_bridge.py) and, when nothing records, a preview
camera. Only one program can open the RealSense: the recorder's camera launch has priority, so
the preview camera is stopped before a camera recording starts and restarted after it ends.
While recording, the bridge reads the recorder's own topics (measured: recording unaffected).
While the live map runs (live-map.service) it holds the camera: no preview camera is started and
the bridge shows the live map's topics (the same names)."""
from __future__ import annotations

import json
import socket
import struct
import threading
import time

from .config import REPO
from .proc import Child, clean_env, ros_bash


class Camera:
    def __init__(self, cfg, events, live_map=lambda: False):
        self.cfg, self.events = cfg, events
        self.live_map = live_map          # () -> True while live-map.service holds the camera
        c = cfg["camera"]
        self.port = int(c["bridge_port"])
        self.setup = list(c["ros_setup"])
        self.profile = c["preview_profile"]
        self.serial = str(c.get("serial") or "")
        self.max_fps = float(c["preview_fps"])
        self.bridge: Child | None = None
        self.preview: Child | None = None
        self.preview_wanted = False
        self._resume_after_recording = False
        self.frames: dict = {}       # stream -> (seq, stamp, jpeg bytes, received)
        self.stats: dict = {"hz": {}, "res": {}, "t": None}
        self._seq = 0
        self._want_by_client: dict = {}
        self._sent_want = None
        self._lock = threading.Lock()
        self._sock: socket.socket | None = None
        self._stop = threading.Event()
        self.recording = False

    # ---- bridge ---------------------------------------------------------------------------------
    def start(self) -> None:
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4 << 20)
        self._sock.bind(("127.0.0.1", self.port))
        self._sock.settimeout(0.5)
        threading.Thread(target=self._recv, name="camera-recv", daemon=True).start()
        self._start_bridge()

    def _start_bridge(self) -> None:
        script = REPO / "ros" / "preview_bridge.py"
        self.bridge = Child("preview-bridge", ros_bash(self.setup, f'python3 "{script}" --port {self.port}'),
                            env=clean_env(), stdin=True, on_exit=self._bridge_exit)
        self.bridge.start()
        self._sent_want = None
        self._push_want()

    def _bridge_exit(self, rc: int) -> None:
        if self._stop.is_set():
            return
        self.events.add("camera", f"preview bridge exited ({rc}); restarting in 5 s", "warning")
        def later():
            time.sleep(5)
            if not self._stop.is_set():
                self._start_bridge()
        threading.Thread(target=later, daemon=True).start()

    def _recv(self) -> None:
        while not self._stop.is_set():
            try:
                data = self._sock.recv(65535)
            except (socket.timeout, OSError):
                continue
            if data[:1] == b"F" and len(data) > 17:
                name = data[1:9].decode().strip()
                stamp = struct.unpack("<d", data[9:17])[0]
                with self._lock:
                    self._seq += 1
                    self.frames[name] = (self._seq, stamp, data[17:], time.time())
            elif data[:1] == b"S":
                try:
                    s = json.loads(data[1:])
                    s["t"] = time.time()
                    self.stats = s
                except ValueError:
                    pass

    # ---- what the browsers want ---------------------------------------------------------------
    def want(self, client: str, streams: list[str], fps: float, width: int, quality: int = 60) -> None:
        """Each browser states its wish; the bridge encodes the union at the highest rate asked."""
        with self._lock:
            if streams:
                self._want_by_client[client] = (tuple(streams), fps, width, quality)
            else:
                self._want_by_client.pop(client, None)
        self._push_want()

    def _push_want(self) -> None:
        with self._lock:
            wants = list(self._want_by_client.values())
        streams = sorted({s for w in wants for s in w[0]})
        want = {"streams": streams,
                "fps": min(max([w[1] for w in wants], default=1), self.max_fps),
                "width": max([w[2] for w in wants], default=320),
                "quality": max([w[3] for w in wants], default=50)}
        if want != self._sent_want and self.bridge:
            self.bridge.send(json.dumps(want))
            self._sent_want = want

    def latest(self, stream: str):
        with self._lock:
            return self.frames.get(stream)

    # ---- preview camera (when nothing records) --------------------------------------------------
    def set_preview(self, on: bool, who: str = "") -> dict:
        self.preview_wanted = bool(on)
        if on and not self.recording:
            self._start_preview()
        elif not on:
            self._stop_preview()
        self.events.add("camera", f"preview camera {'on' if on else 'off'}" + (f" (by {who})" if who else ""), "info")
        return self.status()

    def _start_preview(self) -> None:
        if self.preview and self.preview.running:
            return
        if self.live_map():
            return                        # the live map's camera is already streaming
        p = self.profile
        cmd = ("ros2 launch realsense2_camera rs_launch.py camera_namespace:=camera camera_name:=camera "
               f"enable_color:=true enable_depth:=true enable_infra1:=true enable_infra2:=false "
               f"rgb_camera.color_profile:={p} depth_module.depth_profile:={p} depth_module.infra_profile:={p}"
               + (f" serial_no:=\"'{self.serial}'\"" if self.serial.isalnum() else ""))   # quoted: else ROS reads a number
        self.preview = Child("preview-camera", ros_bash(self.setup, cmd), env=clean_env())
        self.preview.start()

    def _stop_preview(self) -> None:
        if self.preview and self.preview.running:
            self.preview.stop(sigint_first=False)   # nothing to finalise: SIGTERM to the group at once

    def release_for_recording(self) -> None:
        """Called before the recorder opens the camera."""
        self.recording = True
        self._resume_after_recording = self.preview_wanted
        if self.preview and self.preview.running:
            self.events.add("camera", "preview camera handed over to the recorder", "info")
            self._stop_preview()
            time.sleep(0.5)                          # let the USB device settle

    def recording_ended(self) -> None:
        self.recording = False
        if self._resume_after_recording and self.preview_wanted:
            def later():
                time.sleep(2.0)
                if self.preview_wanted and not self.recording:
                    self._start_preview()
            threading.Thread(target=later, daemon=True).start()

    def status(self) -> dict:
        s = self.stats
        live = bool(s.get("t") and time.time() - s["t"] < 3 and any(v > 0 for v in s.get("hz", {}).values()))
        source = ("live map" if self.live_map() else "recorder" if self.recording
                  else "preview" if self.preview and self.preview.running else None)
        return {"bridge": bool(self.bridge and self.bridge.running), "preview_on": self.preview_wanted,
                "preview_running": bool(self.preview and self.preview.running), "source": source,
                "live": live, "hz": s.get("hz", {}), "res": s.get("res", {})}

    def stop(self) -> None:
        self._stop.set()
        self._stop_preview()
        if self.bridge:
            self.bridge.stop(timeout=5.0)
