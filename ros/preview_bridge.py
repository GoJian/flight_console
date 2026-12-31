#!/usr/bin/env python3
"""Camera preview bridge for flight_console (runs on ROS 2's system Python, not the console venv).

Subscribes (best effort, queue 1) to the RealSense topics that flight_recorder's camera launch or
the console's preview camera publish, and sends small JPEGs to the console over local UDP:
  b"F" + stream name (8 bytes, space-padded) + float64 capture stamp + JPEG    one frame
  b"S" + JSON {"hz": {...}, "res": {...}}                                       once a second
The console says what it wants on stdin, one JSON object per line:
  {"streams": ["color", "depth"], "fps": 5, "width": 640, "quality": 60}
Rates and sizes come from the small camera_info topics, always subscribed. The images themselves
are subscribed only while the console wants frames of that stream: three raw 1280x720 streams at
30 Hz cost about a quarter of a core in Python just to receive.

    python3 ros/preview_bridge.py --port 14590
"""
import argparse
import json
import socket
import struct
import sys
import threading
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import CameraInfo, Image

NS = "/camera/camera"
DOWN = "/camera_down/camera_down"   # the live map's RealSense facing the ground (live_slam_map, 2026-12-31)
TOPICS = {"color": f"{NS}/color/image_raw", "depth": f"{NS}/depth/image_rect_raw",
          "infra1": f"{NS}/infra1/image_rect_raw",
          "d_color": f"{DOWN}/color/image_raw", "d_depth": f"{DOWN}/depth/image_rect_raw"}
INFO = {"color": f"{NS}/color/camera_info", "depth": f"{NS}/depth/camera_info",
        "infra1": f"{NS}/infra1/camera_info",
        "d_color": f"{DOWN}/color/camera_info", "d_depth": f"{DOWN}/depth/camera_info"}
MAX_DGRAM = 65000


def to_bgr(stream: str, msg: Image, width: int) -> np.ndarray:
    """BGR preview image at most `width` wide: shrunk first (nearest for depth), then converted,
    so a 1280x720 frame costs a few milliseconds."""
    h, w = msg.height, msg.width
    buf = np.frombuffer(msg.data, dtype=np.uint8)
    out_w = min(width, w)
    size = (out_w, int(h * out_w / w))
    if stream in ("depth", "d_depth"):
        raw = buf.view(np.uint16).reshape(h, msg.step // 2)[:, :w]
        d = cv2.resize(raw, size, interpolation=cv2.INTER_NEAREST).astype(np.float32) * 0.001
        valid = d > 0
        scaled = np.clip((d - 0.2) / (6.0 - 0.2), 0, 1)
        img = cv2.applyColorMap((255 - scaled * 255).astype(np.uint8), cv2.COLORMAP_JET)
        img[~valid] = 0
        return img
    if msg.encoding in ("rgb8", "bgr8"):
        img = cv2.resize(buf.reshape(h, msg.step)[:, :w * 3].reshape(h, w, 3), size, interpolation=cv2.INTER_AREA)
        return cv2.cvtColor(img, cv2.COLOR_RGB2BGR) if msg.encoding == "rgb8" else img
    if msg.encoding in ("mono8", "8UC1"):
        img = cv2.resize(buf.reshape(h, msg.step)[:, :w], size, interpolation=cv2.INTER_AREA)
        return cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
    raise ValueError(f"unsupported encoding {msg.encoding}")


class Bridge(Node):
    def __init__(self, port: int):
        super().__init__("flight_console_preview")
        self.dest = ("127.0.0.1", port)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.latest: dict = {}
        self.sent_stamp: dict = {}
        self.counts = {k: 0 for k in TOPICS}
        self.res: dict = {}
        self.want = {"streams": [], "fps": 5, "width": 640, "quality": 60}
        self.lock = threading.Lock()
        self.qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST)
        # rates: camera_info, raw (counted, not unpacked). Each message costs rclpy about 1.5 ms here,
        # so while nobody watches only depth is counted; a stream being watched is counted too.
        self.res_t: dict = {}
        self.info_subs: dict = {}
        self.subs: dict = {}                 # stream -> image subscription, only while wanted
        self._subscribe(set())
        self.last_stats = time.time()
        self.next_frame = 0.0
        self.create_timer(0.1, self._tick)           # frames go out at most 10 per second

    def _info(self, k: str, raw: bytes) -> None:
        self.counts[k] += 1
        now = time.time()
        if now - self.res_t.get(k, 0) > 5.0:          # the size: one message unpacked every 5 s
            self.res_t[k] = now
            msg = deserialize_message(raw, CameraInfo)
            self.res[k] = f"{msg.width}x{msg.height}"

    def _on(self, k: str, msg: Image) -> None:
        with self.lock:
            self.latest[k] = msg

    def _subscribe(self, wanted: set) -> None:
        """Image subscriptions follow what the console wants (on the executor thread)."""
        counted = wanted | {"depth"}
        for k in [k for k in self.info_subs if k not in counted]:
            self.destroy_subscription(self.info_subs.pop(k))
            self.counts[k] = 0
        for k in counted - set(self.info_subs):
            self.info_subs[k] = self.create_subscription(CameraInfo, INFO[k], lambda m, k=k: self._info(k, m),
                                                         self.qos, raw=True)
        for k in [k for k in self.subs if k not in wanted]:
            self.destroy_subscription(self.subs.pop(k))
            with self.lock:
                self.latest.pop(k, None)
        for k in wanted - set(self.subs):
            self.subs[k] = self.create_subscription(Image, TOPICS[k], lambda m, k=k: self._on(k, m), self.qos)

    def _tick(self) -> None:
        now = time.time()
        if now - self.last_stats >= 1.0:
            span = now - self.last_stats
            hz = {k: round(n / span, 1) for k, n in self.counts.items() if k in self.info_subs}
            self.counts = {k: 0 for k in TOPICS}
            self.last_stats = now
            self.sock.sendto(b"S" + json.dumps({"hz": hz, "res": self.res}).encode(), self.dest)
        want = self.want
        self._subscribe(set(want["streams"]))
        if not want["streams"] or now < self.next_frame:
            return
        self.next_frame = now + 1.0 / max(float(want["fps"]), 0.2)
        for k in want["streams"]:
            with self.lock:
                msg = self.latest.get(k)
            if msg is None:
                continue
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            if self.sent_stamp.get(k) == stamp:
                continue
            self.sent_stamp[k] = stamp
            try:
                img = to_bgr(k, msg, int(want["width"]))
            except ValueError:
                continue
            q = int(want["quality"])
            while True:
                ok, jpg = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, q])
                if not ok:
                    break
                if len(jpg) + 17 <= MAX_DGRAM:
                    self.sock.sendto(b"F" + k.ljust(8).encode() + struct.pack("<d", stamp) + jpg.tobytes(),
                                     self.dest)
                    break
                if q > 25:
                    q -= 15
                else:
                    img = cv2.resize(img, (img.shape[1] // 2, img.shape[0] // 2))


def read_commands(node: Bridge) -> None:
    for line in sys.stdin:
        try:
            cmd = json.loads(line)
        except ValueError:
            continue
        w = dict(node.want)
        w.update({k: cmd[k] for k in ("streams", "fps", "width", "quality") if k in cmd})
        w["streams"] = [s for s in w["streams"] if s in TOPICS]
        node.want = w
    rclpy.shutdown()     # console closed our stdin: exit


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=14590)
    args = ap.parse_args()
    rclpy.init()
    node = Bridge(args.port)
    threading.Thread(target=read_commands, args=(node,), daemon=True).start()
    try:
        rclpy.spin(node)
    except Exception:   # noqa: BLE001 - shutdown from the stdin thread ends spin with an exception
        pass


if __name__ == "__main__":
    main()
