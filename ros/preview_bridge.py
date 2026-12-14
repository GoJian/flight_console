#!/usr/bin/env python3
"""Camera preview bridge for flight_console (runs on ROS 2's system Python, not the console venv).

Subscribes (best effort, queue 1) to the RealSense topics that flight_recorder's camera launch or
the console's preview camera publish, and sends small JPEGs to the console over local UDP:
  b"F" + stream name (8 bytes, space-padded) + float64 capture stamp + JPEG    one frame
  b"S" + JSON {"hz": {...}, "res": {...}}                                       once a second
The console says what it wants on stdin, one JSON object per line:
  {"streams": ["color", "depth"], "fps": 5, "width": 640, "quality": 60}
Nothing is encoded while nobody wants frames; the subscriptions stay (they only count frames).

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
from sensor_msgs.msg import Image

NS = "/camera/camera"
TOPICS = {"color": f"{NS}/color/image_raw", "depth": f"{NS}/depth/image_rect_raw",
          "infra1": f"{NS}/infra1/image_rect_raw"}
MAX_DGRAM = 65000


def to_bgr(stream: str, msg: Image, width: int) -> np.ndarray:
    """BGR preview image at most `width` wide: shrunk first (nearest for depth), then converted,
    so a 1280x720 frame costs a few milliseconds."""
    h, w = msg.height, msg.width
    buf = np.frombuffer(msg.data, dtype=np.uint8)
    out_w = min(width, w)
    size = (out_w, int(h * out_w / w))
    if stream == "depth":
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
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST)
        for k, topic in TOPICS.items():
            self.create_subscription(Image, topic, lambda m, k=k: self._on(k, m), qos)
        self.last_stats = time.time()
        self.next_frame = 0.0
        self.create_timer(0.02, self._tick)

    def _on(self, k: str, msg: Image) -> None:
        self.counts[k] += 1
        self.res[k] = f"{msg.width}x{msg.height}"
        with self.lock:
            self.latest[k] = msg

    def _tick(self) -> None:
        now = time.time()
        if now - self.last_stats >= 1.0:
            span = now - self.last_stats
            hz = {k: round(n / span, 1) for k, n in self.counts.items()}
            self.counts = {k: 0 for k in TOPICS}
            self.last_stats = now
            self.sock.sendto(b"S" + json.dumps({"hz": hz, "res": self.res}).encode(), self.dest)
        want = self.want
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
