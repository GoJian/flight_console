"""`flight-console`: run the console server on the drone.

    flight-console                         # config/console.yaml, http://<drone>:8080
    flight-console --config my.yaml --port 8081
    flight-console --fc-source udp:14600   # read MAVLink from a UDP port (PX4 SITL, a replay)

Under systemd (scripts/install_service.sh) the listening socket, port 80, is handed over by
flight-console.socket, so the console itself runs without any privilege.
"""
from __future__ import annotations

import argparse
import os
import socket

from . import config


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="flight-console", description=__doc__.split("\n\n")[0])
    ap.add_argument("--config", default=None, help="YAML config (default config/console.yaml)")
    ap.add_argument("--host", default=None)
    ap.add_argument("--port", type=int, default=None)
    ap.add_argument("--fc-source", default=None, help="serial device or udp:<port> (overrides fc.source)")
    ap.add_argument("--no-camera", action="store_true", help="no camera preview (no ROS 2 needed)")
    ap.add_argument("--commands", action="store_true",
                    help="arm/disarm through fc-command (commands.enabled; ADR 0002, set by fc_router's install_service.sh --commands)")
    args = ap.parse_args(argv)

    over: dict = {}
    if args.fc_source:
        over["fc"] = {"source": args.fc_source}
    if args.commands:
        over["commands"] = {"enabled": True}
    cfg = config.load(args.config, over)
    host = args.host or cfg["server"]["host"]
    port = args.port or int(cfg["server"]["port"])

    import uvicorn

    from .app import Console, create_app

    sockets = systemd_sockets()
    console = Console(cfg, with_camera=not args.no_camera)
    app = create_app(console)
    ucfg = uvicorn.Config(app, host=host, port=port, log_level="warning", ws_ping_interval=None,
                          server_header=False)
    uvicorn.Server(ucfg).run(sockets=sockets or None)
    return 0


def systemd_sockets() -> list:
    """Sockets passed by systemd socket activation (LISTEN_FDS from fd 3), removed from the
    environment so the console's children do not see them."""
    n = int(os.environ.get("LISTEN_FDS", "0")) if os.environ.get("LISTEN_PID") == str(os.getpid()) else 0
    for k in ("LISTEN_PID", "LISTEN_FDS", "LISTEN_FDNAMES"):
        os.environ.pop(k, None)
    out = []
    for fd in range(3, 3 + n):
        os.set_inheritable(fd, False)
        out.append(socket.socket(fileno=fd))           # family and type read from the descriptor
    return out
