"""`flight-console`: run the console server on the drone.

    flight-console                         # config/console.yaml, http://<drone>:8080
    flight-console --config my.yaml --port 8081
    flight-console --fc-source udp:14600   # read MAVLink from a UDP port (PX4 SITL, a replay)
"""
from __future__ import annotations

import argparse

from . import config


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="flight-console", description=__doc__.split("\n\n")[0])
    ap.add_argument("--config", default=None, help="YAML config (default config/console.yaml)")
    ap.add_argument("--host", default=None)
    ap.add_argument("--port", type=int, default=None)
    ap.add_argument("--fc-source", default=None, help="serial device or udp:<port> (overrides fc.source)")
    ap.add_argument("--no-camera", action="store_true", help="no camera preview (no ROS 2 needed)")
    args = ap.parse_args(argv)

    over: dict = {}
    if args.fc_source:
        over["fc"] = {"source": args.fc_source}
    cfg = config.load(args.config, over)
    host = args.host or cfg["server"]["host"]
    port = args.port or int(cfg["server"]["port"])

    import uvicorn

    from .app import Console, create_app

    console = Console(cfg, with_camera=not args.no_camera)
    app = create_app(console)
    uvicorn.run(app, host=host, port=port, log_level="warning", ws_ping_interval=None)
    return 0
