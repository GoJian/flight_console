# CLAUDE.md

- Operations layer of the AeroMosaix flight autonomy stack: the drone-side web console.
  Conventions: `../docs/CONVENTIONS.md`. Design: `docs/decisions/0001-console-architecture.md`.
- Environment: `scripts/setup.sh` (uv .venv, Python 3.12, isolated from ROS 2's Python paths).
  `ros/preview_bridge.py` runs on ROS 2's system Python; never import rclpy into the venv.
- **Nothing here sends MAVLink to the flight controller.** TELEM2 (or the router's console
  endpoint) is read only; the fan-out only sends to local/configured UDP listeners. Arm/disarm
  (ADR 0002, stage C1) is a request over a Unix socket to fc_router's fc-command, which owns the
  allow-list and the sending; it is off unless `commands.enabled` (set by fc_router's
  `install_service.sh --commands`, the bench gate). Mission upload (ADR 0003, C2) goes the same way:
  fc-command checks the items, uploads and reads back. Hold/Return/Land (ADR 0004, C3) likewise.
  Start / Continue mission (ADR 0005, C4): only the mission shown "on PX4 ✓", with the operator's
  pilot-ready tick and a 3 s hold; fc-command reads PX4's mission back and arms + starts it once.
  Never widen the console's ops beyond `OPS`.
  Guard enforcement needs a decision record, SITL tests and sign-off before any code exists.
- Run the other components as processes through their own CLIs and venvs; do not import them.
  Do not add files to session folders (their formats are flight_recorder's contract); console
  state goes in `~/Flight_Data/console/`.
- The live map panel only reads live-map.service's files in `/run/live-map/` (live_map ADR 0002);
  the console starts no mapping and imports no ROS for it. Its controls: Reset map (`systemctl
  restart live-map.service`) and Pause / Resume (stop / start, owner-approved 2026-12-15), refused
  while recording or armed, allowed by a polkit rule naming only that unit and those three verbs
  (install_service.sh). Never widen that rule further (no enable/disable, no other unit). While the live map runs it holds the
  camera: never start the preview camera then.
- Restart / Power off the drone computer (header, owner request 2026-12-31): `systemctl reboot|poweroff`,
  refused while recording or armed, allowed by a polkit rule naming only logind's reboot and power-off
  actions (install_service.sh). Never widen it (no inhibitor override, no other action).
- Landing monitor (landing.py, owner request 2027-01-01): downward rangefinder + optical flow watch the
  approach (descent rate, drift, texture, surface, lost sensors) and summarise each touchdown.
  Advisory only: events and the height card; acting on it (hold, abort) is a command path and needs a
  decision record, SITL tests and sign-off first. Profiles indoor (default) / outdoor; "auto" follows
  the live map's lidar (state.json "environment").
- The browser must never be needed for the drone to keep working: recording, guarding and AeroSLAM
  jobs are owned by the server. Keep the page small, no CDN, and telemetry ahead of video.
- Tests: `.venv/bin/python -m pytest -m "not hardware"`; `-m sitl -s` (test_sitl_arm, test_sitl_upload, test_sitl_modes, test_sitl_start, test_sitl_browser_modes: Hold/Return/Land pressed in headless Chromium) runs the
  console against the server's PX4 SITL through `fc-router sitl-stack` (starts and stops the
  shared simulator session).
