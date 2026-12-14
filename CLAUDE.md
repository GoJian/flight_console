# CLAUDE.md

- Operations layer of the AeroMosaix flight autonomy stack: the drone-side web console.
  Conventions: `../docs/CONVENTIONS.md`. Design: `docs/decisions/0001-console-architecture.md`.
- Environment: `scripts/setup.sh` (uv .venv, Python 3.12, isolated from ROS 2's Python paths).
  `ros/preview_bridge.py` runs on ROS 2's system Python; never import rclpy into the venv.
- **Nothing here sends MAVLink to the flight controller.** TELEM2 is opened O_RDONLY; the fan-out
  only sends to local/configured UDP listeners. Mission upload and guard enforcement need a
  decision record, SITL tests (mission_simulator) and sign-off before any code exists.
- Run the other components as processes through their own CLIs and venvs; do not import them.
  Do not add files to session folders (their formats are flight_recorder's contract); console
  state goes in `~/Flight_Data/console/`.
- The browser must never be needed for the drone to keep working: recording, guarding and AeroSLAM
  jobs are owned by the server. Keep the page small, no CDN, and telemetry ahead of video.
- Tests: `.venv/bin/python -m pytest -m "not hardware"`.
