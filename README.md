# flight_console

The drone-side web console of the AeroMosaix flight autonomy stack: one page, served by the drone
computer, to operate and monitor the whole stack from a laptop or phone on the local network or
Tailscale. Same look as sim.aeromosaix.cloud and slam.aeromosaix.cloud.

| | |
|---|---|
| **Layer** | operations (runs and watches layers 1–3; replaces their terminals) |
| **Runs on** | the drone computer (holybro-nx, JetPack 7.2), uv `.venv`, Python 3.12 |
| **Design** | [ADR 0001](docs/decisions/0001-console-architecture.md): what is on the page and why, the link levels, the safety limits |
| **Status** | 0.1, tested on the bench (2026-12-14): real PX4 on TELEM2, RealSense D415, fake PX4 for arming |

## What it does

- **Flight controller:** reads PX4's MAVLink from TELEM2 **read-only** (the port is opened
  `O_RDONLY`) and passes an unchanged copy to flight_recorder and vsa_guard over local UDP. Shows
  mode, arming, altitude, speeds, attitude, battery, GPS, range sensor, EKF health, heartbeat
  age, packet loss and PX4's own messages.
- **Recorder** (flight_recorder), in the Camera & sensors block: **Record** (camera + MAVLink,
  camera only or MAVLink only), **Stop**, each recorder's state (hover for its log), session, size,
  disk time left; optionally on arming, stopped a set time after disarming. Each recording gets its
  own session folder.
- **Guard** (vsa_guard): the rules, live: evaluated, violated now, count, and what each checks.
  Advisory only. **Edit rules** sets them from the page (metric, limit, value, tier, description):
  vsa_guard checks the new file (`vsa-guard rules --json`) before the guard restarts on it; refused
  while PX4 is armed, and when another page changed them first. The rules in use are
  `~/Flight_Data/console/guard/rules.yaml` (first copied from vsa_guard's reviewed
  `config/rules.yaml`, which stays as it is); every earlier version is in `history/`, and
  `changes.jsonl` says who changed what, when and why. Each guard start logs the rules version.
- **Telemetry** and **Mission Progress:** the mission simulator's panels (mode, motors, altitude,
  speeds, heading, throttle, artificial horizon, battery, GPS) with PX4's real values, plus what a
  real flight needs: estimator (EKF), heartbeat age, FC link loss, flight number and landed state,
  and a plot of altitude and ground speed over the last 10 minutes. Progress is
  the simulator's `mission-progress.js` ported to `progress.py`: which waypoint PX4 flies to
  (MISSION_CURRENT mapped through the next flight's `.plan` items), distance and time to it and to
  the end, % done, flight time, distance flown; it warns when PX4 holds a mission of another size.
- **Camera & sensors:** the middle column's full width, split in two.
  - **Left half: the camera** (and **Full screen**): colour, depth or infrared from the ROS 2 topics
    of the live map or the recorder, or the **Preview** camera when neither runs (preview only,
    nothing saved). Under it: the depth camera, stream rates, IMU, GPS and range finder.
  - **Right half: the live map** (live_map ADR 0002): a small WebGL 3D view of the drone's map
    (`static/livemap.js`, no library). It shows points coloured by height, the drone, the path flown,
    home and landing spots. Drag, zoom, a Top view and full screen. Under it: tracking, nearest
    obstacle, height above the surface, landing spots and the map on disk.
  - The console only reads `/run/live-map/` (`state.json`, `map.json`, `view.bin`). It shows
    "Live map not running" when live-map.service is off.
- **Map:** the mission simulator's map and planner (Leaflet 1.9.4, vendored in `static/vendor`;
  satellite or street tiles from Esri / OpenStreetMap when the browser has internet, else a note and
  everything but the tiles). Click to add a waypoint, drag to move, click the route to insert,
  right-click or × to delete, height and hold per waypoint; WP1 (H) is take-off and landing.
  ◎ shows and follows the drone (GPS). The how-to is the map's tooltip.
  **Simulate & use next** saves the plan as a mission record, makes it the next flight and flies it
  in the simulator. Drawn on it: the drone (heading arrow), its track since arming, the next
  flight's simulated track. Unsaved edits survive a page reload (kept in that browser).
- **Sessions:** the latest few (more on request), each with AeroSLAM, map upload, flight report and
  **Delete** (asks first; refused while it is recorded or processed; removes its flight report and
  updates flight_recorder's index).
- **AeroSLAM:** processes finished sessions on the drone (and uploads them to the map service),
  with progress and a link to the 3D viewer.
- **Missions:** choose how many waypoints, how far, how high and how fast (more: take-off point,
  route, height variation, waiting, seed) and **Generate onto the map**: a random mission around the
  take-off point, to edit on the map before **Simulate & use next** flies it on sim.aeromosaix.cloud
  and makes it the next flight (`.plan` for QGroundControl). Every mission is kept as a
  record (settings and seed, simulated result, flights that used it). After the flight a report of
  real against simulated, and a re-fly in the simulator. Simulator runs and `.plan` files can still
  be imported. Take-off point: the drone's GPS (3D fix), the last one used, `missions.home` in the
  config, or typed in.
- **Drone computer:** CPU, GPU, memory, temperatures, input power, power mode, disk minutes left,
  Wi-Fi signal, Tailscale.

When the link gets worse the console sends less: video first, then the rate of telemetry, down to
essential telemetry once a second (ADR 0001 §4). Nothing on the drone depends on the page: when
the link drops, recording and guarding continue, and the page catches up when it reconnects.

**Never sends to the flight controller.** Arming, uploading the staged mission to PX4 and letting the
guard take control are not in the console; each needs a decision record, SITL tests and sign-off.
Arming is proposed in [ADR 0002](docs/decisions/0002-arming-from-the-console.md) (two-step
confirmation, server-side checks, one controller at a time), awaiting sign-off.

## Use

```bash
scripts/setup.sh                       # .venv (uv)
scripts/install_service.sh             # always on: http://holybro-nx/ (port 80), starts at boot, restarts itself
journalctl -u flight-console -f        # its log
sudo systemctl stop flight-console     # before running it by hand: .venv/bin/flight-console (port 8080)
```

Open it as `http://holybro-nx/`, `http://<LAN IP>/`, `http://100.98.249.103/` or
`http://holybro-nx.taila793ac.ts.net/` (Tailscale). systemd holds port 80 and hands the socket over,
so the console runs as the user with no added privilege.

**Browser security.** The page has no login: it answers loopback, private LANs and Tailscale only
(`server.allow_networks`). Because a browser on those networks also visits other sites, the server
refuses what those sites could try: unknown host names (DNS rebinding; add names in
`server.allowed_hosts`), cross-site commands and WebSockets (Origin check), and it sends a strict
Content-Security-Policy (no inline or third-party script on the console page), `nosniff`, no framing
and no referrer. Text from PX4, the simulator and file names is escaped before it reaches the page.
Plain HTTP shows "Not secure" in the address bar; for a padlock, enable HTTPS certificates for the
tailnet (Tailscale admin → DNS → HTTPS) and run `sudo tailscale serve --bg --https=443 http://127.0.0.1:80`:
`https://holybro-nx.taila793ac.ts.net/`. The AeroSLAM 3D viewer loads three.js from jsdelivr, so it
needs internet on the viewing device.

**Several browsers at once** see the same drone; each gets its own link level and video stream
(6 at once measured: 8.5 telemetry updates/s and 8 fps each). Commands have no owner: any open page
can stop a recording, and the event log names the address that did it.
Configuration: [`config/console.yaml`](config/console.yaml). It expects the sibling components in
`~/Flight_Autonomy` with their environments: `flight_recorder/.venv`, `vsa_guard/.venv`,
`aeroslam/.venv` (AeroSLAM: `uv venv --python 3.12 .venv && uv pip install -e '.[viz]'`), and ROS 2
Jazzy with the `~/ros2_ws` overlay for the camera.

- **Simulator runs:** put an API key of sim.aeromosaix.cloud in `~/.config/aeromosaix/sim_api_key`
  (one line, `chmod 600`).
- **Bench and SITL:** `flight-console --fc-source udp:14600` reads MAVLink from a UDP port
  instead of TELEM2 (PX4 SITL, a replay).
- **Only one reader of TELEM2:** while the console runs, start recordings from the console (or
  run `flight-recorder mavlink --mavlink udpin:127.0.0.1:14560` by hand), not on `/dev/ttyTHS1`.

## Design

| file | role |
|---|---|
| `src/flight_console/fc_link.py` | TELEM2 read-only, MAVLink parse, UDP fan-out |
| `vehicle.py` | live vehicle state, rates, loss, track since arming, 1 Hz history |
| `recorder_ctl.py` | flight_recorder camera / MAVLink processes, auto-record on arming |
| `guard.py` | `vsa-guard monitor --jsonl`, restarted at each arming |
| `camera.py`, `ros/preview_bridge.py` | preview camera and the ROS 2 → JPEG bridge (system Python) |
| `live_map.py`, `static/livemap.js` | the live map's files → status, `/api/live_map/view`; the page's 3D view |
| `slam.py`, `sessions.py` | AeroSLAM jobs on sessions; session list |
| `missions.py` | simulator API, staged missions, `.plan` export, flight reports, re-fly |
| `system.py` | drone computer health |
| `link.py`, `app.py` | per-browser link levels; HTTP API and WebSocket |
| `static/` | the page (vanilla JS, no CDN; style from slam.aeromosaix.cloud) |

Console state lives in `~/Flight_Data/console/` (events, missions, reports, AeroSLAM jobs); it adds
no files to session folders.

## Measured (holybro-nx, 2026-12-14)

| | |
|---|---|
| TELEM2 through the console into the recorder | 348 messages/s, HIGHRES_IMU 50 Hz (as read directly); AeroSLAM recording check all OK, depth 29.8 Hz |
| per browser, by link level | full 142 kB/s (telemetry 10 Hz, video 9 fps) · reduced 14 kB/s · telemetry 3.5 kB/s · critical 0.5 kB/s |
| through a degrading link (proxy: 300 ms / 30 kB/s, then 1.2 s / 4 kB/s, then good) | down to reduced → telemetry → critical within seconds, telemetry kept flowing; back to full in 11 s |
| six browsers at once (2 colour, 2 depth, 1 IR, 1 no video) | each 8.5 telemetry/s, 8 fps; 0.66 MB/s in all; console 29 % + camera bridge 38 % of one core; FC loss 0 % |
| auto-record on arming | MAVLink recording 1 s after arming; camera 7–13 s (preview hand-over + camera start) |
| AeroSLAM on a 20 s session on the drone | 2 min 15 s, 100 % tracked, 123 ms/frame |

## Status and next steps

- The camera starts several seconds after arming (one program owns the RealSense; the recorder's
  launch takes ~7 s). Start the recording before arming when the take-off matters; a recorder that
  keeps the camera open and only pauses/resumes would remove the gap (flight_recorder change).
- AeroSLAM runs after the flight; a live AeroSLAM view needs a ROS 2 node (ADR 0001 §6).
- **Arm/disarm from the console (ADR 0002, stage C1): built, SITL tests pass, off on the vehicle.**
  One page at a time takes control ("Take control"; released after 10 s without the page). Arm…
  or Disarm… shows the checks (fc-command, router, PX4 link, on the ground, RC, battery, mode),
  then a hold of 2 s (arm) or 1 s (disarm) sends it through fc_router's fc-command, which re-checks
  and sends it once; PX4's answer is shown. The console itself sends no MAVLink. It is enabled with
  fc_router's `scripts/install_service.sh --commands` at the bench test (props off, RC on), not before.
- **Mission upload to PX4 (ADR 0003, stage C2): built, SITL tests pass, off on the vehicle.**
  "Upload to PX4 …" by the next flight's mission: the same control, checks and hold (1 s); fc-command
  checks the items (take-off, waypoints, speed, land/return; 2–120 m; within 1.5 km), uploads only
  while disarmed on the ground and reads the mission back. The list then marks it "on PX4 ✓".
  Starting the mission stays with the pilot or QGroundControl.
- **Hold / Return / Land (ADR 0004, stage C3): built, SITL tests pass, off on the vehicle.** In the
  top bar while the drone is armed, for the page with control: checks, a 0.5 s hold, then PX4 Hold,
  Return or Land through fc-command. RC is not required; the pilot's mode switch still wins.
- Not yet: login (the page trusts the LAN and Tailscale; control is per page, not per person) and
  guard enforcement (its own decision record and sign-off).
