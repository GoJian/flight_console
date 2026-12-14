# 0001: A drone-side web console for operating and monitoring the stack

Status: accepted, 2026-12-14. Scope: flight_console 0.1.

## Context

Operating the drone means running flight_recorder, vsa_guard and AeroSLAM by hand over SSH, each
in its own terminal, with no common view of the flight controller, the camera, the guard and the
disk. The operator stands in a field or a hangar on Wi-Fi (or Tailscale) that can drop while
the drone flies. The simulator (sim.aeromosaix.cloud) and the map service (slam.aeromosaix.cloud)
already have browser interfaces in one visual family.

Constraints:
- **Nothing sends MAVLink to the flight controller** without a decision record and sign-off
  (workspace CLAUDE.md, CONVENTIONS.md "Safety"). This console is listen-only towards PX4.
- Components keep their own repositories and environments; the console runs them, it does not
  import them (flight_recorder and vsa_guard have their own venvs; ROS 2 code runs on the system
  Python).
- Session formats are contracts (flight_recorder README); the console adds no files to sessions.

## Decision

### 1. One server on the drone; the browser is only a window

`flight-console` (FastAPI + uvicorn, port 8080, systemd user service) runs on the drone and owns
everything that has to keep working when nobody is watching: the flight-controller link, the
recorders, the guard, AeroSLAM jobs. The browser holds no state that matters. Losing the
browser, the Wi-Fi or the operator's laptop changes nothing on the drone: recording and guarding
continue, and a reconnecting browser catches up (section 4).

Access: bound to all interfaces, but answers only loopback, private LAN ranges and Tailscale
(100.64.0.0/10, fd7a:115c:a1e0::/48); anything else gets 403. No login yet (same owner decision
as the map service); control actions are idempotent and logged with the caller's address.

### 2. The console owns TELEM2, read-only, and fans out copies

Only one program can read a serial port. The console opens `/dev/ttyTHS1` **O_RDONLY** (it has
no file descriptor it could write to the flight controller with), parses MAVLink, keeps the live
vehicle state, and sends each packet unchanged to local UDP ports:
- 14560: flight_recorder's MAVLink recorder (`--mavlink udpin:127.0.0.1:14560`), so recordings
  are byte-identical to reading the port directly; the host timestamp is taken < 1 ms later;
- 14551: vsa_guard's monitor (its default input);
- optional extra targets (a ground station that listens).

So telemetry is visible whether or not anything records, the recorder and guard start and stop
independently, and there is exactly one reader of the port. If the console stops, the recorder
receives nothing: the systemd unit restarts the console, and `flight-recorder` can still be run
by hand on the serial port as before.

### 3. What the interface shows, and why

Ordered by what the operator needs when the link is worst (this is also the bandwidth priority):

| priority | panel | content | why |
|---|---|---|---|
| 1 | top bar | PX4 mode, armed, battery, link quality, recording, guard state | the five facts that decide "is it safe, is it working" at a glance |
| 1 | flight | altitude, speeds, heading, attitude, GPS/sats, range sensor, EKF health, heartbeat age, packet loss, PX4 messages (STATUSTEXT) | flight state; PX4's own warnings first |
| 1 | guard (vsa_guard) | every rule, live: evaluated or not, violated now, count; violations as events | the safeguard layer; today advisory, later able to act (section 6) |
| 1 | recorder | camera and MAVLink recorders started and stopped independently, auto-record on arm, session size, rates, disk minutes left | data capture is the reason for most flights |
| 2 | map | local position track since arming, the planned mission, the simulator's track for it, home | spatial picture; works without internet (no map tiles needed) |
| 2 | system | CPU, GPU, memory, temperatures, input power, power mode, disk, Wi-Fi signal, Tailscale | the Orin under load is a failure source (thermal, disk) |
| 3 | camera | colour, depth (colourised) or infrared preview from the recorder's own ROS 2 topics | situational awareness; the first thing dropped when bandwidth is short |
| 3 | AeroSLAM | edge processing of finished sessions on the drone, upload to slam.aeromosaix.cloud, results and viewer | the map product |
| 3 | missions | simulator runs (sim.aeromosaix.cloud API) → staged mission → .plan; after the flight, real vs simulated comparison and a re-fly in the simulator | the sim-to-real loop |
| 3 | sessions and events | recent sessions, the event log of all components | after-action review |

### 4. Degrading with the link

Each browser has one WebSocket. The server measures each client (ping round trip every second,
and whether the last camera frame has been acknowledged) and picks a level:

| level | when | telemetry | camera | other |
|---|---|---|---|---|
| full | RTT < 250 ms, frames acknowledged | 10 Hz | up to 10 fps, 640 px | everything |
| reduced | RTT < 600 ms | 4 Hz | ≤ 2 fps, 320 px | |
| telemetry | RTT < 2 s or frames stalling | 2 Hz | off | track every 2 s |
| critical | worse | 1 Hz, essential fields only | off | |

Going down is immediate; going up needs 5 s of good link. Camera frames are stop-and-wait (the
next is sent only after the browser acknowledges the previous), so video can never queue up in
front of telemetry. The operator can also pin a level (e.g. "telemetry" on a metered link).
After a reconnect the browser receives a snapshot: current state, the flight's track, the last
10 minutes of 1 Hz history, and the events it missed (by sequence number). The page shows how old
its data is and says plainly when the link is down and that the drone carries on.

### 5. Sim-to-real and back

- **Sim → real:** the console lists finished simulator runs (`/api/v1/runs`, API key in
  `~/.config/aeromosaix/sim_api_key`), and stages one as the next real mission: the run's
  normalised waypoints, speeds, headings, and its simulated track and summary. The staged mission
  is exported as a QGroundControl `.plan`. **Uploading it to PX4 is not in the console** (it is
  a MAVLink send): a person uploads the `.plan` with QGroundControl, until a decision record
  allows the console to do it.
- **Real → sim:** after the flight the console reads the session's MAVLink log, computes the same
  summary the simulator reports (flight time, distance, peaks, battery, waypoints reached), and
  compares it leg by leg with the staged mission's simulation. It can submit the same mission to
  the simulator again (a re-fly with the current simulator), so each real flight leaves a
  sim-vs-real report in `~/Flight_Data/console/reports/`, the input for tuning the simulator.

### 6. Real time, and what is not real time yet

flight_recorder, vsa_guard and the console's telemetry run live and in parallel. AeroSLAM is not
real-time on the Orin at full resolution (aeroslam README, "Status and limits"); in this version
it processes each session on the drone after it ends, and its results appear in the console. A
live AeroSLAM view needs a ROS 2 node (aeroslam architecture §5; slam_ros `x650_geometry`), which
is a separate decision. The AeroSLAM panel is laid out for it.

vsa_guard is advisory. The console shows, per rule, what it detects. Enforcement (vsa_guard
taking control) will come through a separate, explicitly enabled path with its own decision
record, SITL tests and sign-off; the console's guard panel already shows the enforcement state
("advisory: no commands are sent").

## Consequences

- One place to operate the drone, usable from a phone over Tailscale; the drone keeps working
  when the link drops.
- The console becomes the reader of TELEM2: the recorder records from its UDP copy. A console
  failure stops MAVLink recording until systemd restarts it (seconds).
- The camera preview subscribes to the recorder's topics (measured 2026-12-14: recording stayed
  at 29.3–29.5 Hz on all four streams with a second subscriber receiving colour and depth).
- Sending anything to PX4 (missions, guard enforcement) remains a separate decision.
