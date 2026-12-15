# 0003: Uploading the next flight's mission to PX4 from the console

Status: **implemented, SITL tests pass; not signed off**, 2026-12-14. Stage C2 of the workspace
record `docs/decisions/0001-command-path-and-onboard-autonomy.md` ("mission upload from the map, with
a read-back compare against the plan"; design and stages approved there). Builds on ADR 0002 (C1):
same control, checks, token and hold, same command service. Off on the vehicle until the owner's
sign-off (`fc_router/scripts/install_service.sh --missions`). Owner of the decision: the
flight-operations lead.

## Context

Missions are planned on the console's map, or generated, and simulated with mission_simulator. Today
the operator downloads a `.plan` and uploads it with QGroundControl. Two copies of the mission then
exist, and nothing proves PX4 holds the one that was simulated and checked; the console's mission
progress already warns when PX4 holds a mission of a different size.

A mission does not move the drone by itself: PX4 flies it only in Mission mode after arming. But it
is what the drone does when it flies: a wrong altitude, a waypoint far away or an unexpected
command item would be flown as written.

## Decision

1. **fc-command uploads, and decides what may be uploaded.** A new operation `upload_mission`,
   enabled separately (`fc-command --missions`). The console sends the items; fc-command checks
   them again, independently of the console:
   - items allowed: `NAV_TAKEOFF` (first, once), `NAV_WAYPOINT`, `DO_CHANGE_SPEED` (ground speed),
     `NAV_LAND` or `NAV_RETURN_TO_LAUNCH` (last). Nothing else: no DO_JUMP, servo, camera, loiter
     forever, or anything that changes parameters, geofence or rally points;
   - positions: altitude relative to home, 2 to 120 m (land excepted); at most 1500 m from where the
     drone is; hold 0 to 600 s; acceptance radius 0 to 50 m; speed up to 15 m/s; at most 200 items;
   - only while PX4 reports the vehicle **disarmed and on the ground**, with a fresh heartbeat and a
     global position, 2 s after any other command.
   A mission that fails any check is refused whole, before any message is sent.
2. **The MAVLink mission protocol, mission type only, then read back.** MISSION_COUNT, the items PX4
   asks for (MISSION_ITEM_INT), PX4's MISSION_ACK; then MISSION_REQUEST_LIST and every item read
   back and compared with what was sent. Only a matching read-back is reported as uploaded. The
   protocol's own retransmissions are used (the count resent if PX4 asks for nothing); no item is
   sent unasked. An upload that does not finish leaves PX4 with its previous mission.
3. **The router passes only the mission messages needed.** The `command` endpoint, rendered with
   `--missions`, also accepts MISSION_REQUEST_LIST, MISSION_COUNT, MISSION_ACK, MISSION_REQUEST_INT
   and MISSION_ITEM_INT from 1/191 (not MISSION_CLEAR_ALL, SET_CURRENT or the float MISSION_ITEM).
   `fc-router check` refuses any other message id on that endpoint.
4. **In the console: the staged mission only, as for arming.** "Upload to PX4 …" by the next
   flight's mission. Checks: control, console commands, fc-command (missions enabled), router, PX4
   link, on the ground, disarmed, a staged mission, simulated (a warning if not), and fc-command's
   own check of the items (dry run, nothing sent). A 1 s hold, a one-time token bound to the page,
   the drone's state **and the mission's id and content**: a mission edited after the checks is
   not sent. The result shows the item count and the read-back; the mission list marks the mission
   "on PX4 ✓".
5. **Never starts a flight.** Starting the mission (Mission mode, arm, MISSION_START) stays with the
   pilot and QGroundControl until stage C4. The RC kill switch and mode switch stay in charge.
6. **Everything logged.** fc-command's JSONL log has every request with who sent it, the items,
   their hash, PX4's answer and the read-back; the console's events have each step.

## Alternatives

- **Keep uploading with QGroundControl** (still possible, and the fallback). The console cannot then
  prove that PX4 flies the simulated mission.
- **The console builds and sends the mission itself.** Rejected: the console must not send MAVLink;
  the checks belong to the one component that sends, so a bug in the page or the console cannot
  widen what reaches PX4.
- **Upload in the air** (PX4 allows it). Rejected for C2: changing what the drone is flying belongs
  to the autonomy stages (A), with their own record.

## Consequences

- PX4's mission can be replaced from the console while the drone is on the ground. If QGroundControl
  is connected, it sees the change (PX4 announces it) and reloads.
- The limits are constants in `fc_command/mission.py`, reviewed with this record; changing them is
  a change to this record.

## Tests (SITL, 2026-12-14, PX4 SITL 1.18.0 on the server)

- fc_router `tests/test_mission.py` (30, no SITL): every check, the protocol against a fake PX4
  (count lost and resent, PX4 stops asking, PX4 rejects, read-back differs), refusals send nothing.
- fc_router `tests/test_sitl_mission.py` (3): upload accepted in 0.4 s and read back the same; PX4's
  copy read independently through QGC's endpoint is the same; a mission with a servo item and a
  400 m altitude is refused and PX4 keeps the previous one; the mission is flown (armed and started
  from QGC's endpoint) and passes every waypoint within 1.1 m, lands and disarms; an upload during
  the flight is refused ("upload only while disarmed").
- flight_console `tests/test_commands.py` (upload cases) and `tests/test_sitl_upload.py` (3): from
  the map through the console API: uploaded and read back, PX4's copy the same; a mission edited
  between the checks and the hold is not sent; a mission 3 km away is blocked by fc-command's check
  and shown on the page.

## Sign-off

- [x] SITL tests pass (above), 2026-12-14
- [ ] On the vehicle (with C1's bench session): upload from the console, QGC shows the same mission
- [ ] Approved by, date:
