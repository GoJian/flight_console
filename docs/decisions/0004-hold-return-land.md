# 0004: Hold, Return and Land from the console

Status: **implemented, SITL tests pass; not signed off**, 2026-12-14. Stage C3 of the workspace
record `docs/decisions/0001-command-path-and-onboard-autonomy.md` ("hold / return / land buttons:
`MAV_CMD_DO_SET_MODE` to Hold, RTL and Land"; design and stages approved there). Builds on ADR 0002
(C1): same control, checks, token, command service. Off on the vehicle until the owner's sign-off
(`fc_router/scripts/install_service.sh --commands missions modes`, or `--all`). Owner of the
decision: the flight-operations lead.

## Context

In flight, the console can only watch. If the operator sees a problem (a guard violation, a drone
drifting off the plan, the battery falling faster than planned) they need RC or QGroundControl to
stop it. With RC lost, PX4's own failsafe acts, but the operator has no way to choose between
stopping, returning or landing now.

## Decision

1. **Three commands, each one fixed PX4 mode.** fc-command (`--modes`) sends
   `MAV_CMD_DO_SET_MODE` with `MAV_MODE_FLAG_CUSTOM_MODE_ENABLED` and:
   - **Hold**: AUTO.LOITER (main 4, sub 3): stop and hover where it is;
   - **Return**: AUTO.RTL (4, 5): PX4's return (climb to its return altitude, fly home, land);
   - **Land**: AUTO.LAND (4, 6): land where it is.
   No other mode: not Mission (starting or resuming a mission is C4), not Offboard, not a manual
   mode, not take-off. The router needs no change (COMMAND_LONG is already the only command message).
2. **When.** Only while PX4 reports the vehicle **armed** (in the air, or armed on the ground);
   never "already in" that mode; heartbeat under 2 s; 1 s after another command (not 2: in flight a
   second command can be needed at once). **RC is not required**: RC loss is when they matter most.
   Battery and GPS are not checked: they are reasons to press these, not to refuse them.
3. **The pilot wins.** PX4 gives the RC mode switch the last word: a pilot who flips to a manual mode
   takes over at once. fc-command sends once, never re-sends and never fights a mode change: if PX4
   accepts but does not report the mode within 3 s, it says the pilot may have switched. QGroundControl
   can change the mode back at any time too.
4. **In the console.** Hold, Return and Land in the top bar, shown when fc-command has them, usable
   by the page that has control while the drone is armed. The checks (control, commands, fc-command,
   router, PX4 link, armed, mode, RC as information), then a **0.5 s hold** (short: it may be urgent),
   the one-time token bound to the page and to armed and mode (not to the landed state, which changes
   during take-off). PX4's answer and the mode it reports are shown.
5. **Logged** like every command: who, PX4's answer, the mode before and after.

**UI change (owner, 2027-01-01):** no panel for these three. Pressing Hold, Return or Land runs the
same server checks at once; when they pass, holding the button for the same 0.5 s (it fills) sends
the command with the single-use token. Letting go early sends nothing; a failed check, or PX4's
answer, shows in the note under the row. Server side unchanged (checks, token, `hold_s`, logging).
Arm, Disarm, Upload, Start and Continue keep the panel. Tested 2027-01-01 in PX4 SITL with the real page
in headless Chromium (`tests/test_sitl_browser_modes.py`): a 0.2 s press sent nothing; full presses of
Hold, Return and Land were each accepted by PX4 (stopped; headed home; landed 13 m from where Land was
pressed, while returning).

## Alternatives

- **No confirmation at all for Hold.** Considered: Hold is the safest of the three. Kept the short
  hold for one rule across all commands, and because a mis-click on Land is not safe everywhere.
- **Emergency stop (kill) from the console.** Rejected: the kill switch stays on the RC, where it
  does not depend on Wi-Fi.

## Consequences

- An operator on the console can stop, return or land the drone in flight. Over a bad link the
  command may not arrive: the checks refuse with a stale heartbeat, and the RC stays the authority.
- Land lands where the drone is, which may not be a good place: the page says so in the button's
  title; picking a safe spot belongs to stage A.

## Tests (SITL, 2026-12-14, PX4 SITL 1.18.0 on the server)

- fc_router `tests/test_modes.py` (11, no SITL): the three modes and nothing else, refusals, RC not
  needed, the 1 s gap, the pilot switching right after (reported, not re-sent), PX4's denial.
- fc_router `tests/test_sitl_modes.py` (2): disarmed: refused, nothing sent. In a flight: Hold at 40 m
  from home stops it (drift 0.6 m in 5 s); Hold again refused ("already in"); QGC resumes the mission
  at once; Return heads home; Land on the way lands it 34 m from home, where it was, and it disarms.
- flight_console `tests/test_commands.py` (C3 cases) and `tests/test_sitl_modes.py`: the same flight
  driven through the console API (upload from the console, Hold, Return, Land), a second page
  refused, landed where Land was pressed.

## Sign-off

- [x] SITL tests pass (above), 2026-12-14
- [ ] Bench (props off, armed on the ground): Hold and Land from the console, and the RC mode switch
  takes over after each
- [ ] Approved by, date:
