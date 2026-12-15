# 0002: Arming (and disarming) PX4 from the console

Status: **implemented, SITL tests pass; bench test and sign-off pending**, 2026-12-14. Now stage C1 of the workspace record
`docs/decisions/0001-command-path-and-onboard-autonomy.md` (the router, command service and autonomy
around it); the details below still apply to arming. Implemented in fc_router (`src/fc_command`, the
router's `command` endpoint) and here (`commands.py`, the Arm panel); off on the vehicle until the
bench test (`fc_router/scripts/install_service.sh --commands`). Without it the page shows "Console
arming is off". Owner of the decision: the flight-operations lead.

## Context

Operators asked for an Arm button on the console, behind a confirmation. Today the console only
listens: it opens TELEM2 read-only, and the workspace rule is that nothing in the stack sends MAVLink
to the flight controller without a decision record and sign-off. Arming would be the stack's first
command to PX4. It is the command that lets the motors spin. It would be sent over Wi-Fi that can
drop or lag, from a page that several people can have open at once (ADR 0001).

PX4 already protects arming: preflight checks, a safety switch if one is fitted, an RC kill switch,
and auto-disarm if the vehicle does not take off. The RC transmitter and QGroundControl can arm
today.

## Proposal

1. **A write path to PX4, kept separate from the read path.** TELEM2 stays read-only for the
   recorder and the guard. Commands go through one small sender with its own MAVLink identity
   (system 255 is QGC's; use e.g. 190 so the log shows who sent each command). It sends only an
   allow-list: `MAV_CMD_COMPONENT_ARM_DISARM` with param2 = 0, never the forced 21196. The sender
   opens the port for writing only when it is enabled in the config (`fc.commands: false` by default).
2. **Two steps, the second one unambiguous.**
   - Step 1: **Arm …** opens a panel listing the checks: mode, battery, GPS and EKF, guard status,
     RC present, link level, and the time since the last heartbeat.
   - Step 2: the operator **holds** a button for 2 s (or types `ARM`).
   - The server then issues a one-time token. The token is valid for 10 s, bound to that browser
     and to the state the operator saw.
3. **The server checks again, then sends once.** The server repeats every check at send time and
   refuses if the link is not at the full level, if another page holds control, or if anything
   changed. It sends the command once with no automatic retry, then shows PX4's `COMMAND_ACK`
   (accepted, denied and why) and the armed state from the heartbeat.
4. **One controller at a time.** A page takes control explicitly, and every other page is
   view-only until control is released or the controlling page has been silent for 10 s. Every
   command is an event with the page's address.
5. **Disarm.** It is offered only on the ground (`landed` from EXTENDED_SYS_STATE), never forced.
   It is not an emergency stop: the RC kill switch stays the emergency stop.
6. **Tests before flight.**
   - PX4 SITL through mission_simulator: arm accepted and denied, a lost link between the steps,
     two pages at once, a token replayed or late.
   - Then a bench test on the real vehicle with the propellers off.
   - Then sign-off recorded here.

## Alternatives

- **Keep arming on RC/QGC only** (the current state). This is the simplest option. The console then
  shows readiness and checks but never commands.
- **A confirm() dialog only.** Rejected: one click on the wrong dialog arms the drone, and the
  server would act on a stale view.

## Consequences

- The stack gains a write path to PX4. The same path, with its allow-list, is where the guard's
  future enforcement and mission upload would go, each with its own record.
- More to test and to keep safe (identity, tokens, control ownership). The RC transmitter stays
  the authority in flight.

## Sign-off

- [x] SITL tests pass, 2026-12-14 (PX4 SITL 1.18.0 on the server, through the router's command
  endpoint):
  - fc_router `tests/test_sitl_command.py` (7): arm accepted then disarm, one command and one
    COMMAND_ACK each; PX4 denies arm in AUTO.LAND (TEMPORARILY_REJECTED) and nothing is retried;
    RC required and none received: refused, nothing sent; link frozen: refused (heartbeat 3.2 s
    old); the router drops mission, parameter and other-identity messages on the command endpoint
    (the same request from 1/191 is answered, so the drop is the filter's doing).
  - flight_console `tests/test_sitl_arm.py` (6), the real console API and telemetry against
    `fc-router sitl-stack`: disarm, arm, disarm with the hold; a second page is view-only; a
    replayed token ("no such token") and a late one (11 s > 10 s) send nothing; link lost between
    prepare and send is refused; PX4's denial reaches the page ("arm not done: …REJECTED").
- [ ] Bench test, props off:
- [ ] Approved by, date:
