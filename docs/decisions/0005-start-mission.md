# 0005: Starting the mission from the console

Status: **implemented, SITL tests pass; not signed off**, 2026-12-15 (design approved by the owner the same day). Stage C4 of the workspace record
`docs/decisions/0001-command-path-and-onboard-autonomy.md`. The owner decided on 2026-12-15 to move
C4 ahead of the autonomy stages (A0, A1), so the drone can fly a mission started from the console.
Builds on ADR 0002 (C1, arming), 0003 (C2, upload) and 0004 (C3, Hold / Return / Land): the same
control, checks, token, hold and command service. Built in fc_router (`--start`) and here. It is off on the vehicle
until it passes the gates below and the owner signs off. Owner of the decision: the
flight-operations lead.

## Context

After C1–C3 the console can arm, upload the simulated mission and read it back, and stop, return or
land a flying drone. Starting the flight still needs the pilot: Mission mode on the RC (no mode-switch
slot has it today) or QGroundControl's start slider. The owner wants to fly from the console.

Starting a mission is the stack's most consequential command. It is the one that makes the drone
leave the ground. It is sent over Wi-Fi or Tailscale, from a page several people may have open. And
it starts whatever PX4 holds, which may not be what was simulated if QGroundControl changed it.

## Decision

1. **One command: start the mission PX4 holds, from its first item.** fc-command (new flag
   `--start`) sends `MAV_CMD_MISSION_START` (300), first item 0, last item n−1. PX4 switches to
   Mission mode, and the mission's first item, `NAV_TAKEOFF` (required by C2), takes it off.
   - There is no stand-alone take-off command and no Offboard mode.
   - The command is never forced or re-sent.
2. **Arm and start are one action.** PX4 disarms after about 10 s on the ground
   (`COM_DISARM_PRFLT`), so two separate clicks would race. **Start mission …** checks everything,
   then fc-command does the steps below in order, and stops at the first failure without retrying:
   - arm (the C1 command), if not armed;
   - wait for PX4 to report armed (3 s at most);
   - send the mission start;
   - wait for PX4 to report Mission mode (3 s).

   If the start is refused or does not arrive, the drone stays armed on the ground. PX4 then
   disarms it by itself, and the page says so.
3. **What must be true, checked by fc-command at send time** (a failed check sends nothing):
   - **PX4 holds exactly the console's mission.** fc-command reads the mission back from PX4 just
     before starting. It must equal the next flight's mission, the one that was simulated and
     uploaded (C2), item for item. If QGroundControl or anyone else changed it, the start is refused.
   - **On the ground**, landed (EXTENDED_SYS_STATE), not already in Mission mode.
   - **The pilot can take over.** RC is required here: unlike C3, starting needs a pilot ready. The
     page also asks the operator to tick "the pilot is at the RC, ready to take over".
   - **Position:** a 3D GPS fix, PX4 home set, and the drone within 15 m of the take-off item's
     position, so a mission planned elsewhere is not flown from here.
   - **Battery:** at least 60 % (a constant in fc-command, reviewed with this record). The page
     also shows the simulated energy next to the battery.
   - **Link:** the full link level, PX4's heartbeat under 2 s, the page holds control, and no other
     command in the last 2 s.
   - The C2 limits still hold: 120 m above home at most, 1500 m from home at most.
4. **In the console.** **Start mission …** sits in the Mission panel, on the next-flight mission,
   once that mission shows "on PX4 ✓". The panel lists the checks and the pilot-ready tick. The
   operator then holds the button for **3 s** (longer than Arm's 2 s: this is the action that flies).
   The one-time token is bound to the page, to the mission's id and content, and to the state that
   was shown. Each step's result is shown: armed, PX4's answer, Mission mode.
5. **Continue after Hold.** In the air, after Hold (C3), **Continue mission** switches PX4 back to
   Mission mode (`MAV_CMD_DO_SET_MODE`, AUTO.MISSION) from the item it had reached. It needs:
   - armed, in the air, in Hold;
   - PX4's mission still the console's;
   - a 0.5 s hold, as for Hold.
6. **The pilot wins, always.** The RC kill switch and a manual mode on the RC override at once, as in
   every stage. fc-command never fights a mode change. If PX4 does not report Mission mode, the page
   says the pilot may have switched.
7. **Losing the console link in flight.** The mission continues: PX4 does not depend on the
   console. Hold, Return and Land come back when the link does, and the RC stays the authority.
   What PX4 does when every ground station is lost (`NAV_DLL_ACT`, now "nothing") is the pilot's
   setting (field session plan, P.5). This record recommends Return for console-started flights.
8. **Logged** like every command: who, the checks, each step's answer, the mode before and after.

## Gates (in order)

1. **SITL** (PX4 SITL through fc-router and mission_simulator), every case automated:
   - start on the ground: the drone takes off, flies every waypoint and lands;
   - refused when there is no RC, the mission differs from the console's, the drone is too far from
     the take-off point, the battery is low, the drone is in the air or already in Mission, the
     token is late or replayed, or a second page tries;
   - a start PX4 refuses leaves the drone armed on the ground, and it disarms;
   - Hold, then Continue, resumes the mission;
   - a manual mode during the mission takes over and the console does not fight it.
2. **Bench, props off:** start on the ground (motors spin up, the drone cannot lift); the page shows
   armed and Mission; the pilot's mode switch and kill switch take over. Also each refusal that can
   be staged: RC off, a mission changed in QGroundControl, an RC switch-over.
3. **Field, first flights:** a small, low mission over open ground, in the plan's F1–F3 order.
   - The pilot is at the RC, with SA set to Position (P.1).
   - The PX4 settings from the field session plan (P.1–P.6) are set first.
4. **Sign-off** recorded here and in record 0001.

## Alternatives

- **Start with QGroundControl or the RC only** (the plan before this record). This is safe and
  available now, but it is not flying from the console.
- **Separate Arm and Start buttons.** Rejected: PX4's 10 s auto-disarm makes it a race, and two
  confirmations for one intent invite clicking through.
- **`DO_SET_MODE` to Mission instead of `MISSION_START`.** Used only for Continue. A start from the
  ground must begin at item 0, which `MISSION_START` states explicitly.
- **Allow start without RC** (fully console-flown). Rejected for now. The design of record 0001 is
  that the pilot's RC can always take over, and RC-loss autonomy is stage A. Revisit after A1.

## Consequences

- The console can fly the drone from the ground to the end of the mission: arm, take off, fly,
  land. The RC remains the override and the emergency stop.
- C4 moves ahead of A0 in record 0001. The autonomy stages (A0, A1) still come later, and decide
  what the drone does on its own when RC is lost.
- Two more constants to review: the 15 m distance from the take-off point and the 60 % battery.

## Sign-off

- [x] Design approved (the owner): 2026-12-15, including the 15 m and 60 % limits.
- [x] SITL tests pass: 2026-12-15.
  - Against PX4 SITL: fc_router `tests/test_sitl_start.py` and console `tests/test_sitl_start.py`. These cover a start
    from the ground (armed, Mission, take-off, landed 0.1 m from home). They cover Hold then Continue,
    and Continue refused outside Hold. They cover refusals with nothing sent: the mission changed,
    no RC, the take-off point 40 m away, not uploaded, no pilot-ready tick, and the second page.
  - Against fc_router's fake PX4 and the console's fakes only (`test_start.py`, `test_commands_start.py`):
    - a low battery, no 3D fix, and in the air or already in Mission;
    - a late or replayed token, and a hold that is too short;
    - an arm PX4 denies (no MISSION_START follows), and a pilot mode switch during the start (reported, not fought).
  - SITL has no RC receiver, so RC is not required there (as in C1–C3).
- [ ] Bench, props off:
- [ ] Field, first flights:
- [ ] Approved by, date:
