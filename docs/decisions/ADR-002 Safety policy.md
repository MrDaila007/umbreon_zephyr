---
tags: [decision, safety]
date: 2026-12-10
status: accepted
decided_by: user
---

# ADR-002: Safety policy (degraded sensors, live settings, watchdog)

## Context

A full firmware review on 2026-12-10 (Paseo `UMB-2`, tasks `UMB-1`..`UMB-23`) asked the owner to set the safety direction for the fixes.

## Decisions

1. The car may run with 5 of 6 ToF sensors if the algorithm copes. A run continues (auto-resume) after a mid-race sensor recovery.
2. Settings: in debug/bench builds any parameter may change live. During a race (race build, RUN or countdown) none may (`$NAK:busy`).
3. Watchdog: hardware WDT of about 500 ms, fed only by the control thread. Other threads use task watchdogs. The fatal handler sets neutral PWM and reboots.
4. Steering stuck-escape (`UMB-11`): option A, "nose to the free side".
5. Servo calibration: a dedicated `$SRVCAL:<0..180>` (idle only, bench builds only, race build answers `$NAK:disabled`, 500 ms hold). `$SRV` stays strict within MNP..XNP.
6. ESP web UI (`UMB-33`): MSP slider fixed UI-side only; Release follows `$STS:STOP`; joystick reverse disabled for now; Track tab removed; the web UI settings table is generated from `shared/settings_params.def`.

## Alternatives and cost

- Stop the run on any sensor loss: safer but loses races to transient I2C faults (see [[decisions/ADR-004 Stuck ToF I2C bus recovery]]).

Related: [[Home]], [[wifi-protocol]]
