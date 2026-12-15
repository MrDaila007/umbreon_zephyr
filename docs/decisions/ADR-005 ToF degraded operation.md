---
tags: [decision, sensors, safety]
date: 2026-12-12
status: accepted
decided_by: user
---

# ADR-005: ToF degraded operation (coverage groups, percentage caps, restart modes, status, buzzer)

## Context

ADR-002 #1 allows racing on 5 of 6 ToF sensors with auto-resume, but the firmware stops and ends the run on any sensor loss, and it reports a missing sensor as 9999, which control reads as "free 2 m" (`sensors.c:686-689, 800`; `control.c:97, 349-352`). The design [[design/2026-12-12 Design — ToF degraded modes and per-sensor restart]] (draft-v1) analysed sensor coverage, stopping distance, runtime restart and a mode state machine, and asked the owner six questions. The owner answered on 2026-12-12 (decisions 1–6) and answered the follow-up questions the same day (decisions 7–11). This ADR refines ADR-002 #1; it does not replace ADR-002.

## Decisions

1. **Coverage groups.** Five groups decide safety: Front {FR, FL}, Right-front {FR, R45}, Left-front {FL, L45}, Right side {HR, R45}, Left side {HL, L45}. The car may move only if every group has a valid sensor and at most 2 sensors are lost. Otherwise it stops and restarts the sensors. All single losses are non-critical; 5 of 15 pairs and every triple are critical. Design §4.3–4.4.
2. **Speed caps are percentages of the configured speeds**, not absolute m/s. Proposed levels 75 / 50 / 40 % of SPD1, applied as `min(selected target, cap)`; the lowest level also forces blocked steering. The stopping-distance derivation at SPD1 0.60 m/s is the justification and defines the validity envelope (SPD1 ≤ 0.60 m/s until re-tested). The percentages are settings (decision 11). Design §4.1–4.2, §10.
3. **Every hypothesis is verified in practice** before it is relied on: caps, timings, bus budgets, thresholds and the fast path, at host, SIL ([[design/2026-12-12 Design — Virtual robot testing]] M3/M4/M7), bench (wheels up, `$FI:TOF`, `$SNSPROF`/`$SNSSTAT`) and floor with the owner, each with a pass criterion. Design §11 (H1–H14).
4. **Buzzer:** 3 beeps = a sensor dropped out, the car continues reduced; 5 beeps = stop and full sensor restart. The full vocabulary (restored, resume, final failure, pit states) must reflect the robot state, must not collide with the existing patterns, and must never block the control thread or play a truncated count. Design §8.
5. **Two restart modes, full and fast**, both kept and selectable (setting `TRM` for automatic restarts, a bench command for experiments). Full calibration stays the default. Fast (stored SPADs, UID and read-back verified, ref calibration kept) is allowed only after the bench experiment in design §5.5 passes. The stop-case array restart and the pit check always use full calibration. Design §5.4–5.5.
6. **A missing sensor is shown as INACTIVE**, never 9999 or a distance. Each sensor has a status: working, booting, restarting, waiting for restart, plus inactive and failed. Telemetry encodes it as appended fields (CSV `sst`/`mode`, `$SNS st=`, `$SNSSTAT st=`, `$EV SNS_ST`); missing distances are −1; 9999 keeps its meaning "valid, no target". The web dashboard and map ignore non-working sensors. Old consumers must keep working. Design §7.
7. **`$START` after a pit stop is allowed with fewer than six sensors.** The car runs at the degraded level the critical-set rule (decision 1) gives. If the critical set fails, `$START` is refused as today. Design §9.2.
8. **No firmware gate on pit time.** The judges time the pit stop. Pit entry is manual (`$PIT`); the web UI marks the pit start and shows a running timer since `$PIT`. The 60 s buzzer cue is informational only. Design §7.3, §9.2.
9. **The car never decides on a pit stop.** It keeps running its normal stuck recovery and only reports "stuck, help": buzzer pattern STUCK_HELP (two-tone E7/C7 warble) and the `$EV` event `STUCK_HELP,state=on|off` (sent in race builds too). The trigger condition and its parameters are approved by the owner (2026-12-13) as a starting point and stay [ASSUMED] until tested (design §9.3, H15). The pattern plays once on entry and repeats only while the stuck condition persists.
10. **The rules source is `Umbreon_roborace/docs/regulations-notes.md`**; there is no PDF. Items the notes do not cover stay [UNKNOWN]. Design §9.
11. **`DSP1`–`DSP3` and `TRM` are settings** in `shared/settings_params.def`: default and range, stored in NVS, changed at runtime by `$SET` outside a race or in the pit, visible in the web UI. Proposed defaults 75 / 50 / 40 % and `TRM` 0 (full). Design §10.

## Alternatives and cost

- Absolute caps in m/s (draft-v1: 0.45 / 0.32 / 0.25): rejected by the owner. Cost of percentages: the caps follow SPD1, so raising SPD1 above 0.60 m/s needs a new stopping test.
- Restart only the failed sensors in the stop case: rejected in favour of a full array restart (5 beeps). Costs about 1.8–2.5 s with the car stopped, but resets every sensor and removes the 0x29 collision risk.
- Fast restart only: rejected; correctness first, fast stays optional.
- Telemetry sentinel as a non-numeric token in the distance column: rejected, it breaks the current web UI anti-collision code.

## Open items (not decided here)

- **Pit-stop details** still proposed (design §9): encoder long hold as a second manual entry, the automatic sensor check and IMU re-bias in the pit, the service window. Decisions 7–9 fix the boundaries: manual entry, no time gate, the car only reports.
- "Stuck, help" parameters (3 triggers within 1 m; 6 s recovery with < 0.5 m progress) are [ASSUMED] until H15 passes.
- Not in the rules notes [UNKNOWN]: how the re-entry start is given, what counts as a "touch", whether the car must face the race direction.
- Resume parameters and detection thresholds stay hypotheses until H3, H4 and H7 pass.

Covers tasks UMB-5, UMB-6, UMB-16. Related to UMB-14 (race settings lock, prerequisite for pit-stop settings changes).

Related: [[Home]], [[decisions/ADR-002 Safety policy]], [[decisions/ADR-004 Stuck ToF I2C bus recovery]], [[design/2026-12-12 Design — ToF degraded modes and per-sensor restart]], [[wifi-protocol]]
