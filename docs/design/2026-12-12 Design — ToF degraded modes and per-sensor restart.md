---
tags: [design, sensors, safety]
date: 2026-12-12
updated: 2026-12-12
status: draft-v3
---

# Design: ToF degraded modes and per-sensor restart

Goal: keep racing when one ToF sensor drops out, stop safely when the loss is critical, restart only what failed at runtime (right address, verified, calibrated), and get the car back on track after a pit stop. Owner requirements of 2026-12-12 (authoritative): correctness over restart time, a graded response (REDUCED, or STOP + restart + automatic resume), strictly one-at-a-time re-addressing, a mode state machine with retry limits.

Related: [[Home]], [[decisions/ADR-005 ToF degraded operation]], [[decisions/ADR-002 Safety policy]], [[decisions/ADR-004 Stuck ToF I2C bus recovery]], [[robot/Physical tests]], [[design/2026-12-12 Design — Virtual robot testing]], [[control-algorithm]], [[hardware]], [[wifi-protocol]], [[bench-fault-tests]], [[Open questions]].

Evidence tags: **[VERIFIED]** read in code, config or data on branch `docs/knowledge-base` (cited `file:line`). **[measured]** / **[derived]** / **[estimate]** as in [[robot/Physical tests]]. **[ASSUMED]** not checked. **[UNKNOWN]** not known. ST API = the hal_st module the build compiles, cited `hal_st/.../file:line`. Every [estimate] and [ASSUMED] number below is a hypothesis with a test in section 11.

## Owner decisions 2026-12-12

Recorded in [[decisions/ADR-005 ToF degraded operation]]. Status: accepted.

| # | Decision | Applied in |
|---|---|---|
| D1 | Five coverage groups; move only if every group has a valid sensor and at most 2 are lost | 4.3, 4.4 |
| D2 | Speed caps are **percentages of the configured speeds**, not m/s. The stopping-distance derivation stays as the justification | 4.1, 4.2, 10 |
| D3 | Every hypothesis (caps, timings, budgets, fast path) is verified in practice: SIL, bench, floor with the owner | 11 |
| D4 | Buzzer: 3 beeps = a sensor dropped out, car continues reduced; 5 beeps = stop and full sensor restart. A complete vocabulary that reflects the robot state | 8 |
| D5 | Two restart modes, full and fast, selectable; an experiment decides whether fast is safe | 5.4, 5.5 |
| D6 | A missing sensor is shown as INACTIVE, never 9999 or a distance. Per-sensor status: working / booting / restarting / waiting (+ inactive / failed) | 7 |

Second round, same day (also accepted, ADR-005 #7–#11):

| # | Decision | Applied in |
|---|---|---|
| D7 | `$START` after a pit stop is allowed with fewer than six sensors: the car runs at the degraded level the critical-set rule gives. If the critical set fails, `$START` is refused as today | 4.4, 9.2 |
| D8 | The firmware never gates `$START` on pit time. The judges time the pit. The web UI marks the pit start and shows a running timer since `$PIT`; the 60 s buzzer cue stays informational | 7.3, 8, 9.2 |
| D9 | The car never decides on a pit stop. It only reports "stuck, help" (buzzer + `$EV`) and keeps running its normal stuck recovery | 8, 9.3 |
| D10 | No regulations PDF: `regulations-notes.md` is the source. [UNKNOWN] only where the notes are silent | 9 |
| D11 | `DSP1`–`DSP3` and `TRM` become settings in `shared/settings_params.def`: default + range, stored in NVS, changed at runtime by `$SET` outside a race or in the pit, visible in the web UI | 10 |

Still a proposal: the details of the pit check (9.1 options B/C, 9.2 steps 2–6).

## 1. Summary

- Five coverage groups decide safety: **Front** {FR, FL}, **Right-front** {FR, R45}, **Left-front** {FL, L45}, **Right side** {HR, R45}, **Left side** {HL, L45}. An empty group or ≥ 3 lost = **critical → STOP + full array restart** (5 beeps). Otherwise **REDUCED** (3 beeps) with a speed cap.
- Caps: **75 % / 50 % / 40 % of SPD1**, applied as `min(selected target, cap)`. Derived from stopping distance at the car's race SPD1 0.60 m/s; valid for SPD1 ≤ 0.60 m/s until re-tested.
- A missing sensor is never 9999. Today it is, and control reads it as "free 2 m" (2.3). The legacy distance array carries −1 plus a status letter; control uses a validity mask only.
- The "Right 45°" 9999 in the bench soak was the **scene, not a defect** (2.4): a fresh no-echo sample is valid "far" data.
- Per-sensor restart runs in a new low-priority worker; the other five keep measuring. Sensors are released one at a time behind a 0x29 exclusivity probe.
- Restart mode `TRM`: full calibration (default, 0.3–0.5 s to valid) or fast stored-SPAD (≈ 0.1–0.15 s [estimate]), allowed only after the experiment in 5.5 passes.
- Pit stop: entered only by a human (`$PIT`), never by the car. Motors safe, full array restart, IMU re-bias, ready signal; re-entry by operator `$START`, also with < 6 sensors if the critical set holds; no firmware time gate. The car only reports "stuck, help" (`STUCK_HELP`, two-tone warble).

## 2. Facts the design rests on

### 2.1 Hardware and mapping

| Index | Name (`settings.h:94-99`) | XSHUT (`umbreon_rp2350.dtsi`) | Addr | Direction | Pose x, y mm (car frame) |
|---|---|---|---|---|---|
| 0 | Hard-Right (HR) | GP6 (:166) | 0x30 | 90° right | 127.0, −81.2 |
| 1 | Front-Right (FR) | GP7 (:172) | 0x31 | 0° | 133.4, −66.8 |
| 2 | Right (R45) | GP8 (:178) | 0x32 | 45° right | 131.2, −21.4 |
| 3 | Left (L45) | GP9 (:184) | 0x33 | 45° left | 131.2, 21.8 |
| 4 | Front-Left (FL) | GP14 (:190) | 0x34 | 0° | 133.4, 67.2 |
| 5 | Hard-Left (HL) | GP15 (:196) | 0x35 | 90° left | 127.0, 81.8 |

- Index → device → address: `sensors.c:267-272`, `:89-91`, `umbreon_rp2350.dtsi:163-196` [VERIFIED]. XSHUT is `GPIO_ACTIVE_LOW` (`vl53l0x_enhanced.c:333`, `:250`) [VERIFIED]. Directions: `umbreon_cad/scan/scan-measurements.md:60-70`, same as [[robot/Physical tests]] §5 [VERIFIED]. Height 39 mm, FOV ≈ 25° (datasheet).
- I2C1 runs at **400 kHz** (`sensors.c:110-121`, `Kconfig:185-188`) [VERIFIED; boot log, measured].

### 2.2 Configured measurement mode

- `VL53L0X_PROFILE_HIGH_SPEED` + continuous back-to-back (`sensors.c:152-188`): 20 ms budget, signal 0.25 MCPS, sigma 32 mm, VCSEL 18/14 left from setup (`vl53l0x_enhanced.c:121-129, 224-228`) [VERIFIED]. Read-back budget never captured [UNKNOWN].
- Sample period ≈ 20 ms [ASSUMED]; acquisition polls every 10 ms (`Kconfig:157-160`) [VERIFIED]. Valid readings up to 1886 mm on the floor [measured]; clamp 2000 (`sensors.c:359`) [VERIFIED].
- Noise `sd ≈ 2.4 + 0.0083·d` mm, white ([[robot/Physical tests]] §3.3) [measured]. Open floor does not trigger the fronts [measured].

### 2.3 Today's behaviour

- `online < 6` or stale acquisition requests recovery (`sensors.c:686-689`); control stops (`control.c:791-797`); `recover_all_locked()` restarts all six on the **control thread** and succeeds only with 6/6 (`sensors.c:753-814`) [VERIFIED]. `stop_locked()` sets `CTRL_START_IDLE` (`control.c:97, 710`): **a recovery ends the run**. ADR-002 #1 (5/6, auto-resume) is not implemented [VERIFIED].
- 9999 means both "no target" and "sensor missing" (`sensors.c:353-354, 530, 589`). `steer_distance()` maps `d ≤ 0 || d > 2000` to 2000 "open" (`control.c:349-352`) [VERIFIED]: neither 9999 nor −1 may reach control for a missing sensor.
- `restart_one()` (`sensors.c:190-234`) and the driver restart chain (`vl53l0x_enhanced.c:163-348`) exist [VERIFIED]. Measured on FW 2.0.19: `restart_ms` s0 176, s1 174–176, s2 312–364, s3 362–363, s4 201–202, s5 331–332; `cfg_ms` 2–3; six restarts 1.74–1.80 s ([[robot/Physical tests]] §2.5) [measured].
- Buzzer: passive piezo on GP18; a priority-12 thread busy-waits each tone and reads a 24-entry queue filled with `K_NO_WAIT` puts (`buzzer.c:25, 37-75, 101-112`; `Kconfig:117-121`) [VERIFIED]. Existing patterns and callers: section 8.
- No lap counter exists in `src/` [VERIFIED, grep]. A new mode generation resets maneuver, stuck, stall, turns and heading (`control.c:1025-1037`) [VERIFIED].
- `$SET` has no run-state check on this branch (`wifi_cmd.c:437-440`) [VERIFIED]: the ADR-002 #2 race lock (UMB-14) is still to be implemented.
- MPU-6050 accel is read only during calibration, not in `imu_update()` (`imu.c:120-121`) [VERIFIED]. `imu_calibrate()` blocks ≈ 1 s with sleeps (`imu.c:85-118`) [VERIFIED].
- Encoder long hold while running = STOP (`display.c:560-564`). `$START` is WiFi-only with a 5 s countdown (`control.c:1172-1206`) [VERIFIED].

### 2.4 Finding: the "Right 45°" no-echo is geometry, not a defect

Valid (≠ 9999) share of s2 per capture: `drv_*`/`get_*` 100 %, `idle_watch` 99.1 %, `idle_watch_umb44_r2` 53.1 % (drop at ≈ 485 s), `idle_watch_umb44_2019` 0.2 %, floor runs after the soak 29–100 % [measured]. In `r2` the drop coincides with a scene change (s0 586 → 136 mm, s1 570 → 629, s3 448 → 626): the car was moved. A parallel wall at HR + 134 mm would give R45 274 mm; R45 saw nothing, so the right-hand object ended before x ≈ 255 mm [derived]. The sensor ranged normally on the floor 10 min later. **Verdict:** healthy sensor, no target. **Consequence:** fresh no-echo is valid far data and never triggers a restart; `check_semantic_health()` (`sensors.c:447-467`) stays a weak hint only.

## 3. Part A: what the array measures

### 3.1 Cone footprints and blind zones

Cone half-angle 12.5°, footprint width = 0.443·d [derived]: 89 mm at 0.2 m, 222 at 0.5, 443 at 1.0, 665 at 1.5.

- **Centre near-field gap:** the fronts' inner edges meet 302 mm ahead; a narrow object (≤ 45 mm) centred within 0.1 m is invisible to both [derived]. Stuck detection then relies on the tach stall path.
- **One front alone covers the full car width (±95 mm) from d ≥ 731 mm** [derived]. This makes a single front loss non-critical.
- **Neighbour overlap is nearly zero** (FL/L45 only within 109 mm; L45/HL never) [derived]. Substitutes come from wall geometry (3.3), not neighbour cones.
- Far-field blind sectors: 12.5–32.5° and 57.5–77.5° each side, everything behind 102.5°. Walls are always seen; posts and car corners there are not.

### 3.2 Which distance feeds which decision (control.c)

| # | Decision | Inputs | Lines | Missing today becomes |
|---|---|---|---|---|
| D1 | Wall-follow steering `diff = R45 − L45` (bias 800 when both > SOD) | s2, s3 | `:357-369` | 2000 "open": steers toward the dead side |
| D2 | Steering secondary `+0.25·(HR − HL)` | s0, s5 | `:361-362, 382` | ±500 steer offset |
| D3 | All-close override (all < ACD) | all | `:371-380` | Never triggers |
| D4 | Speed/gain select: front < FOD → SPD2/COE2 | s1, s4 | `:810-826` | "Clear": full speed |
| D5 | Stuck detect: front < CFD for > STK ticks | s1, s4 | `:874-897` | Never stuck on that side |
| D6 | Reverse steer choice | s3, s2 | `:425-434, 543-549` | Steers toward the dead side |
| D7 | Reverse exit: both fronts > FOD | s1, s4 | `:521-526` | Exits early |
| D8 | Wrong direction, sensor mode (WDT=1) | s2, s3 | `:920-929` | Integrator drifts |

Defaults: FOD 800, SOD 600, ACD 400, CFD 200 (car 100), LMS 40 (car 80), SPD1 0.48 (car 0.60), SPD2 0.32 (car 0.25), STK 8 (`shared/settings_params.def:40-52, 134-155, 170`) [VERIFIED].

### 3.3 Derived quantities

- **Front clearance** = min(FL, FR).
- **Wall line per side** from the 45° + 90° pair (left: P90 = (127.0, 81.8 + r90), P45 = (131.2 + 0.7071·r45, 21.8 + 0.7071·r45)); wall heading ψ and lateral distance follow.
- **Parallel-wall substitutes:** R45 ≈ √2·(HR + 59.8); L45 ≈ √2·(HL + 60.0); HR ≈ R45/√2 − 59.8; HL ≈ L45/√2 − 60.0. Front for a perpendicular wall ≈ r45_same/√2 − 2.2 (blind to narrow objects). Only from a fresh source.
- **Frozen-sensor check:** 5-sample frontal slope (sd ≈ 0.11 m/s [derived]) against tach speed.

## 4. Part B: degraded modes

### 4.1 Stopping distance (justification for the caps)

s = v·t_lat + v²/(2a), a = 0.8 m/s² (low end of coast-down 0.8–1.4, [[robot/Physical tests]] §3.2) [estimate]. t_lat = sensor 20 + poll 10 + control period + PWM 20 ms = **130 ms at LMS 80**, 90 ms at LMS 40 [derived]. Active braking was not measured; coast is the safe bound.

| v m/s | 0.19 | 0.24 | 0.30 | 0.36 | 0.45 | 0.60 |
|---|---|---|---|---|---|---|
| s at LMS 80 | 0.05 m | 0.07 m | 0.10 m | 0.13 m | 0.19 m | 0.30 m |

Budgets: **B1** stop within the default CFD 0.20 m; **B2** within the car's CFD 0.10 m; **B3** below 0.07 m with forced blocked steering, so the partly covered 0.30–0.73 m band takes ≥ 20 ticks to cross.

### 4.2 Speed caps as percentages (decision D2)

The cap is a percentage of **SPD1** (`spd_clear`, the highest forward target). It is applied as `target = min(selected target, DSPn × SPD1)` to whatever control selected: SPD1 when clear, SPD2 when blocked, and the forward maneuver targets (LFS, BFS). SPD2 is not scaled: it is already the slow mode, and scaling it would push the target below the speed the PID can hold (it limit-cycles at 0.15 m/s wheels-up, [[robot/Physical tests]] §2.2 [measured]).

Reference: the car's race configuration SPD1 0.60 / SPD2 0.25 m/s at LMS 80 ([[robot/Physical tests]] §1) [VERIFIED in data].

| Level | % of SPD1 | Car (SPD1 0.60) | Stop | Budget | Code default (SPD1 0.48) | Derivation |
|---|---|---|---|---|---|---|
| DSP1 | **75 %** | 0.45 m/s | 0.185 m | B1 ✓ | 0.36 | 0.45 / 0.60 = 0.75 |
| DSP2 | **50 %** | 0.30 m/s | 0.095 m | B2 ✓ | 0.24 | largest round % with s ≤ 0.10 m |
| DSP3 | **40 %** + forced blocked (COE2) | min(SPD2 0.25, 0.24) = 0.24 m/s | 0.067 m | B3 ✓ | min(0.32, 0.19) = 0.19 | ≈ SPD2 on the car; s < 0.07 m |

- **Validity envelope:** the budgets hold for SPD1 ≤ 0.60 m/s. Stopping distance grows with v², so at SPD1 0.90 DSP1 would give 0.37 m. Raising SPD1 above 0.60 requires re-running H1 (section 11); there is no hidden absolute cap (D2).
- **Floor:** a cap below the controllable speed may limit-cycle or stall (H2). If the car cannot hold DSP3 steadily, raise DSP3; do not remove the cap.
- RESUME runs the first 1 s at DSP3 whatever the loss case.

### 4.3 Verdicts per loss case

**Single losses (6):**

| Lost | Lost input | Substitute | Verdict |
|---|---|---|---|
| HR [0] / HL [5] | D2 term | HR ≈ R45/√2 − 59.8 (mirror), or drop both D2 terms | REDUCED DSP1 |
| R45 [2] / L45 [3] | D1/D6, D8 | R45 ≈ √2·(HR + 59.8); corner seen late | REDUCED DSP2 |
| FR [1] / FL [4] | D4/D5/D7 | the other front covers full width ≥ 0.73 m; FR ≈ min(FL, R45/√2) | REDUCED DSP3, forced blocked |

**Pairs (15).** Critical = some coverage group empty.

| Pair | Empty group | Verdict |
|---|---|---|
| HR+HL (0,5) | none | REDUCED DSP2 |
| HR+FR, FL+HL, HR+L45, R45+HL, HR+FL, FR+HL, FR+L45, R45+FL | none | REDUCED DSP3 |
| R45+L45 (2,3) | none (steer from the 90° pair) | REDUCED DSP3 (SIL-gated, H9) |
| HR+R45 / L45+HL | Right / Left side | **STOP** |
| FR+R45 / L45+FL | Right-front / Left-front | **STOP** |
| FR+FL (1,4) | Front | **STOP** |

Totals: 10 REDUCED, 5 STOP. **Three or more lost: always STOP.**

### 4.4 Critical-set policy and substitution (decision D1)

1. **Valid** per sensor (computed in `sensors.c`): status WORKING (section 7) = online, not quarantined or restarting, **fresh** (last sample ≤ 100 ms ≈ 5 periods), range status accepted. A fresh sample with raw ≥ 8190 or "no target" = valid **far**. Anything else = MISSING. This replaces the 1.5 s stale window (`sensors.c:33, 479`) and the ignored status (`:566-569`) (UMB-16).
2. **Move allowed** iff all five groups have a valid member and at most 2 are lost. Otherwise STOP.
3. **FULL** iff all six are valid; otherwise the cap from 4.3 (the lowest applicable level).
4. **Substitution** in one pure, host-testable function `tof_view_build(frame) → {fl, fr, l45, r45, l90, r90, flags, cap_pct}`, always the conservative choice. Substitutes are tagged `derived`. A missing source empties the group → STOP.
5. Control reads only the view. The legacy `sensors_get_distances()` feeds telemetry only (section 7).

## 5. Part C: per-sensor runtime restart

### 5.1 Detection (per sensor)

| Signal | Means | Action |
|---|---|---|
| Fast `-EIO` (NACK) ≥ 3 in a row at 0x3k | Device absent or reset to 0x29 | Quarantine, restart |
| No new sample > 100 ms while others are fresh | Stopped ranging | Quarantine, restart |
| Status hardware-fail / error streak | Device fault | Quarantine, restart |
| Value frozen while tach shows approach | Stale | Quarantine, restart [estimate thresholds] |
| 0x29 answers (cheap probe every 500 ms) | A sensor silently reset | Collision procedure (5.3) |
| Slow failures / `-EBUSY` / `-ETIME` (`sensors.c:508-517`) | Bus fault | ADR-004 bus recovery, then array restart |
| Fresh no-echo for a long time | Nothing in range (2.4) | **No action** |

### 5.2 Sequence for one sensor i (five others keep measuring)

0. **Quarantine:** status WAITING, acquisition skips i. No StopMeasurement (XSHUT resets it; this removes the ADR-004 ≈ 600 ms unfed residual).
1. **Hold:** XSHUT_i low ≥ 5 ms (`vl53l0x_enhanced.c:333-338`).
2. **Exclusivity** (under `operation_mutex`): WHO_AM_I at 0x29 and at addr_i must both NACK. Else 5.3.
3. **Release:** status RESTARTING, XSHUT_i high, wait ≥ T_BOOT 1.2 ms; 0x29 must read 0xEEAA.
4. **Address:** `SetDeviceAddress(addr_i)`; verify 0xEEAA at addr_i and NACK at 0x29; read the part UID (`hal_st/.../vl53l0x_api_core.c:356-365`) and compare it with the UID stored for index i at boot. Release the mutex (steps 2–4 ≈ 10 ms).
5. **Init:** DataInit → StaticInit → calibration per `TRM` (5.4) → mode, limits, HIGH_SPEED, continuous.
6. **Verify:** ≥ 5 consecutive fresh, status-OK samples within 300 ms → WORKING, `SNS_ON`.
7. **Any failure after step 3:** XSHUT_i low again and kept low (today `vl53l0x_enh_start()` leaves the device powered at 0x29, `:250-293`: the UMB-6 collision seed [VERIFIED]); back-off (5.7).

**One at a time:** a single restart slot. With several failed sensors, all are held low first, then released strictly one after another.

**Full array restart** (STOP case, pit, boot): hold all six low, then steps 2–6 for each in index order. Today `recover_all_locked()` lowers only the one being restarted (`sensors.c:769-782`), so a second browned-out sensor at 0x29 moves to the same address [VERIFIED by reading; UMB-6].

### 5.3 0x29 collision procedure

1. 0x29 answers while the target is held low → probe 0x30–0x35; every NACKing address is a suspect; hold all suspects low, re-probe 0x29.
2. Still answering → hold the remaining sensors low one at a time; the one whose hold silences 0x29 is the culprit. Every sensor held low joins the restart queue.
3. Nothing silences 0x29 → foreign device or broken XSHUT → **FAILED_STOP**, `SNS_COLL`.

### 5.4 Calibration and the two restart modes (decision D5)

Time split of the 174–364 ms [estimate; the ST API polls with `k_sleep(2 ms)`, `vl53l0x_platform.c:190-194`]: XSHUT + 2 × T_BOOT 7.4 ms; WHO_AM_I + DataInit 3–5 ms; StaticInit (applies factory ref SPADs, `vl53l0x_api.c:567-582`) 12–20 ms; PerformRefCalibration 5–10 ms; **PerformRefSpadManagement N × ≈ 30 ms** (`vl53l0x_api_calibration.c:629-674, 760-770`); mode/limits/budget/VCSEL 5–8 ms; `configure_continuous` 2–3 ms [measured]. Fit ≈ 45 ms + N × 32 ms, N ≈ 4 (s0/s1) to 8–10 (s2/s3/s5).

| Mode | `TRM` | Steps | Time to valid | Status |
|---|---|---|---|---|
| **Full** | 0 (default) | Full chain as today | 0.3–0.5 s [estimate] | Always correct |
| **Fast** | 1 | UID must match the boot record → `SetReferenceSpads(stored)` + `GetReferenceSpads` read-back must match → **PerformRefCalibration kept** (VHV/phase drift with temperature; 5–10 ms) → verify. Any mismatch → full | 0.1–0.15 s [estimate] | Allowed only after 5.5 passes |

- Stored data: per index, in RAM only, written after a good full init at boot and refreshed by every full restart: UID, SPAD count, SPAD type. No NVS writes; a swapped sensor fails the UID check.
- Selection: setting `TRM` (section 10) for automatic single-sensor restarts; bench-only command `$SNSRST:<i>,full|fast` (idle only, `$NAK:disabled` in race builds) for the experiment. **The STOP-case array restart and the pit check always use full calibration:** the car is stopped anyway, so correctness wins.

### 5.5 Fast-restart investigation (decides D5)

Bench, wheels up, owner present for setup. Per sensor, fixed targets at 150, 300, 600, 1000 mm (white card) and 600 mm (black board, a track-like surface).

| Step | Procedure | Measures |
|---|---|---|
| E1 SPAD stability | 30 full restarts per sensor, cold (power-on) and warm (after a 10 min soak); log SPAD count/type from `GetReferenceSpads` | Share of restarts whose SPADs equal the boot set |
| E2 A/B accuracy | 30 restarts per mode, alternating full/fast (ABAB), 200 samples after each, same target | Mean offset Δ, sd ratio, valid-sample rate, max detected range |
| E3 Timing | Per-step timestamps through the progress hook, both modes | Restart ms and time to valid |
| E4 Fallback | Corrupt the stored SPADs / fake a UID mismatch (`$FI` extension) | Fast falls back to full every time |

**Fast is declared safe** iff, for all six sensors: E1 SPADs identical in ≥ 95 % of full restarts; E2 |Δmean| ≤ max(5 mm, 1 sd), sd ratio ≤ 1.2, valid rate within 2 points, max range within 5 %; E3 fast time to valid ≤ 150 ms; E4 10/10 fallbacks. Then the owner may set `TRM=1`. What fast changes: ≈ 0.2–0.35 s less per restart (shorter REDUCED periods), at the risk of a SPAD set that no longer fits the cover glass or the temperature. E1 and E2 measure exactly that risk.

### 5.6 Where it runs and the bus budget

- **New thread `tof_restart`**, priority 4: below control (2, `Kconfig:41-44`) and acquisition (3, `sensors.c:341-343`), above WiFi (5) [ASSUMED free slot]. It owns sensor i's driver data while i is not WORKING. It never feeds the WDT (ADR-002 #3); control never waits on it.
- `i2c_dw` takes `bus_sem` per transfer (`zephyr/drivers/i2c/i2c_dw.c:818`) [VERIFIED]; interleaving transfers to other addresses is safe [ASSUMED, H5]. Only steps 2–4 hold `operation_mutex` (≈ 10 ms).
- Per 10 ms acquisition tick at 400 kHz [estimate]: ready sample ≈ 0.8–1.0 ms; five healthy sensors ≈ 2.5–3 ms; restart worker ≤ 0.5 ms (SPAD loop) to ≤ 5 ms (StaticInit burst, 2–3 ticks); **worst ≈ 8 ms < 10 ms**. Acceptance: no healthy sensor exceeds 100 ms age during a restart (H5).

### 5.7 Retry and back-off

- Per sensor after a failed restart: 250 → 500 → 1000 → 2000 ms (cap), replacing the 3 s cooldown (`sensors.c:34`). Round-robin across failed sensors.
- Flap guard: WORKING only after 5 fresh samples; 3 failures within 10 s = `flap`. 5 consecutive failures = FAILED (retry every 5 s).

## 6. Mode state machine (control thread)

```mermaid
stateDiagram-v2
    [*] --> DRIVE_FULL: $START, 6/6 valid
    [*] --> DRIVE_REDUCED: $START, move allowed, < 6 valid
    DRIVE_FULL --> DRIVE_REDUCED: non-critical loss (3 beeps)
    DRIVE_REDUCED --> DRIVE_REDUCED: another non-critical loss (3 beeps)
    DRIVE_REDUCED --> DRIVE_FULL: 6/6 valid for 1 s
    DRIVE_FULL --> STOPPED_RESTARTING: critical loss / bus fault / acquisition stale (5 beeps)
    DRIVE_REDUCED --> STOPPED_RESTARTING: critical loss / bus fault / acquisition stale (5 beeps)
    STOPPED_RESTARTING --> RESUME: resume conditions hold
    RESUME --> DRIVE_REDUCED: launch done (≤ 1.5 s), cap DSP3 for 1 s
    RESUME --> STOPPED_RESTARTING: new critical loss
    STOPPED_RESTARTING --> FAILED_STOP: 10 s / 3 array rounds / foreign 0x29
    DRIVE_FULL --> PIT: $PIT / encoder hold
    DRIVE_REDUCED --> PIT: $PIT / encoder hold
    STOPPED_RESTARTING --> PIT: $PIT / encoder hold
    FAILED_STOP --> PIT: $PIT / encoder hold
    PIT --> [*]: $START (countdown) or $STOP (IDLE)
```

| State | Entry actions | Exit |
|---|---|---|
| DRIVE_FULL | — | Loss → REDUCED or STOPPED |
| DRIVE_REDUCED | Cap per 4.3; failed sensors queued in the worker (`TRM` mode); buzzer SNS_LOST; mode `R` | 6/6 for 1 s → FULL (buzzer SNS_RESTORED); critical → STOPPED |
| STOPPED_RESTARTING | ESC 1500 µs, steer neutral, maneuver aborted, **run stays RUNNING** (unlike `stop_locked`); buzzer SNS_STOP_RESTART, then a tick every 2 s; `$RUN` 6; bus fault → ADR-004 recovery first; then **full array restart** with full calibration (5.2); a failed round retries after 0.5 / 1 / 2 s | See below |
| RESUME | Run context reset (maneuver none, stuck/stall 0); **IMU heading kept** (the car did not move); normal PID launch; buzzer RUN_START | → REDUCED (first 1 s at DSP3), then FULL if 6/6 |
| FAILED_STOP | Neutral, `start_state` IDLE, buzzer SNS_FAILED (repeats every 10 s); background restarts every 5 s | `$START`, `$PIT`, `$RECOVER` |

**Resume conditions (all):** (1) move allowed (4.4); (2) every valid sensor has ≥ 5 consecutive fresh, status-OK samples; (3) no bus fault or bus recovery in the last 500 ms; (4) tach speed < 0.05 m/s and the stop lasted ≥ 300 ms; (5) no `$STOP`/`$PIT`, no battery cutoff, run generation unchanged. Sensors still failed after the round go to background restart in REDUCED.

**Limits [ASSUMED, H7]:** FAILED_STOP after 10 s without resume, 3 failed array rounds, or a foreign 0x29 device. Background restarts in REDUCED are unlimited (back-off cap 2 s, FAILED after 5).

## 7. Sensor status and telemetry encoding (decision D6)

### 7.1 Status per sensor

| Letter | Status | Meaning | Distance field |
|---|---|---|---|
| `W` | WORKING | Valid: fresh, status accepted (4.4) | mm 0–2000, or **9999 = valid, no target** (far) |
| `B` | BOOTING | First init after power-on, reboot or a pit array restart, not yet verified | −1 |
| `R` | RESTARTING | The worker owns it (steps 3–6) | −1 |
| `P` | WAITING | Quarantined: held low, queued or in back-off (steps 0–2) | −1 |
| `I` | INACTIVE | Not fresh or status rejected, detection not concluded yet (≤ one detection window), or held low by the collision procedure | −1 |
| `F` | FAILED | 5 consecutive failed restarts; retried every 5 s | −1 |

Every status other than `W` counts as MISSING and is shown as **INACTIVE**; the letter says why. −1 is not a distance: no valid reading is negative.

### 7.2 Wire encoding (append-only)

| Channel | Today | New (appended) |
|---|---|---|
| CSV header / rows | `#ms,s0..s5,steer,speed,target,yaw,heading` | `...,heading,sst,mode`; `sst` = six letters in index order (`WWPWWW`); `mode` = `F` FULL, `R` REDUCED, `S` STOPPED_RESTARTING, `U` RESUME, `X` FAILED_STOP, `P` PIT, `-` idle; non-W sensor columns = −1 |
| `$SNS` | `$SNS:d0..d5,online=<n>,restarts=<n>` | `,st=<6 letters>,mode=<m>,cap=<pct>` |
| `$SNSSTAT` | per-sensor counters | `,st=<c>,fails=<k>,backoff=<ms>,cal=full\|fast,rst_ms=<last>` |
| `$EV` (bench builds) | `SNS_OFF/ON`, `SNS_REC` | `SNS_ST,idx=i,from=c,to=c,why=nack\|stale\|status\|frozen\|coll\|bus\|pit\|boot`; `SNS_RST,idx=i,state=start\|ok\|fail,step=n,ms=t,try=k,cal=full\|fast`; `SNS_COLL,mask=..`; `SNS_MODE,mode=..,valid=0x3f,cap=<pct>`; `PIT,state=..,src=..`; `STUCK_HELP,state=on\|off,trig=<n>,secs=<s>` (also in race builds, see 9.3) |
| `$RUN` | state 0–6 | state 6 = STOPPED_RESTARTING (existing value); no new field |
| `$STS` | RUN/STARTING/MONITOR/STOP | `$STS:PIT` |
| `$BBOX` flags | bits 1–16 | 32 REDUCED, 64 STOPPED_RESTARTING, 128 PIT (`flags` is `uint8_t`, `blackbox.h:58`) [VERIFIED room]; `mintof` over WORKING sensors only |

Race builds have no `$EV` (`race.conf:11`) [VERIFIED], so CSV `sst`/`mode` and the `$SNSSTAT` counters are the race-time record.

### 7.3 Web UI (`esp8266/main/web_ui.cpp`)

- Sensor tiles: `W` → distance (9999 → "—", far); other letters → **INACTIVE** in grey with a sub-label (BOOT / RESTART / WAIT / STALE / FAIL).
- A mode badge next to the RUN state. `RS_N` gains index 6 (`SNS_RESTART`): it lists only 0–5 today (`web_ui.cpp:491`) [VERIFIED].
- The track map and anti-collision use a sensor only when its letter is `W`. Today the map on `fix/web-map-side-sensors` already drops values outside [20, 2000) mm (`mOk`), and anti-collision `cA()` skips `d ≤ 0` (`web_ui.cpp:724-731`) [VERIFIED], so −1 is already ignored by both.
- A PIT button (`$PIT`) and a pit panel: marks the pit start and shows a running timer since `$STS:PIT` (the judges time the pit; the UI only informs), the check result, and a `$START` button that is never disabled by time.
- A "STUCK – HELP" notification banner on `STUCK_HELP,state=on`, cleared on `state=off`.

### 7.4 Backward compatibility

- **Old UI + new firmware:** fields are appended; the UI counts sensors from the `s\d+` header columns and reads fixed indexes, ignoring extra fields (`web_ui.cpp:425, 466-482`) [VERIFIED]. Inactive tiles show "−0.1" instead of INACTIVE: cosmetic; map and anti-collision are unaffected. The ESP is flashed separately, so version skew during the transition is likely [ASSUMED].
- **New UI + old firmware:** no `sst` column → treat every value in (0, 2000] as `W` and 9999 as far.
- **Analysis scripts:** `data/bench/scripts/analyze_physical_tests.py:260` counts ≠ 9999 as valid [VERIFIED]; it must treat < 0 as missing.
- **`$SNS` consumers** that split on commas get extra `k=v` fields at the end. `$RUN` and `$BB` layouts are unchanged.

## 8. Buzzer vocabulary (decision D4)

**Grammar:** identical short beeps at **C7 2093 Hz, 80 ms on / 120 ms off** = sensor faults, counted (3 = lost, 5 = stop + full restart). Rising note sequences = good state changes. Falling = stop. Long low tone = cannot move. Long high tone = restored / time. Pitches stay well apart from the existing G4 (392 Hz) ERROR.

| Signal | Pattern | Length | When | Repeats |
|---|---|---|---|---|
| BOOT_READY (existing) | C6-E6-G6 | 0.26 s | Boot done; also plain `$BEEP` | — |
| RUN_START (existing) | G5→C6 | 0.18 s | Countdown → RUN; **also auto-resume** after a restart and a start after a pit | — |
| STOP (existing) | E6→C6 | 0.17 s | `$STOP`, menu, encoder stop | — |
| CAL_DONE (existing) | C6-E6-G6-C7 | 0.33 s | Calibration done, manual `$RECOVER` OK, self-test pass; **also PIT_READY** (same meaning: check passed) | — |
| ERROR (existing) | 2 × G4 130 ms | 0.49 s | Menu value refused, manual recovery failed | — |
| **SNS_LOST** | 3 × C7 | 0.6 s | Entering REDUCED, or another sensor lost in REDUCED | once per event |
| **SNS_STOP_RESTART** | 5 × C7 | 1.0 s | Entering STOPPED_RESTARTING | once |
| **SNS_RESTARTING** tick | 1 × C7 30 ms | 0.03 s | While STOPPED_RESTARTING or the pit check runs | every 2 s |
| **SNS_RESTORED** | 1 × C7 300 ms | 0.3 s | REDUCED → FULL (6/6 again) | — |
| **SNS_FAILED** | 1 × E4 330 Hz 800 ms | 0.8 s | FAILED_STOP; pit check: move not allowed | every 10 s until `$START`/`$PIT`/`$STOP` |
| **PIT_ENTER** | G6-E6-C6 (falling) | 0.26 s | PIT entered | — |
| **PIT_DEGRADED** | CAL_DONE + 3 × C7 | 0.95 s | Pit check passed with < 6 sensors (move allowed) | — |
| **PIT_TIME_UP** | 2 × C7 300 ms, 200 ms apart | 0.8 s | 60 s since PIT entry; informational only, gates nothing | — |
| **STUCK_HELP** | E7 2637 Hz / C7 2093 Hz alternating, 4 × 150 ms, no gaps (two-tone warble) | 0.6 s | "Stuck, help" condition (9.3); the car keeps escaping | once on entry; repeated every 5 s only while the condition persists; silent after `state=off` (owner 2026-12-13) |

Existing callers [VERIFIED]: `main.c:158` BOOT_READY, `wifi_cmd.c:788` `$BEEP`, `control.c:1206` RUN_START, `control.c:1275` STOP, `control.c:730` CAL_DONE/ERROR (manual recovery), `display.c:348` ERROR, `tests.c:733` CAL_DONE. `$BEEP:<f>,<ms>` stays free-form (bench use). None of them uses same-pitch counted beeps, so the new counts do not collide. STUCK_HELP is the only alternating two-pitch pattern: it is neither a count, an arpeggio, a falling motif nor a single long tone.

**Implementation rules (no blocking of control):**

- `buzzer_play()` is called from the control thread; it only does `k_msgq_put(K_NO_WAIT)` (`buzzer.c:111`) [VERIFIED]. Repeats are driven by control-tick timestamps, never by sleeps.
- **Count integrity:** a pattern is queued whole or not at all (check `k_msgq_num_free_get()` ≥ pattern entries). Today a full queue silently drops entries and could turn 5 beeps into 3. Largest pattern: PIT_DEGRADED, 14 entries ≤ 24.
- **Priority:** SNS_STOP_RESTART, SNS_FAILED, PIT_ENTER and STOP purge the queued (not the playing) entries first, so the current state is heard at once. The tick is dropped if anything is queued.
- The buzzer thread (priority 12) busy-waits the tone (`buzzer.c:54-60`) [VERIFIED]: higher threads preempt it, so pitch may warble under load, but durations and counts hold [ASSUMED, H11]. Audibility over the motor is [UNKNOWN] (H11).

## 9. Pit stop procedure (partly decided: D7–D10)

Rules from `Umbreon_roborace/docs/regulations-notes.md` (sibling repository), the accepted source (D10): unlimited pit stops; each is a 1-minute mandatory pause during which the program may be updated; re-enter within 1 m of the start line with no robots within 3 m; touching the same 1 m track section ≥ 3 times per lap → forced pit; 10 s tangled with another robot → all tangled robots pit; elimination race 5 min, final 10 min. The judges time the pause (D8). **The notes are silent [UNKNOWN]:** how the re-entry start is given (remote command or touching the robot); what counts as a "touch"; whether the car must face the race direction at re-entry.

### 9.1 How the car learns it is in a pit stop

| Option | Mechanism | For | Against | Verdict |
|---|---|---|---|---|
| A `$PIT` | Web UI PIT button | Explicit, no false positives, simple | Needs the WiFi link; one more operator action | **Decided** (manual entry) |
| B Encoder long hold | Today = STOP while running (`display.c:560-564`) | Physical, works without WiFi; the hand is on the car anyway | Changes a known gesture | **Proposed** (also a human action): in RUN/STOPPED/FAILED the hold enters PIT |
| C Pick-up detection | IMU accel: \|a\| outside 1 g ± 0.3 g or tilt > 30° for > 200 ms, plus wheels spinning free | Automatic; protects hands from a driven wheel | Accel not read in `imu_update()` today (2.3); bumps and wall hits give false positives; extra I2C reads per tick | **Later, safety only:** lifted in RUN → neutral (a stop, not a pit: the car never enters PIT by itself, D9) [ASSUMED thresholds, H13] |
| D Dedicated button | New GPIO | Clear | Hardware change | No |

### 9.2 Procedure [ASSUMED timings]

1. **Enter** (any state, by a human: A, or B if approved): ESC and servo neutral in the same tick, maneuver aborted, background restarts cancelled; `$STS:PIT`, `$EV PIT,state=enter,src=..`, buzzer PIT_ENTER; the pit timer starts.
2. **Motors locked** for the whole pit: `$DRV`, `$ESC`, `$SRV`, `$MON` refused (`$NAK:pit`).
3. **Sensor check** (automatic, ≈ 2–3 s [estimate from the measured 1.74–1.80 s]): full array restart with full calibration (5.2), 0x29 probe, bus check; fail/flap counters and back-offs cleared; statuses go `B` → `W`. Tick every 2 s while it runs.
4. **IMU:** wait until still (\|yaw rate\| < 1.5 °/s for 1 s), then gyro re-bias (`imu_calibrate()`, ≈ 1 s) on a worker thread, never on control (watchdog 500 ms). Not still within 45 s → keep the old bias and flag it. Heading and `turns` are zeroed at the start anyway (generation reset, `control.c:1025-1037`).
5. **Result:** 6/6 + IMU OK → PIT_READY (CAL_DONE); move allowed with < 6 → PIT_DEGRADED; move not allowed → SNS_FAILED. Shown in the web UI pit panel. `$PIT` again re-runs the check.
6. **Service window:** `$SET`/`$LOAD` allowed in PIT (ADR-002 #2 forbids changes only in RUN/countdown; the lock itself is UMB-14); `$SAVE` only after the check finished (flash erase stalls XIP). Reflash allowed: after reboot the boot sequence runs the same checks and plays BOOT_READY.
7. **Time:** no firmware gate (D8). The judges time the pit; the web UI shows the elapsed time since `$PIT`; PIT_TIME_UP at 60 s is only a cue.
8. **Re-entry:** the team places the car within 1 m of the start line facing the race direction; the operator sends `$START` when the marshal allows. The firmware cannot check "no robot within 3 m" (rear blind, range ≈ 1.2–2 m). The existing 5 s countdown runs, then RUN starts in FULL or REDUCED per the check, with fresh run context. `$START` is accepted whenever move is allowed (4.4), also with < 6 sensors (D7); it is refused only if the critical set fails, as today. **No automatic start.**

**Kept across a pit:** settings, black box, restart statistics, boot UID/SPAD records. **Reset:** maneuver, stuck/stall counters, section counters (9.3), heading, turns, degraded mode, back-offs. Laps are counted by the timing system, not by the firmware (2.3).

### 9.3 Forced-pit rule and "stuck, help" report (D9)

Three touches of the same 1 m section per lap force a pit; 10 s tangled forces one too. The car never stops to wait for a pit: it keeps running its normal stuck recovery (short reverse, nose to the free side, ADR-002 #4; long reverse / burst per `WDM`) unchanged, and only **reports** when it probably needs a human.

**"Stuck, help" condition [ASSUMED parameters, H15]** — on when either holds during RUN:

| Rule | Parameter (proposed) | Why |
|---|---|---|
| H-a: repeated triggers in one place | ≥ 3 stuck/stall triggers with < 1.0 m net odometry between the first and the latest (`HELP_TRIG` 3, `HELP_SECT_M` 1.0) | Matches the "3 touches per 1 m section" rule |
| H-b: recovery not making progress | Stuck recovery (maneuver active or stuck/stall counter > 0) for a cumulative ≥ 6 s with < 0.5 m net forward progress (`HELP_SECS` 6, `HELP_PROG_M` 0.5) | Leaves the team ≈ 4 s before the 10 s tangle rule |

- Net odometry: tach pulses × wheel circumference / holes, signed by the commanded direction (the single Hall channel has no direction) [ASSUMED proxy]. Wall contact is inferred from CFD/stall triggers; there is no bumper sensor.
- **Off** when the car has made ≥ 1.0 m net forward progress since the last trigger, or on `$STOP`/`$PIT`/end of run.
- **Signals:** buzzer STUCK_HELP every 5 s while on (section 8); `$EV:<ms>,STUCK_HELP,state=on,trig=<n>,secs=<s>` on entry and `state=off` on exit. Unlike other `$EV` codes, STUCK_HELP is sent in race builds too (like `BOOT`), at most once per 5 s, because the web UI needs it during a race. CSV `mode` is unchanged; the black box gets no new bit (flags are full).
- The team decides: `$PIT` and pick the car up, or let it continue.
- Constants are compile-time until H15 data exists.

## 10. New settings (decision D11)

Accepted (D11): settings, not code constants. Each gets a default and range in `settings_params.def`, NVS persistence, `$SET` at runtime outside a race or in the pit (ADR-002 #2), and a row in the generated web UI table. The file itself is edited in the implementation task, not in this design. New group "ToF safety" (OLED menu and web table generated by `tools/gen_settings.py`):

| Key | Field | Type | Range | Default | Step | Meaning |
|---|---|---|---|---|---|---|
| `DSP1` | `deg_cap1_pct` | INT | 20–100 | 75 | 5 | Cap for a lost 90° sensor, % of SPD1 |
| `DSP2` | `deg_cap2_pct` | INT | 20–100 | 50 | 5 | Cap for a lost 45° sensor or HR+HL, % of SPD1 |
| `DSP3` | `deg_cap3_pct` | INT | 20–100 | 40 | 5 | Cap (plus forced blocked) for a lost front or a non-critical pair, % of SPD1 |
| `TRM` | `tof_restart_mode` | U8 | 0–1 | 0 | 1 | Automatic single-sensor restart: 0 full calibration, 1 fast (stored SPADs, verified) |

- Keys are free: the current list has no `DSP*` or `TRM` [VERIFIED].
- Cross-field rule DSP1 ≥ DSP2 ≥ DSP3, next to the existing ones (`settings_validation.c:120`) [VERIFIED place].
- Why settings: tunable after the floor tests and in the pit without a reflash. Cost: four more knobs. The 20 % lower bound prevents a "0 = never move" setting that would look like a fault.
- Persistence: new fields → `SETTINGS_VERSION` 14 → 15 with a migration that fills the defaults (pattern at `settings.c:31-35`) [VERIFIED].
- Compile-time, not settings: freshness 100 ms, verify 5 samples, back-off ladder, 10 s / 3-round limits, pit timings.

## 11. Verification plan (decision D3)

Levels: **Host** = `make test-host` with fakes (`tests/fakes/`). **SIL** = [[design/2026-12-12 Design — Virtual robot testing]]: M3 brings `sensors.c`, the ToF ray cast and the virtual WDT into SIL; M4 the scenario library, fault kinds and oracles; M7 the same scenarios on HIL timing. **Bench** = wheels up, bench build, `$FI` enabled. **Floor** = with the owner, bench build, foam wall. Data: CSV telemetry with `sst`/`mode`, `$SNSPROF`/`$SNSSTAT`, `$EV`, `$D1`.

| H | Hypothesis | Level and method | Pass |
|---|---|---|---|
| H1 | Caps stop within budget (4.1) | Floor: straight run toward the foam wall at DSP1/2/3 × SPD1 0.60; `$STOP` when the healthy front reads 0.5 m; stop distance from front ToF; 5 runs each. Repeat whenever SPD1 > 0.60 | DSP1 ≤ 0.20 m, DSP2 ≤ 0.10 m, DSP3 ≤ 0.07 m in 5/5; fitted coast a ≥ 0.8 m/s² |
| H2 | The car holds each capped speed | Floor: 3 m runs at each cap, `$DBG:1` | Mean within ±15 % of the cap, no STALL event, speed sd ≤ 0.05 m/s |
| H3 | Reaction latency ≤ t_lat + freshness | Bench: `$FI:TOF=1,off` while driving wheels-up; time from `$EV FI` to `SNS_MODE` and to the ESC change in `$D1` | ≤ 100 ms + 2 ticks, 20/20 |
| H4 | No false detections | Bench 15 min idle soak + 10 floor runs with a healthy array, including a no-target scene (2.4) | 0 quarantines; no-echo never starts a restart |
| H5 | A restart does not starve the healthy five | Bench: `$FI:TOF=i,off`/`on` for each i, 20 cycles, `$SNSPROF` before and after | Healthy `age` max ≤ 100 ms; `over` +0; no WDT reset (`$SYS WDTREF=0`, no BOOT) |
| H6 | Restart times (5.4) | Bench: per-step timestamps, 20 restarts per sensor per mode | Full ≤ 500 ms to valid; fast ≤ 150 ms (with 5.5) |
| H7 | STOP + array restart + resume | Bench: `$FI:TOF=1,off` + `$FI:TOF=4,off` (critical pair) in RUN wheels-up, cleared after 2 s; then held 15 s | Restart in index order (`$EV`), resume ≤ 3 s after the clear; 15 s hold → FAILED_STOP at 10 s |
| H8 | 0x29 collision handled | Host fakes (two at 0x29, a foreign device); bench: the owner unplugs one sensor's VDD 10× while idle | Culprit found; correct UID at the correct address 10/10; never two at one address |
| H9 | Verdict table and caps while driving | Host: `tof_view_build` for 6 singles, 15 pairs, 20 triples. SIL M4: `tof_dead` per single and pair on the oval and the chicane, 20 seeds; new oracle `cap_respected` | Verdicts match 4.3; `no_collision`, `no_motion_while_blind`, `resume_after_fault_s` ≤ 3 s; model speed ≤ cap + 5 % |
| H10 | Substitutes steer acceptably | SIL M4 + floor: `$FI:TOF=i,off` for i = 0, 2, 3, 5 during 3 laps of the home test track | No more wall contacts than the 6/6 baseline; lap time recorded |
| H11 | Buzzer is unambiguous and never truncated | Host: buzzer fake, bursts of 3 events in 100 ms. Bench: every pattern triggered via `$FI`/`$PIT`; the owner names each one blind, also with the motor running | Whole patterns only; owner 10/10 |
| H12 | Fast restart is safe | Experiment 5.5 | Criteria in 5.5 |
| H13 | The pit procedure fits the minute | Bench + floor drills with the owner: run, `$PIT`/encoder hold, lift, put down, wait, place at the start, `$START`; 5 drills. Later: pick-up detector over 10 floor runs with wall hits | Check ≤ 5 s after the car is still; drill ≤ 60 s; heading 0 and turns 0 at start; 0 pick-up false positives |
| H14 | Telemetry encoding | Host: CSV/`$SNS` formatter; JS tests (`esp8266/test/web_ui/`): INACTIVE tiles, map and anti-collision skip non-W, old-format input | All pass; the old UI does not break on the new CSV |
| H15 | "Stuck, help" fires when needed and not otherwise | SIL M4 dead-end and narrow-corridor scenarios (new oracle `help_reported`); floor with the owner: 3 pushes into a wall corner, plus 10 normal runs with routine stuck escapes | On within 1 s of H-a or H-b in 5/5; 0 false reports in the normal runs; recovery behaviour identical with and without the report |

SIL needs two fault kinds that are not in the virtual-robot list (its §7.1): `tof_readdr_29` (silent reset to 0x29) and `tof_flap`; and three oracles: `cap_respected`, `buzzer_pattern`, `pit_cycle`. Until M3/M4 exist, H9 runs at host level only and the caps stay [estimate]. `$FI:TOF` never puts a device at 0x29 (`sensors.c:206, 538`), so H8 needs the fakes or a physical brown-out.

## 12. Risks

- **Substitutes assume walls.** Narrow obstacles in a lost cone are not seen; the caps bound the damage only.
- **Percentage caps scale with SPD1.** Above SPD1 0.60 m/s the budgets break unless H1 is repeated (4.2).
- **Low caps may be uncontrollable** (PID limit cycle near 0.15 m/s); H2 decides DSP3.
- **Concurrent ST API use on two devices** is assumed safe per transfer (H5).
- **Brown-outs of several sensors** point to the power rail (Q1 in [[Open questions]]); log `SNS_COLL`.
- **Re-entry start method and "touch" definition** are not in the notes (section 9, [UNKNOWN]).
- **ESP/RP2350 version skew** during the telemetry change (7.4).
- Hard-coded `WALL_FOLLOW_BIAS` 800 (`control.c:338`) ignores RCW [VERIFIED]; out of scope.

## 13. Open questions for the owner

Answered on 2026-12-12 (second round): start with < 6 sensors (D7), no pit-time gate (D8), stuck reporting only (D9), notes as the rules source (D10), caps and restart mode as settings (D11).

1. **Proposal to review:** encoder long hold as a second manual pit entry (9.1 B); the "stuck, help" parameters (9.3).

Still open from v1 and not covered by the decisions: the resume parameters (5 samples, 300 ms, 10 s, 3 rounds, heading kept) and the detection thresholds. Both are now hypotheses H3, H4 and H7.

Next design step: `interface-designer` for the sensor frame/status API, the CSV/`$SNS`/`$EV`/`$STS:PIT`/`STUCK_HELP` additions, `$PIT` and `$SNSRST`. Then `writing-plans`. Tasks covered: UMB-5, UMB-6, UMB-16. UMB-14 (race settings lock) is a prerequisite for 9.2 step 6.
