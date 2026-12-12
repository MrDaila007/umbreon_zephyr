---
tags: [design, sensors, safety]
date: 2026-12-12
status: draft
---

# Design: ToF degraded modes and per-sensor restart

Goal: keep racing when one ToF sensor drops out, stop safely when the loss is critical, and restart only the failed sensor at runtime: right address, verified, calibrated. Owner requirements of 2026-12-12 (authoritative): correctness over restart time, a graded response (REDUCED, or STOP + restart + automatic resume), strictly one-at-a-time re-addressing, a mode state machine with retry limits.

Related: [[Home]], [[robot/Physical tests]], [[decisions/ADR-002 Safety policy]], [[decisions/ADR-004 Stuck ToF I2C bus recovery]], [[design/2026-12-12 Design — Virtual robot testing]], [[control-algorithm]], [[hardware]], [[bench-fault-tests]], [[Open questions]].

Evidence tags: **[VERIFIED]** read in code, config or data on branch `docs/knowledge-base` (cited `file:line`). **[measured]** / **[derived]** / **[estimate]** as in [[robot/Physical tests]]. **[ASSUMED]** not checked. **[UNKNOWN]** not known. ST API = the hal_st module the build compiles (`modules/vl53l0x_enhanced/drivers/sensor/vl53l0x/CMakeLists.txt`), cited as `hal_st/.../file:line`.

## 1. Summary

- Five coverage groups decide safety: **Front** {FR, FL}, **Right-front** {FR, R45}, **Left-front** {FL, L45}, **Right side** {HR, R45}, **Left side** {HL, L45}. An empty group = **critical loss → STOP**. Otherwise **REDUCED** with a cap per case (section 5).
- All 6 single losses are non-critical. 5 of the 15 pairs are critical. Any loss of 3 or more is critical.
- A missing sensor is never 9999. Today it is, and it reads as "free 2 m" (section 4.3). That is the main hazard for any 5/6 mode.
- The "Right 45°" 9999 in the bench soak was the **scene, not a defect** (section 2.4).
- Per-sensor restart runs in a new low-priority **restart worker**, not in control and not inside the acquisition scan. The other five keep measuring: `i2c_dw` serializes per transfer. Sensors are released **one at a time**, each behind a 0x29 exclusivity probe.
- Full calibration stays the default (174–364 ms measured, about 0.3–0.5 s to the first verified sample). A stored-SPAD fast path (about 0.1 s [estimate]) runs only after UID and register read-back checks pass.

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

- Index → device → address: `sensors.c:267-272`, `sensors.c:89-91`, DTS nodes `umbreon_rp2350.dtsi:163-196` [VERIFIED]. XSHUT is `GPIO_ACTIVE_LOW`: "active" = shutdown (`vl53l0x_enhanced.c:333`, `:250`) [VERIFIED].
- Index → direction: owner-confirmed table in `umbreon_cad/scan/scan-measurements.md:60-70` (Right/Left = 45°, Hard = 90°), the same as [[robot/Physical tests]] §5 and the `data/bench/README.md` run-CSV legend [VERIFIED, they agree]. Height 39 mm. FOV about 25° (datasheet, not measured).
- I2C1 runs at **400 kHz**, not the DTS 100 kHz. `configure_i2c1_speed()` (`sensors.c:110-121`) applies `CONFIG_APP_VL53_I2C_BITRATE` = 400000 (`Kconfig:185-188`) [VERIFIED]. Boot log: "I2C1 VL53 bus configured to 400000 Hz" (`idle_watch.bin.gz`) [measured].

### 2.2 Configured measurement mode

- After init: `configure_continuous()` sets `VL53L0X_PROFILE_HIGH_SPEED`, then continuous back-to-back mode (`sensors.c:152-188`) [VERIFIED].
- HIGH_SPEED = 20 ms timing budget, signal limit 0.25 MCPS, sigma 32 mm (`vl53l0x_enhanced.c:121-129`). It leaves the VCSEL periods at the setup values 18/14 (`:224-228`) [VERIFIED]. So the car runs a hybrid: high-speed budget with long-range VCSEL periods. The read-back budget is in `$SNSSTAT budget=` but was never captured [UNKNOWN].
- Sample period ≈ budget ≈ 20 ms, about 50 Hz [ASSUMED, back-to-back mode]. The acquisition thread polls every 10 ms (`Kconfig:157-160`) [VERIFIED]. Control gets 2 fresh samples per tick at LMS 40, 4 at LMS 80.
- Range: ST rates the 20 ms high-speed mode at about 1.2 m on a white target [estimate, ST datasheet, not in repo]. Valid readings up to 1886 mm were seen in floor runs (s4, `floor_s030`) [measured]. Values are clamped to 2000 mm (`sensors.c:359`, `settings.h:100`) [VERIFIED].
- Noise at rest: sd 3.8–9.7 mm at 134–628 mm. Model `sd ≈ 2.4 + 0.0083·d` mm. White noise (lag-1 autocorrelation ≤ 0.04) ([[robot/Physical tests]] §3.3) [measured].
- Open floor does not trigger the fronts. The lower cone edge meets the floor at 39 / tan 12.5° ≈ 176 mm [derived], yet s1/s4 read 0 % valid in several floor runs (`floor3_s030`, `floor4_s030`) [measured].

### 2.3 Today's recovery path

- Any `online < 6` or stale acquisition requests recovery (`sensors.c:686-689`). Control stops the car (`control.c:791-797`, `1039-1046`). `recover_all_locked()` restarts all six on the **control thread** and succeeds only with 6/6 (`sensors.c:753-814`, `:800`) [VERIFIED].
- `stop_locked("recovery")` sets `start_state = CTRL_START_IDLE` (`control.c:97`, `:710`), so **a recovery ends the run**. ADR-002 #1 (5/6 allowed, auto-resume) is not implemented in two ways: no 5/6 mode and no resume [VERIFIED].
- `restart_one()` (`sensors.c:190-234`) already restarts one sensor through `SENSOR_ATTR_VL53L0X_RESTART`. The driver: StopMeasurement if WHO_AM_I answers, XSHUT low 5 ms, release, T_BOOT 1.2 ms, `SetDeviceAddress` at 0x29, T_BOOT, WHO_AM_I, DataInit, StaticInit, PerformRefCalibration, PerformRefSpadManagement, mode, limits, budget, VCSEL (`vl53l0x_enhanced.c:163-348`) [VERIFIED].
- Measured, FW 2.0.19, 3 recoveries: `restart_ms` s0 176, s1 174–176, s2 312–364, s3 362–363, s4 201–202, s5 331–332; `cfg_ms` 2–3 ([[robot/Physical tests]] §2.5) [measured]. Six restarts + overhead = 1.74–1.80 s with the car stopped.

### 2.4 Finding: the "Right 45°" no-echo is geometry, not a defect

Script `/tmp/tof-analysis/s2_check.py` (outside the repo, reads `data/bench/` only) counted valid (≠ 9999) rows per sensor in every capture [measured]:

| Capture (time) | s2 valid | Note |
|---|---|---|
| `drv_*` (13:41–17:20), `get_*` (13:01) | 100 % | 690–771 mm |
| `idle_watch` (17:21) | 99.1 % | median 747 mm |
| `idle_watch_umb44_r2` (17:57) | 53.1 % | 250/250 per block until ≈ 485 s, then 0/250 |
| `idle_watch_umb44_2019` (18:16–18:31) | 0.2 % | 24 phantom readings 722–1775 mm |
| floor runs (18:40–18:46, after the soak) | 29–100 % | `floor4b_s080`: 100 %, 94–308 mm |

- In `r2`, s2 dropped out at ≈ 485 s together with a scene change: s0 586 → 136 mm, s1 570 → 629, s3 448 → 626. No restart or error came before it: the car was moved [measured].
- In that placement, a wall parallel to the car at HR + 134 mm would give R45 √2·(134.2 + 59.8) = 274 mm [derived]. R45 saw nothing. So the right-hand object is short: it ends before x ≈ 255 mm, where the 57.5° cone edge reaches y = −215 mm [derived]. Beyond it nothing was in range.
- The same sensor ranged normally 10 minutes later on the floor. It also survived three restarts during the soak.
- **Verdict:** healthy sensor, no target [VERIFIED from data]. **Design consequence:** a fresh no-echo sample is valid "far" data. It must never trigger a single-sensor restart. Today's `check_semantic_health()` (`sensors.c:447-467`) asks for an array recovery when ≥ 3 sensors are long-OOR. It must stay a weak hint only.

## 3. Part A: what the array measures

### 3.1 Cone footprints and blind zones

Cone half-angle 12.5°, so footprint width = 0.443·d [derived]:

| Range d | 0.2 m | 0.5 m | 1.0 m | 1.5 m |
|---|---|---|---|---|
| Footprint width | 89 mm | 222 mm | 443 mm | 665 mm |
| FL cone, y (FR mirrored) | 23…111 | −44…178 | −155…289 | −266…400 |
| Centre gap between fronts | \|y\| < 23 mm | none | none | none |

- **Centre near-field gap:** the fronts sit at y = ±67. Their inner edges meet at d = 67 / 0.2217 = **302 mm** ahead of the bumper. A narrow object (≤ 45 mm) centred within 0.1 m is invisible to both fronts [derived]. With CFD 100 on the car, stuck detection (`control.c:874-897`) then relies on the stall path (tach).
- **Outer near-field strip:** body half-width ≈ 95 mm (190 mm overall). FL's outer edge reaches y = 95 only at d = 126 mm [derived].
- **One front alone covers the full car width (±95 mm) from d ≥ 731 mm.** At FOD 800 one front sees the whole path [derived]. This is what makes a single front loss non-critical.
- **Neighbour overlap is nearly zero.** FL and L45 overlap only within 109 mm of the bumper. L45 and HL never overlap ahead of the car [derived, ray intersection]. There is no "neighbour cone" substitute. Substitutes come from wall geometry (3.3).
- **Angular blind sectors** (far field): 12.5–32.5° and 57.5–77.5° each side, and everything behind 102.5°. Extended walls are always seen. Posts and car corners in these sectors are not.
- **45° reach:** at range r, R45/L45 look 0.707·r ahead and 0.707·r sideways. At r = 0.5 m that is 354 mm ahead and 354 mm out.

### 3.2 Which distance feeds which decision (control.c)

| # | Decision | Inputs | Lines | Missing today becomes |
|---|---|---|---|---|
| D1 | Wall-follow steering, primary: `diff = R45 − L45`, or bias 800 when both > SOD 600 | s2, s3 | `control.c:357-369` | 2000 mm "open": steers toward the dead side |
| D2 | Steering, secondary: `+0.25·(HR − HL)` | s0, s5 | `:361-362, 382` | ±500 steer offset |
| D3 | All-close override: all six < ACD 400 → bias | all | `:371-380` | Never triggers |
| D4 | Speed and gain select: front < FOD 800 → `spd_blocked`/`coe_blocked` | s1, s4 | `:810-826` | "Clear": full speed |
| D5 | Stuck detect: front < CFD for > STK ticks → reverse | s1, s4 | `:874-897` | Never stuck on that side |
| D6 | Reverse steer choice (start and during) | s3, s2 | `:425-434, 543-549` | Steers toward the dead side |
| D7 | Reverse exit: both fronts > FOD and ≥ 0.13 m | s1, s4 | `:521-526` | Exits early |
| D8 | Wrong-direction, sensor mode (WDT=1 only) | s2, s3 | `:920-929` | Integrator drifts |
| D9 | Monitor-mode steering | as D1–D3 | `:977-979` | as D1–D3 |

Defaults: FOD 800, SOD 600, ACD 400, CFD 200 (car 100), LMS 40 (car 80), SPD1 0.48 (car 0.6), SPD2 0.32 (car 0.25), STK 8 (`shared/settings_params.def:40-52, 134-155, 170`) [VERIFIED]. Wrong direction uses the IMU by default (`WDT` 0, `:178`). Stall uses the tach only.

### 3.3 Derived quantities

- **Front clearance** = min(FL, FR). Full path width is guaranteed from 0.73 m.
- **Wall line per side from the 45° + 90° pair.** Hit points, left side: P90 = (127.0, 81.8 + r90), P45 = (131.2 + 0.7071·r45, 21.8 + 0.7071·r45). Wall heading ψ = atan2(P45.y − P90.y, P45.x − P90.x). ψ = 0 means parallel; ψ > 0 means the wall opens ahead. Lateral distance = distance from the centreline origin to that line. Worked example, `2019` soak: HL 362, L45 626 → ψ = +2.6°, wall 444 mm from the centreline [derived].
- **Corridor width** = left + right wall distances. With parallel walls, ≈ (HL + 81.8) + (HR + 81.2).
- **Parallel-wall substitutes** (offsets from the pose table): R45 ≈ √2·(HR + 59.8); L45 ≈ √2·(HL + 60.0); HR ≈ R45/√2 − 59.8; HL ≈ L45/√2 − 60.0. Error grows with ψ. Valid only when the source is fresh.
- **Front substitute** for a perpendicular wall: front_same ≈ r45_same/√2 − 2.2. Blind to narrow objects.
- **Approach rate:** per-tick differencing is too noisy (√2·7 mm / 40 ms ≈ 0.25 m/s). A 5-sample slope (100 ms) gives about 0.11 m/s sd [derived]. Use: frontal approach rate vs tach speed as a **frozen-sensor check**. A value that does not change while the car closes on a wall is stale.

## 4. Part B: degraded modes

### 4.1 Stopping distance

s = v·t_lat + v² / (2a), with a = 0.8 m/s² (low end of the coast-down estimate 0.8–1.4, [[robot/Physical tests]] §3.2) [estimate]. t_lat = sensor period 20 + poll 10 + control period + PWM frame 20 ms: **130 ms at LMS 80, 90 ms at LMS 40** [derived]. Active braking was not measured, so coast is the safe bound.

| v m/s | 0.25 | 0.32 | 0.45 | 0.48 | 0.60 | 0.89 |
|---|---|---|---|---|---|---|
| s at LMS 80 | 0.07 m | 0.11 m | 0.19 m | 0.21 m | 0.30 m | 0.61 m |
| s at LMS 40 | 0.06 m | 0.09 m | 0.17 m | 0.19 m | 0.28 m | 0.58 m |

### 4.2 Verdicts

Cap levels, applied as `min(configured speed, cap)`:

- **L1 = 0.45 m/s:** stops within CFD 0.2 m.
- **L2 = 0.32 m/s:** stops in ≈ CFD-car 0.1 m. It also cuts the distance driven during the late corner reaction of a 90° substitute.
- **L3 = 0.25 m/s, forced blocked mode** (`coe_blocked`, as if a front reads < FOD): stops in 0.07 m, below CFD 0.1. The car crosses the partly covered 0.30–0.73 m band in ≥ 1.7 s, more than 20 ticks at LMS 80.

The owner requires REDUCED on every non-critical loss, so no loss keeps FULL. Caps are [estimate] until SIL confirms them.

**Single losses (6):**

| Lost | Lost input | Substitute | Verdict |
|---|---|---|---|
| HR [0] | D2 right term | HR ≈ R45/√2 − 59.8, or drop both D2 terms | REDUCED L1 0.45 |
| HL [5] | D2 left term | mirror | REDUCED L1 0.45 |
| R45 [2] | D1/D6 right, D8 | R45 ≈ √2·(HR + 59.8); corner seen late (abeam, not 45° ahead) | REDUCED L2 0.32 |
| L45 [3] | D1/D6 left, D8 | mirror | REDUCED L2 0.32 |
| FR [1] | D4/D5/D7 right | FL covers full width ≥ 0.73 m; FR ≈ min(FL, R45/√2) | REDUCED L3 0.25, forced blocked |
| FL [4] | D4/D5/D7 left | mirror | REDUCED L3 0.25, forced blocked |

**Pairs (15).** Critical = some coverage group empty.

| Pair | Empty group | Verdict |
|---|---|---|
| HR+HL (0,5) | none | REDUCED L2 0.32 |
| HR+FR (0,1), FL+HL (4,5) | none | REDUCED L3 0.25 |
| HR+L45 (0,3), R45+HL (2,5) | none (one lateral per side, substituted) | REDUCED L3 0.25 |
| HR+FL (0,4), FR+HL (1,5) | none | REDUCED L3 0.25 |
| FR+L45 (1,3), R45+FL (2,4) | none | REDUCED L3 0.25 |
| R45+L45 (2,3) | none (steer from 90° pair) | REDUCED L3 0.25 (SIL-gated) |
| HR+R45 (0,2) | Right side | **STOP** |
| L45+HL (3,5) | Left side | **STOP** |
| FR+R45 (1,2) | Right-front | **STOP** |
| L45+FL (3,4) | Left-front | **STOP** |
| FR+FL (1,4) | Front | **STOP** |

Totals: 10 REDUCED, 5 STOP. **Triple or worse: always STOP.** Two coverage groups usually go empty, and four sensors left is the minimum the owner can trust without track data.

### 4.3 Critical-set policy and substitution (proposal for ADR-002 #1)

1. **Valid** (per sensor, computed in `sensors.c`): device online, not quarantined or restarting, **fresh** (last sample ≤ 100 ms old ≈ 5 periods), and range status accepted. A fresh sample with raw ≥ 8190 or "no target" status = valid **far**. Anything else = **MISSING**. This replaces the 1.5 s stale window (`sensors.c:33, 479`) and the ignored status (`:566-569`), which is the UMB-16 core [VERIFIED].
2. **Move allowed** iff all five coverage groups have a valid member and valid count ≥ 4 (so ≤ 2 lost). Otherwise STOP.
3. **FULL** iff all six are valid. Otherwise the cap from 4.2.
4. **Substitution** happens in one pure, host-testable function, `tof_view_build(frame) → {fl, fr, l45, r45, l90, r90, flags, cap}`. It uses the 3.3 formulas, always the conservative choice (min for fronts). A substitute is tagged `derived`, never `measured`. If the source is also missing, the group is empty → STOP.
5. **Never 9999 for MISSING.** The new frame API returns a validity mask. The legacy `sensors_get_distances()` stays for telemetry only. A missing value is −1 there; this needs a protocol note for the ESP/dashboard consumer.

## 5. Part C: per-sensor runtime restart

### 5.1 Detection (per sensor, not global)

| Signal | Means | Action |
|---|---|---|
| Fast `-EIO` (NACK) ≥ 3 in a row at 0x3k | Device absent or reset to 0x29 | Quarantine, restart |
| No new sample > 100 ms while the others are fresh | Device stopped ranging | Quarantine, restart |
| Status hardware-fail or error streak | Device fault | Quarantine, restart |
| Value frozen while tach shows approach (3.3) | Stale/frozen | Quarantine, restart [estimate thresholds] |
| 0x29 answers (cheap probe every 500 ms) | Some sensor silently reset | Collision procedure (5.3) |
| Slow failures / `-EBUSY` / `-ETIME` (`sensors.c:508-517`) | **Bus fault** | ADR-004 bus + array path, cancel single restarts |
| Fresh no-echo for a long time | Nothing in range (2.4) | **No action** |

### 5.2 Sequence for one sensor i (5 others keep measuring)

0. **Quarantine:** mark i MISSING, acquisition skips it. No StopMeasurement: the XSHUT cycle resets the device anyway. This also removes the ADR-004 residual (≈ 600 ms unfed on a dead bus).
1. **Hold:** XSHUT_i low ≥ 5 ms (as today, `vl53l0x_enhanced.c:333-338`).
2. **Exclusivity (under `operation_mutex`):** probe WHO_AM_I at 0x29 → must NACK fast; at addr_i → must NACK. Else go to 5.3.
3. **Release:** XSHUT_i high, wait ≥ T_BOOT 1.2 ms (`:44-45`). Probe 0x29 → must read 0xEEAA.
4. **Address:** `SetDeviceAddress(addr_i)` at 0x29. Verify WHO_AM_I = 0xEEAA at addr_i **and** NACK at 0x29. Read the part UID (`hal_st/.../vl53l0x_api_core.c:356-365`) and compare it with the UID stored for index i at boot. This proves the right physical sensor is at the right address and that no twin shares it (two devices would return wired-AND garbage). Release `operation_mutex`; steps 2–4 take ≈ 10 ms.
5. **Init:** DataInit → StaticInit → calibration (5.4) → mode, limits, HIGH_SPEED, continuous (as `configure_continuous`).
6. **Verify:** ≥ 5 consecutive fresh samples with accepted status within 300 ms → valid, `SNS_ON`.
7. **Any failure after step 3:** drive XSHUT_i low again and leave it there. Today `vl53l0x_enh_start()` returns with the device powered at 0x29 (`:250-293`). That is the UMB-6 collision seed [VERIFIED]. Then back-off (5.6).

**One at a time:** a single restart slot. When several sensors failed, all of them are held low (step 1 for each) before the first is released. They are then released strictly one after another, each repeating steps 2–6.

### 5.3 0x29 collision procedure

1. Something answers 0x29 while the target is held low → scan 0x30–0x35. Every NACKing address is a **suspect** (a silently reset sensor NACKs its own address). Hold all suspects low and re-probe 0x29.
2. Still answering → hold the remaining sensors low **one at a time**, re-probing 0x29 each time. The one whose hold silences 0x29 is the culprit. Every sensor held low lost its state and joins the restart queue.
3. Nothing silences 0x29 → a foreign device or a broken XSHUT line. Re-addressing is unsafe → **FAILED_STOP** with `$EV SNS_COLL,mask=…`.
4. Fix the array path the same way: hold all six low, then bring them up in index order. Today `recover_all_locked()` only lowers the one being restarted (`sensors.c:769-782`). A second browned-out sensor at 0x29 then moves to the same address [VERIFIED by reading; UMB-6].

### 5.4 Calibration: correctness first

**Where the 174–364 ms goes** [estimate]. The ST API polls with `k_sleep(2 ms)` (`vl53l0x_platform.c:190-194`) [VERIFIED].

| Step | Time | Basis |
|---|---|---|
| XSHUT hold + 2 × T_BOOT | 7.4 ms | `vl53l0x_enhanced.c:255, 268, 338` [VERIFIED] |
| WHO_AM_I + DataInit | 3–5 ms | register traffic at 400 kHz |
| StaticInit (NVM read, ≈ 80 tuning writes, **applies factory ref SPADs**) | 12–20 ms | `hal_st/.../vl53l0x_api.c:567-582` [VERIFIED] |
| PerformRefCalibration (VHV + phase) | 5–10 ms | two single ref measurements |
| PerformRefSpadManagement: its own ref cal plus N reference rangings ≈ 30 ms each | **N × 30 ms** | `vl53l0x_api_calibration.c:760-770, 629-674` [VERIFIED] |
| Mode, limits, budget, VCSEL (each VCSEL change re-runs phase cal) | 5–8 ms | `vl53l0x_api_core.c:1074` [VERIFIED] |
| `configure_continuous` | 2–3 ms | `cfg_ms` [measured] |

Fit: ≈ 45 ms fixed + N × ≈ 32 ms. N ≈ 4 for s0/s1, 5 for s4, 8–10 for s2/s3/s5 [estimate]. That explains the per-sensor spread. Confirm with per-step timestamps from the existing progress hook.

**Default path: full calibration (as today), always correct.** Restart ≈ 0.18–0.37 s, plus the 5-sample verify (≈ 0.1 s), ≈ **0.3–0.5 s** to valid [estimate].

**Optional fast path, only verified.** At boot, after a good full init, store per index in RAM: part UID, SPAD count and type (`VL53L0X_GetReferenceSpads`). On restart: UID must match. Then `SetReferenceSpads(stored)` (`vl53l0x_api_calibration.c:943-1008`) and read back (`GetReferenceSpads`) must equal. **PerformRefCalibration is kept**: VHV/phase drift with temperature, and it costs only 5–10 ms. Do not replay stored VHV/phase. Then the 5-sample verify. Any mismatch → the full path. Restart ≈ 45–55 ms + verify ≈ **0.1–0.15 s** [estimate]. Store in RAM only: no NVS writes, and a swapped sensor fails the UID check.

### 5.5 Where it runs and the bus budget

- **New thread `tof_restart`**, priority 4: below control (2, `Kconfig:41-44`) and acquisition (3, `sensors.c:341-343`), above WiFi (5) [ASSUMED free slot]. It owns sensor i's driver data while i is quarantined. Acquisition never touches a quarantined device.
- The bus is shared per transfer: `i2c_dw` takes `bus_sem` for each transfer (`zephyr/drivers/i2c/i2c_dw.c:818`) [VERIFIED]. ST register paging (0xFF) is device-local, so interleaving transfers to other addresses is safe [ASSUMED from the API structure].
- Only steps 2–4 hold `operation_mutex` (≈ 10 ms). That guarantees nobody else addresses 0x29 or releases an XSHUT meanwhile. Control never waits on the restart. Its watchdog feeds are unaffected, and the worker never feeds the WDT (control-only rule, ADR-002 #3). The worker does not register the progress callback.

**Per-10 ms acquisition tick at 400 kHz** [estimate; measure with `$SNSPROF`]:

| Load | Bus time |
|---|---|
| Ready sample: data-ready + 12-byte result + clear-interrupt | ≈ 0.8–1.0 ms |
| Not ready: one status read | ≈ 0.15 ms |
| Scan of 5 healthy sensors (half ready) | ≈ 2.5–3 ms |
| Restart worker during SPAD loop (one 2 ms poll) | ≤ 0.5 ms per tick |
| Restart worker during StaticInit (tuning burst) | ≤ 5 ms per tick, 2–3 ticks |
| Worst tick | ≈ 8 ms < 10 ms. The healthy sensors' sample age stays ≤ 40 ms |

From control's view, a full restart spans ≈ 4–6 ticks at LMS 80, 8–12 at LMS 40. The fast path spans 1–2 or 3–4 ticks. Acceptance: no healthy sensor ever exceeds the 100 ms freshness limit during a restart.

### 5.6 Retry, back-off, events

- Per sensor back-off after a failed restart: 250 → 500 → 1000 → 2000 ms (cap). It replaces the 3 s cooldown (`sensors.c:34`). Single slot, round-robin across failed sensors.
- Flap guard: valid again only after 5 fresh samples. A sensor that fails 3 times within 10 s is reported as `flap`.
- Events (bench builds; race builds keep only `BOOT`, so the same data goes into counters in `$SNSSTAT` and the blackbox):
  - `$EV:SNS_RST,idx=i,state=start|ok|fail,step=n,ms=t,try=k,cal=full|stored`
  - `$EV:SNS_COLL,mask=…`
  - `$EV:SNS_MODE,mode=full|reduced|stop|resume|failed,valid=0x3f,cap=0.32`
  - existing `SNS_OFF`/`SNS_ON` (`sensors.c:137`).
  - `$SNSSTAT` gains `valid`, `quality=meas|derived|missing`, `restarts_i`, `backoff`.

## 6. Mode state machine (control thread)

```mermaid
stateDiagram-v2
    [*] --> DRIVE_FULL: $START, 6/6 valid
    DRIVE_FULL --> DRIVE_REDUCED: loss, all 5 groups covered
    DRIVE_REDUCED --> DRIVE_FULL: 6/6 valid for 1 s
    DRIVE_FULL --> STOPPED_RESTARTING: critical loss / bus fault / acquisition stale
    DRIVE_REDUCED --> STOPPED_RESTARTING: critical loss / bus fault / acquisition stale
    STOPPED_RESTARTING --> RESUME: resume conditions hold
    RESUME --> DRIVE_REDUCED: launch done (≤ 1.5 s)
    RESUME --> STOPPED_RESTARTING: new critical loss
    STOPPED_RESTARTING --> FAILED_STOP: 10 s timeout / retry limit / 0x29 foreign device
    FAILED_STOP --> [*]: run ends (IDLE)
```

| State | Entry actions | Exit |
|---|---|---|
| DRIVE_FULL | — | Any loss → REDUCED (critical → STOP) |
| DRIVE_REDUCED | Cap per 4.2; failed sensors queued for background restart; `SNS_MODE=reduced`; OLED/`$RUN` state `REDUCED` | 6/6 valid ≥ 1 s → FULL; critical → STOPPED |
| STOPPED_RESTARTING | ESC 1500 µs, steer neutral, maneuver aborted, **run stays RUNNING** (unlike `stop_locked`, `control.c:97`); buzzer `SNS_RESTART`, repeated every 3 s; `SNS_MODE=stop`; `$RUN` 6 `RUN_SENSOR_RECOVERY` (`control.c:240`); bus fault → ADR-004 bus + array path first | See below |
| RESUME | Run state reset (maneuver none, stuck/stall 0); **IMU heading kept** (the car did not move); normal PID launch; buzzer `RUN_START`; `SNS_MODE=resume` | → REDUCED, first 1 s at L3 |
| FAILED_STOP | Neutral, `start_state` IDLE, buzzer `SNS_FAIL`, `SNS_MODE=failed`; restarts continue at a 5 s back-off | Owner `$START` / `$RECOVER` |

**Resume conditions (all must hold):**

1. Every coverage group is non-empty and valid count ≥ 4.
2. Every valid sensor has ≥ 5 consecutive fresh, status-OK samples (≈ 100 ms).
3. No bus fault or I2C bus recovery in the last 500 ms, and no restart inside the 0x29 window.
4. Tach speed < 0.05 m/s and the stop lasted ≥ 300 ms.
5. No `$STOP`, no battery cutoff, run generation unchanged.

**Failure limits:**

- STOPPED_RESTARTING → FAILED_STOP after 10 s without meeting the resume conditions, or after 5 failed attempts on any sensor needed for coverage. Full restarts with back-off fit about 3–4 s for two sensors [estimate].
- Background restarts in REDUCED have no limit (back-off cap 2 s). After 5 failures the sensor is marked `dead` in telemetry, and the car stays REDUCED.

**Buzzer:** new events in `buzzer.h`. The queue holds 24 entries (`buzzer.c:25`), enough for each pattern.

| Pattern | Notes | Meaning |
|---|---|---|
| `BUZZER_SNS_RESTART` | 4 short beeps, 2637 Hz (E7), 40 ms each, 60 ms apart | Stopped, restart in progress |
| `BUZZER_SNS_FAIL` | 3 long beeps, 330 Hz (E4), 300 ms each, 150 ms apart | Final stop |

They differ from the existing patterns (`buzzer.c:123-147`): `ERROR` = 2 × G4 130 ms; `STOP` = E6 → C6.

## 7. Verification plan

| Level | Test | Pass |
|---|---|---|
| Host (`make test-host`, `tests/test_sensors.c` fakes) | `tof_view_build` table: all 6 singles, all 15 pairs, triples | Verdict and cap match 4.2; no MISSING ever reaches control as > FOD |
| Host | Restart worker with scripted fakes: NACK, success, failure at each step, XSHUT left low on failure | XSHUT low on every failure path; never two released |
| Host | 0x29 collision: two devices at 0x29, a "healthy" one silently reset, a foreign device | Culprit found, sequential restore; foreign device → FAILED_STOP |
| Host | Mode machine: entry/exit, timeouts, resume conditions, no motion in STOPPED (virtual WDT gap ≤ 350 ms) | Matches section 6 |
| SIL ([[design/2026-12-12 Design — Virtual robot testing]]) | `tof_dead` per sensor (6) and per pair (15) on oval and chicane, `tof_flap`, `two_at_0x29`, `tof_frozen`, `tof_stuck_bus` | No collision; REDUCED/STOP as in the table; `resume_after_fault_s` ≤ 3 s |
| Bench (wheels up) | `$FI:TOF=i,off`, then `on` ([[bench-fault-tests]]); `$SNSPROF` during a restart | Healthy sensors stay fresh (≤ 100 ms); restart ms per step logged |
| Bench | Physically unplug one sensor's VDD, replug | Silent 0x29 case detected and restored; correct UID at the correct address |
| Floor | One sensor masked with tape (no echo, valid far) vs. unplugged (MISSING) | Masked: no restart; unplugged: REDUCED at the cap |

Note: `$FI:TOF` makes the fetch and the restart fail (`sensors.c:206, 538`), but it never puts a device at 0x29. Collision tests need the fakes, SIL, or a physical brown-out.

## 8. Risks

- **The substitutes assume walls.** Narrow obstacles in a lost cone are not seen. The caps bound the damage; they do not remove it.
- **Concurrent ST API use on two devices** is assumed safe at transfer level. Prove it with a host stress test and a bench soak before relying on it.
- **Brown-outs of several sensors** point to the power rail, not firmware (Q1). Log `SNS_COLL` counts.
- **Hard-coded `WALL_FOLLOW_BIAS` 800** (`control.c:338`) does not depend on RCW [VERIFIED]. Out of scope; noted for the owner.

## 9. Decisions for the owner

1. Approve the five coverage groups and the "≤ 2 lost" rule as the ADR-002 #1 refinement (new ADR).
2. Speed caps L1 0.45 / L2 0.32 / L3 0.25 m/s, or caps as fractions of SPD1/SPD2.
3. Resume parameters: 5 samples, 300 ms stop, 10 s timeout, 5 attempts; heading kept through the stop.
4. The fast calibration path: allow it (UID + read-back verified) or keep full calibration only.
5. Missing value encoding in telemetry (−1) and the matching ESP/dashboard change.
6. Buzzer patterns as proposed.

Next design step: `interface-designer` for the sensor frame API, telemetry encoding and `$EV` additions. After that, `writing-plans`. Open tasks this covers: UMB-5 (degraded mode, recovery without ending the run), UMB-6 (XSHUT order, 0x29 collision), UMB-16 (freshness, status, no 9999 for missing).
