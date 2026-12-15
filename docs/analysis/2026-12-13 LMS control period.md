---
tags: [analysis]
date: 2026-12-13
task: UMB-59
status: draft-v1
---

# LMS control period: 40 ms or 80 ms (UMB-59)

Question: run the control loop at the code default LMS 40 ms or at the 80 ms now in the car's NVS (set by the owner without analysis). Read-only analysis of code, docs and bench data. No hardware, build or flash was used. Tags: **[VERIFIED]** read from code/data, **[derived]** computed from verified values, **[ASSUMED]** judgement, **[UNKNOWN]** no evidence.

Related: [[robot/Physical tests]], [[design/2026-12-12 Design — ToF degraded modes and per-sensor restart]], [[decisions/ADR-005 ToF degraded operation]], [[decisions/ADR-003 Launch tuning defaults]], [[control-algorithm]], [[tuning-guide]].

## Summary

- Speed control gains nothing from 40 ms. The tachometer gives a new reading only once per 94.2 mm of travel (188 ms at 0.5 m/s), and the loop is already faster than that at 80 ms. A discrete model gives the same step response at 40 and 80 ms.
- 40 ms cuts sensor-to-command latency by 20 ms (mean) and 40 ms (worst case): 24 mm less stopping distance at 0.6 m/s (-8 %).
- Cost of 40 ms: twice the telemetry per second, a tick body that is 28 % (median) to 48 % (worst) of the period on bench builds, and several tick-count settings that need rescaling. The first one is a real trap: `STL` 50 ticks would be 2.04 s, and the longest measured launch to first motion is 2.0 s.
- Recommendation: **LMS 40, with `STL` doubled and a bench gate on tick time first**. Keep 80 as the fallback. Details in section 6.

## 1. Latency, sensor sample to command

Chain [VERIFIED in code unless noted]:

| Stage | Source | Mean | Worst |
|---|---|---|---|
| ToF measurement (budget 20 ms, back-to-back) | `Kconfig` APP_SENSOR_POLL_INTERVAL_MS help: "20 ms optical timing budget" | 10 ms | 20 ms (+2 ms overhead [ASSUMED]) |
| Acquisition poll, all 6 sensors sequentially, then snapshot publish | `sensors.c:acquire_once`, `acquisition_delay_ms`. `$SNSPROF` 2026-12-12: 155 468 scans in 1803 s = one per 11.6 ms, mean scan 2.5 ms | 5.7 ms | 11.6 ms |
| Wait for control tick | `control.c:control_thread`, `sensors_get_distances` copies the published snapshot | **T/2** | **T** |
| Logic + PID + PWM write in the same tick | `control.c:work`, `car_pid_control` | about 1 ms [ASSUMED] | 2 ms [ASSUMED] |
| PWM frame (50 Hz) until the new width is output, plus pulse length decode | `car.c`, `prj`/dts PWM 50 Hz, pulse 0.7-2.3 ms | 10 + 1.5 ms | 20 + 1.5 ms |

| LMS | Mean latency | Worst latency | Design doc t_lat (sum of maxima) |
|---|---|---|---|
| 40 ms | **48 ms** | **94 ms** | 90 ms |
| 80 ms | **68 ms** | **134 ms** | 130 ms |

Tick jitter is extra: D1 interval 72..88 ms at LMS 80 (369 floor rows, [[robot/Physical tests]] §1) [VERIFIED]. Mechanical delay (servo transit, motor response, tau 0.27 s) is not included and is the same for both.

Distance travelled during the latency [derived]:

| v m/s | 40 ms mean / worst | 80 ms mean / worst | Saving at 40 (mean / worst) |
|---|---|---|---|
| 0.25 | 12 / 24 mm | 17 / 34 mm | 5 / 10 mm |
| 0.48 | 23 / 45 mm | 33 / 64 mm | 10 / 19 mm |
| 0.60 | 29 / 56 mm | 41 / 80 mm | 12 / 24 mm |
| 0.80 | 38 / 75 mm | 54 / 107 mm | 16 / 32 mm |

Stopping distance s = v t_lat + v²/(2a), a = 0.8 m/s² (coast-down 0.8-1.4, [[robot/Physical tests]] §3.2 [estimate]), t_lat = 90 / 130 ms as in the design doc [derived]:

| v m/s | s at 80 ms | s at 40 ms | Saving |
|---|---|---|---|
| 0.25 | 72 mm | 62 mm | 10 mm |
| 0.48 | 206 mm | 187 mm | 19 mm |
| 0.60 | 303 mm | 279 mm | 24 mm |
| 0.80 | 504 mm | 472 mm | 32 mm |

ADR-005 caps (design §4.2, SPD1 0.60) [derived]:

| Cap | v | s at 80 ms (design) | s at 40 ms | Budget | Margin at 80 / 40 |
|---|---|---|---|---|---|
| DSP1 75 % | 0.45 | 185 mm | 167 mm | B1 200 mm | 15 / 33 mm |
| DSP2 50 % | 0.30 | 95 mm | 83 mm | B2 100 mm | 5 / 17 mm |
| DSP3 40 % | 0.24 | 67 mm | 58 mm | B3 70 mm | 3 / 12 mm |

The caps were derived at 130 ms, so they stay valid at 40 ms with more margin. At 80 ms the B2 and B3 margins are 3-5 mm, inside the error of a = 0.8 [ASSUMED]. If LMS becomes 50 or 60 the caps hold with t_lat 100 / 110 ms; no re-derivation is needed for any LMS <= 80.

## 2. Control quality

### Tachometer resolution and the PID

`CONFIG_APP_CONTROL_INSTANT_TACHOMETER=y` by default [VERIFIED, `Kconfig`]. The PID measurement is `taho_peek_pid_speed`: the last pulse interval, aged by the time since the pulse (`tachometer.c:pulse_speed`), then an EMA 0.7/0.3 per tick (`car.c`). One pulse = 94.2 mm [VERIFIED, ENH 2, WDM 0.06].

| v m/s | Pulse interval | Ticks per pulse at 40 / 80 ms | New info rate |
|---|---|---|---|
| 0.25 | 377 ms | 9.4 / 4.7 | 2.7 Hz |
| 0.48 | 196 ms | 4.9 / 2.5 | 5.1 Hz |
| 0.60 | 157 ms | 3.9 / 2.0 | 6.4 Hz |
| 0.80 | 118 ms | 2.9 / 1.5 | 8.5 Hz |

- Most ticks see no new pulse at either LMS (40 ms: 3 of 4 at 0.6 m/s). Between pulses the reading is held and then decays with age, so the PID is not fed zeros (this is why UMB-40 moved to the interval speed) [VERIFIED].
- The speed information is limited by the tachometer, not by the loop. At 80 ms the loop is faster than the sensor for every v below 1.18 m/s. 40 ms only reduces the reaction delay to a new pulse from 40 to 20 ms on average, against a measurement that already lags by about half a pulse interval (78 ms at 0.6 m/s) [derived].
- Plant tau about 0.27 s [estimate, floor2_s050]. T / tau = 0.15 at 40 ms and 0.30 at 80 ms: both well under 1, so both are fine for a first-order plant [derived].
- Model check [derived, own host script, not in the repo]: linear plant tau 0.27 s, gain 0.018 m/s per µs (floor plateaus in Physical tests §2.3/2.4), pulse-interval measurement with pulses every 94.2 mm, EMA 0.7, step 0.3 to 0.5 m/s with slew 0.85, PI(D) as in `car.c`:

| Gains (KP/KI/KD) | LMS 40 | LMS 60 | LMS 80 | LMS 120 |
|---|---|---|---|---|
| 30 / 45 / 0 (car in FW 2.0.15) | overshoot -3 %, settle 2.88 s | -3 %, 2.90 s | -3 %, 2.84 s | -3 %, 2.84 s |
| 66.4 / 243.5 / 4.16 (code default) | 40 %, 0.84 s | 41 %, 0.80 s | 42 %, 0.84 s | 46 %, 1.28 s |

  Same response at 40, 60 and 80 ms; degradation starts only near 120 ms. The model is linear and ignores static friction, limit cycles and ESC dead zone, so it says "no benefit from 40", not "tuned". Note the default gains overshoot 40 % in the model [ASSUMED plant gain].
- The measured floor limit cycles and launch stalls (Physical tests §2.3, 0.15 m/s cycle in §2.2) were all taken at LMS 80. Nothing in the data shows them depending on LMS.
- Current NVS gains of the car are [UNKNOWN] (last dump: KP 30, KI 45, KD 0 at FW 2.0.15). Code default KD 4.16.

### What depends on dt and what does not

| Item | dt handling | Rescale needed at LMS change |
|---|---|---|
| KP | none (P of the error) | no |
| KI | `integ += err * dt`, dt measured in `car_pid_control` | no (units µs per m/s·s) |
| KD | `-(filtered - prev)/dt` with measured dt, on the EMA output | no formally. The pulse-step spike (KD·dv/dt) doubles in height at 40 ms and is half as long; the total is unchanged [derived]. Check ESC noise if KD > 0 |
| SLW (setpoint slew) | `spd_slew * dt` | no |
| EMA speed filter 0.7/0.3 | per tick | time constant is 0.83 T: 33 ms at 40, 66 ms at 80. Negligible effect |
| KOM, RBM, RDM, LBM, LDM, LFM, BSM, BPS, BFM, kick, timeouts | milliseconds (`k_uptime_get`) | no |
| **STL** 50 | ticks, fires at tick 51 (`stall_time > stall_thresh`) | **yes: 2.04 s at 40, 4.08 s at 80** |
| **STK** 8 | ticks, fires at tick 9 (`stuck_time > stuck_thresh`) | yes if the time matters: 0.36 s at 40, 0.72 s at 80 (tuning-guide says 8 x LMS, actually 9 x LMS) |
| `TAHO_PID_HOLD_TICKS` 3 | ticks | hold of 120 ms at 40, 240 ms at 80. Minor |
| WDT=1 sensor integral (`turns_sensor += (r-l)*speed/1000` per tick) and **WST** -20 | per tick, no dt | yes: accumulates twice as fast per second at 40 ms, so WST must be about doubled |
| WDT=0 IMU integral | `yaw_rate * loop_ms/1000` | no, but it uses nominal LMS, not the measured dt (error on overrun ticks) |
| `turns *= 0.97` per tick (wrong-sign decay) | per tick | decays 0.47/s at 40 ms, 0.68/s at 80 ms. Use 0.985 at 40 for the same decay |
| IMU EMA alpha 0.3 per `imu_update` | per call | filter tau 112 ms at 40, 225 ms at 80. Heading integral uses real dt |
| Run-state `$RUN` and CSV dividers (5 and 5) | ticks | 200 ms at 40, 400 ms at 80. Telemetry rate only |
| `APP_RUN_PROFILING_INTERVAL` 25 | ticks | 1 s at 40, 2 s at 80 |
| Control WDT 500 ms | ms | 12 ticks at 40, 6 at 80 |

**STL trap [derived from VERIFIED data]:** stall counts while the measured speed is below 0.1 m/s and the target is above 0.05 (`control.c:899`). The longest first motion (>= 0.10 m/s) in the floor runs is 1997 ms (`floor4_s030`), first pulse up to 1.52 s [VERIFIED, Physical tests §2.3/2.4]. STL 50 at 40 ms fires at 2.04 s, a 43 ms margin. A slow launch would be misread as a stall and start the reverse maneuver. At 80 ms the margin is 2.1 s. Keep STL in time: **STL 100** at LMS 40 (4.08 s). [ASSUMED] the car's NVS STL is the default 50; check with `$GET`.

## 3. CPU, I2C and WiFi load

### Per-tick cost

No RUNPROF capture exists in the repo (`grep RUNPROF data docs tasks` finds nothing) [VERIFIED]. So the code-side split is [ASSUMED]:

- Snapshot copy under mutex (6 samples), `imu_update` (one MPU-6050 fetch on I2C0 at 400 kHz, about 0.4 ms; ToF is on a separate bus I2C1, so no contention), wall-follow integer math, PID float math, two PWM writes, several `settings_get_copy` struct copies: about 0.5-1.5 ms at 150 MHz [ASSUMED].
- Measured `tick_us` on bench builds, FW 2.0.15-2.0.19: median **11.2 ms** (p5 10.5, p95 11.6), every 5th tick 17.2-19.2 ms (CSV send), first tick 5.6-7.4 ms [VERIFIED, Physical tests §3.1, 1506 rows]. The cause of the 11 ms is [UNKNOWN]: `APP_WIFI_DEBUG_UART_MIRROR` defaults to n (blocking `uart_poll_out` of every line would match the numbers, 115 bytes = 10 ms), but whether the bench build had it, or the debug/D1 path, is not in the data. Needs the RUNPROF split.

| | 40 ms | 80 ms |
|---|---|---|
| Median tick body 11.2 ms | 28 % | 14 % |
| Worst measured 19.2 ms | 48 % | 24 % |
| Estimated race-build body 1.5 ms [ASSUMED] | 4 % | 2 % |

Both fit. On the bench build 40 ms leaves 20-29 ms of slack; sleeping uses `failsafe_sleep_until` and resyncs after an overrun without catch-up bursts [VERIFIED], so an overrun costs one late tick, not a burst.

### Observed overruns

- 2026-12-12 passive log: `$SNSPROF over` 92 to 120 (28 overruns in 155 468 scans = 0.018 %), max 325 ms [VERIFIED]. Those are acquisition scans >= 10 ms, not control ticks. The 325 ms maximum and the control-stream gaps of 1.87-1.97 s are the ToF bus stalls and their recovery (11 in 1803 s). During recovery the car is stopped and control runs `recover_sensors_while_stopped`, so the same gaps appear at any LMS [VERIFIED code, derived].
- D1 interval at LMS 80: 72-88 ms, one 160 ms (missed tick) in 369 rows [VERIFIED]. No D1 data exists at LMS 40.
- Sensor freshness: scan every 11.6 ms, new sample per sensor about every 20-25 ms [ASSUMED from the 20 ms budget]. At 40 ms each tick sees 1-2 new samples per sensor, at 80 ms 3-4 (two or three are discarded). So 40 ms does not outrun the sensors. Going below about 25 ms would.

### WiFi / UART1 telemetry (ESP8266 bridge, 115 200 baud = 11 520 B/s) [VERIFIED baud, `umbreon_rp2350.dtsi`]

Sizes [derived from the format strings]: CSV about 72 B, `$RUN` about 40 B, `$D1` about 125 B, `$D2` about 110 B. TX ring 1024 + 512 B, whole lines dropped when full, `tx_drops` 0 in all runs so far (all at LMS 80).

| Stream | 40 ms | 80 ms |
|---|---|---|
| RUN CSV (every 5 ticks) | 360 B/s (3.1 %) | 180 B/s (1.6 %) |
| `$RUN` (every 5 ticks) | 200 B/s (1.7 %) | 100 B/s (0.9 %) |
| Idle CSV (every tick) | 1800 B/s (16 %) | 900 B/s (8 %) |
| `$DBG:1` D1 every tick | +3125 B/s (27 %) | +1560 B/s (14 %) |
| `$DBG:2` D1 + D2 | +5875 B/s (51 %) | +2940 B/s (26 %) |

Race use (DBG 0): 4.8 % vs 2.5 %, no risk. Bench with `$DBG:2` at 40 ms is half the link plus the ESP8266 hop: not measured, drops possible in bursts [ASSUMED]. The blackbox ring writes 20 B per tick in RAM (about 1 µs) [VERIFIED, `blackbox.c`]; at 40 ms it covers half the time span per entry count.

## 4. Steering

- Wall-follow is stateless: `diff = right45 - left45 (+ bias 800 if both open) + 0.25 (hardR - hardL)`, `steer = diff * COE` (0.28 clear, 0.65 blocked), no filter, no D term, clamp +-1000 [VERIFIED, `control.c:357-384, 826`]. So LMS only changes the sampling and the delay, not the control law.
- Distance per update: 0.6 m/s: 24 mm (40) vs 48 mm (80); 0.8 m/s: 32 vs 64 mm. In a 950-1300 mm corridor that is 40-54 updates per corridor width at 40 ms and 20-27 at 80 ms [derived].
- Lateral loop [derived, small angle, L = 172 mm, 30 deg servo per 1000 units, wheel angle = servo angle [ASSUMED]]: steer gain 0.56 units per mm of offset, natural frequency sqrt(v² k / L) about 0.8 rad/s at 0.6 m/s (period 8 s). Sample rate is 15 to 30 times higher; the extra phase lag from the loop is 0.8 x 0.068 s = 3 deg at 80 and 2 deg at 40. Negligible either way. The loop has no damping term of its own at either LMS.
- Corner entry: the 45 degree sensors see a wall end (corridor 950-1300 mm) at a lookahead of w/2 / tan 45 = 475-650 mm. Worst latency costs 80 mm (80 ms) vs 56 mm (40 ms) at 0.6 m/s, 107 vs 75 mm at 0.8 m/s: 12-17 % vs 8-12 % of that lookahead. The turn itself takes 1 s or more (R about 0.3-0.5 m), so the 24-32 mm difference is a small path error. Car width and exact wall margin are [UNKNOWN] here, so the margin to the wall cannot be stated.
- ToF noise sd 6-10 mm [VERIFIED, Physical tests §3.3] gives sd about 3 steer units (0.3 %) on `diff * 0.28`; the same at either LMS since nothing averages the samples.
- Steering benefit of 40 ms is real but small: about 20 ms earlier on average, 24 mm at 0.6 m/s.

## 5. What is not known

- Control tick time on a race build (RUNPROF never captured) [UNKNOWN].
- Cause of the 11.2 ms bench tick body [UNKNOWN].
- Current NVS values of KP/KI/KD/STL/STK/WST [UNKNOWN] (needs `$GET`).
- Any behaviour at LMS 40 on the car: all measured runs and all floor tuning (ADR-003) are LMS 80 [VERIFIED]. Code default tuning of the doc defaults (SPD1 0.48) was not run on the floor either.
- Real servo/ESC mechanical latency, car width, floor friction.

## 6. Recommendation

**Run LMS 40, but only after the gate below passes; otherwise stay at 80.** Do not use 50 or 60: no benefit shown by the model (same speed response from 40 to 80), no validated anchor, and tick constants would need non-integer rescaling. Reasoning:

1. 40 ms is the code and doc default; the STK/CFD/FOD defaults, the profiling interval and the wifi-protocol "25 Hz" statement all assume it. 80 ms is a deviation that has never been analysed.
2. It buys 20 ms (mean) / 40 ms (worst) latency: -24 mm stopping distance at 0.6 m/s and 12-17 mm more margin on B2/B3, which are only 3-5 mm at 80 ms.
3. It costs nothing in speed control (tachometer limited) and, on estimate, little CPU. The costs are manageable: double telemetry (4.8 % link in race mode), rescale **STL to 100**, and WST about x2 if `WDT=1`.
4. The only blocking risk is tick time on the race build, which is unmeasured. Hence the gate.

Settings to change together with LMS 40: `STL 100`; `STK` 8 stays if the owner wants 0.36 s (default) or 16 to keep 0.72 s [ASSUMED: owner decision]; `WST` x2 and `turns` decay 0.985 only if the wrong-direction sensor mode is used.

## 7. Verification plan

All on the same firmware build and the same settings except LMS (and STL).

**Bench (wheels up, car on a stand), race-equivalent build:**

| Step | Command / action | Pass criterion |
|---|---|---|
| B1 | `$SNSPROF` before and after 10 min idle at LMS 40 | `over` grows by <= 0.05 % of `n`; `max` only in stalls |
| B2 | RUN-mode loop at LMS 40, `$T:RUNPROF` interval 25 ticks (1 s) for >= 10 min, 5 min with `$DBG:0` | worst total tick <= 20 ms (50 % of 40 ms), mean <= 5 ms, no D1 interval above 60 ms outside recovery |
| B3 | Repeat B2 with `$DBG:1` and `$DBG:2` | `tx_drops` unchanged; tick <= 30 ms |
| B4 | `$DRV` speed steps 0.3 / 0.5 / 0.8 at LMS 40 and 80 | ESC sd within +-1 µs of each other (Physical tests §2.2: 1.3-2.6 µs); settling time within +-10 % |
| B5 | Launch from rest 10 times with STL 100 and 50 | no `STALL` event in 10/10 |
| B6 | `$FI:TOF=1,off` while driving wheels up, measure `$EV FI` to ESC change in `$D1` (design H3) | <= 94 ms + 2 ticks at 40; record the 80 ms figure for comparison |

**Floor (owner present, same corridor, same battery state, alternate A/B/A/B at LMS 80 and 40, >= 5 laps each):**

| Metric | Source | Pass criterion for 40 |
|---|---|---|
| Lap time | run timer | not worse than 80 by more than the run-to-run spread |
| Min wall distance per lap | blackbox/CSV min of s0..s5 | not smaller than at 80 |
| Steering oscillation (sd of steer cmd, zero crossings per 10 s) | CSV, D1 | not larger |
| Speed hold (sd of `spd_ctrl` on straights at 0.48 and 0.6) | D1 | not larger |
| Stop test: from 0.6 m/s to a cardboard wall, `$STOP` at a marked line | tape measure, 5 runs per LMS | stop distance at 40 <= at 80, about -24 mm expected |
| `STUCK`, `STALL`, `WRONGDIR` events | `$EV` | not more than at 80; no `STALL` on any launch |
| `tx_drops`, control gaps | D1 | 0 outside ToF recovery |

**Rollback rule:** any bench gate fails, or any floor metric is worse beyond the spread, or a `STALL` appears at launch: set LMS 80 (`$SET:LMS=80`, `$SAVE`), STL 50, and record the numbers here.

## Evidence index

- `shared/settings_params.def` LMS 40, STK 8, STL 50, KP/KI/KD defaults, WST -20.
- `src/control.c:1075-1100` (loop, `failsafe_sleep_until`), `:735-960` (`work`), `:650-660` (CSV divider), `:926-931` (turns).
- `src/car.c:228-340` (PID, dt-based I/D/slew), `src/tachometer.c:176-225` (pulse speed), `src/imu.c:239-259`.
- `src/sensors.c:620-670` (scan, poll interval), `Kconfig` (priorities: control 2, sensor acquisition, WiFi cmd 5; poll 10 ms; CSV divider 5; RUNPROF 25).
- `docs/robot/Physical tests.md` §1, §2.3, §2.4, §3.1-3.3; `docs/design/2026-12-12 Design — ToF degraded modes and per-sensor restart.md` §4.1-4.2; `data/bench/2026-12-12-passive/README.md` and `console.log.gz` (`$SNSPROF`).

## Addendum: car NVS values (from the 2026-12-12 passive capture)

`$CFG` at the start of the passive capture (`data/bench/2026-12-12-passive/console.log.gz`, line 3) [VERIFIED]: LMS 80, KP 30, KI 45, KD 0, STK 25, STL 50, WST −20, WDT 0, SPD1 0.6, SPD2 0.25, FW 2.0.19.

| Setting | Ticks | At LMS 80 | At LMS 40 | To keep the 80 ms time at 40 ms |
|---|---|---|---|---|
| STK | 25 | 2.0 s | 1.0 s | 50 |
| STL | 50 | 4.0 s | 2.0 s | 100 |

So the car's stuck threshold is 2.0 s, not the 0.72 s computed from the code default (STK 8). Switching to LMS 40 must double STK and STL together.
