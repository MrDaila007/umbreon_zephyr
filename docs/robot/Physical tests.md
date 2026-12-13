---
tags: [robot, tests, simulation, measurements, tachometer, tof]
date: 2026-12-12
---

# Physical tests of the Umbreon car

All physical test results of 2026-12-10 and 2026-12-11, collected to build and calibrate a simulation. Raw data is in `data/bench/` (outside the vault, see its `README.md`). Every number below was recomputed from those files with `data/bench/scripts/analyze_physical_tests.py`. Method tags: **[measured]** read from a file, **[derived]** computed from measured values, **[estimate]** a judgement or a weak fit.

Related: [[Home]], [[control-algorithm]], [[hardware]], [[wifi-protocol]], [[tuning-guide]], [[decisions/ADR-003 Launch tuning defaults]], [[decisions/ADR-004 Stuck ToF I2C bus recovery]], [[journal/2026-12-11]], [[Open questions]].

## 1. Test setup

### Car and settings

- Car: 1050 g, wheelbase about 172 mm, 60 mm wheels (section 5).
- MCU RP2350 (Pico 2), Zephyr v4.4. Six VL53L0X ToF sensors on I2C1, MPU-6050 IMU, tachometer on GP13, ESC and servo on PWM (50 Hz).
- Settings dump `$CFG` of the car, FW 2.0.15 (`data/bench/get_raw.txt`, `get_2015.txt`) **[measured]**:

| Key | Value | Meaning |
|---|---|---|
| KP, KI, KD | 30, 45, 0 | Speed PID gains (ESC us per m/s, per m/s*s) |
| MSP, XSP, BSP | 1550, 1670, 1450 | Feed-forward floor, max forward, min reverse ESC (us). Later changed by tests, see below |
| KOP, KOM, CKU | 18, 300, 30 | Launch kick percent, kick duration ms, corner kick us |
| ENH, WDM | 2, 0.06 | Pulses per wheel turn, wheel diameter m |
| TGF | 100 | Tacho glitch filter (us) |
| LMS | 80 | Control loop period (ms) |
| SLW | 0.85 | Setpoint slew (m/s^2) |
| MNP, XNP, NTP | 60, 120, 90 | Servo min, max, neutral angle (deg) |
| SPD1, SPD2 | 0.6, 0.25 | Race speeds clear / blocked (m/s) |
| FOD, SOD, ACD, CFD | 800, 600, 400, 100 | Obstacle distances (mm) |
| BML, BLV | 4.85, 6 | Battery multiplier, low-voltage cutoff (V) |

- KP 30 and KI 45 also hold for 2026-12-10: the first D1 row after a start has `p = 2.0` at an error of 0.07 m/s (2.0 / 0.07 = 29) **[derived]**. For the 2026-12-10 files this is the only evidence for the gains **[estimate]**.
- The setpoint ramps by 0.07 m/s per 80 ms tick = 0.875 m/s^2, matching SLW 0.85 **[derived]** from the `target` column.
- MSP, KOP, KOM were changed between floor series: 1550/18/300, then 1545/18/300, then 1535/25/400 (the last set became the compile-time default in [[decisions/ADR-003 Launch tuning defaults]]).
- Doc mismatch found: [[hardware]] says 62 holes per turn and 200 us debounce, the car runs ENH 2 and TGF 100, and the boot log says "2 magnets/rev" **[measured]**. [[hardware]] also lists servo limits 40/90/140, the car has 60/90/120.

### Firmware versions

| Period | Firmware | Source |
|---|---|---|
| 2026-12-10 19:13 to 19:19 | about 2.0.14 (owner). No version string in the files **[UNKNOWN]** | owner brief |
| 2026-12-11 13:01 | 2.0.15 (cf78544) | `get_raw.txt` |
| 13:41 to 13:56 | 2.0.15, then UMB-42 dev builds, final 2.0.16 | owner brief, [[journal/2026-12-11]] |
| 14:27 to 14:35 | 2.0.16 / 2.0.17 | owner brief |
| 17:20 | 2.0.18 (89babd5) | file name `drv_2018`, boot line of the idle soak right after |
| 17:21 to 18:31 | 2.0.18, UMB-44 dev builds, final 2.0.19 (e1b8c36) | boot lines in the logs |
| 18:40 to 18:46 | 2.0.19 | owner brief |

### Sensors, rates, timing

- Tachometer: 2 pulses per wheel turn, 60 mm wheel, so one pulse = pi * 0.06 / 2 = **94.2 mm** of travel **[derived]**. Speed from a pulse interval = 0.0942 m / interval.
- Control loop: 80 ms (LMS 80). `$D1` interval: median 80 ms, range 72 to 88 ms (floor, 369 rows), one 160 ms interval (missed tick, `floor2_s030`) **[measured]**.
- Run CSV (`ms,s0..s5,steer,speed,target,yaw,heading`): every 80 ms in idle, every **400 ms** in MANUAL (divider 5, measured 399 to 401 ms). [[wifi-protocol]] says about 25 Hz, which holds only for LMS 40 **[measured]**.
- `$D1`: one line per control tick (80 ms).
- ToF: one fresh sample per CSV row. Consecutive equal values are 3 to 8 % of rows, as random coincidence at 4 to 10 mm noise would give, so sensors update at least every 80 ms (12.5 Hz) **[derived]**. Timing budget unknown **[UNKNOWN]**.
- Battery: `$BAT:7.95` V at 2026-12-11 13:41 and 13:44, wheels up (`drv_before.txt`, `drv_after.txt`) **[measured]**. Not logged for any other run **[UNKNOWN]**.

### How runs were driven

- Manual `$DRVEN` then `$DRV:0,<m/s>` repeated every 120 to 200 ms (the car stops after 500 ms without it). Steering 0. Speed PID closed loop, ESC set by the PID, kick at launch.
- Wheels-up (bench) runs: Debug Probe UART, car on a stand, wheels free. Floor runs: WiFi WebSocket, owner present, obstacle stop when a front ToF (s1 or s4) reads under 1000 mm. Floor surface not recorded **[UNKNOWN]**.
- Time zero of a run = first `$D1` row (about 3 ms after the `MODE IDLE to MANUAL` event). "First pulse" = first `$D1` row with `spd_ctrl > 0`. "First motion" = first row with 0.10 m/s or more. A reading of 0.01 to 0.02 is a lone pulse after a long rest (interval since the last pulse), not a speed **[estimate]**.

## 2. Test series

### 2.1 Wheels-up closed-loop steps, 2026-12-10 (FW about 2.0.14)

Files `speed_steps_d1.csv`, `speed_low_d1.csv`, `speed_verify_d1.csv`; script `speed_steps.py`, `speed_low.py`, `speed_verify.py`. Speed column = `spd_i` (steps, low) and `spd_f` (verify). The other column is 0.00. Steady = last 2 s of the step. Old PID on the per-tick count speed, so the ESC is noisy.

| Step | Target m/s | First pulse ms | First motion ms | Peak m/s at ms | Speed at end | ESC at end us | Steady ESC mean (sd) [min..max] us | Steady speed mean [min..max] |
|---|---|---|---|---|---|---|---|---|
| steps 1 | 0.5 | 477 | 557 | 1.31 at 557 | 0.29 | 1551 | 1534.4 (13.1) [1513..1553] | 0.63 [0.25..0.84] |
| steps 2 | 1.0 | carry-over | | 1.20 at 3360 | 1.04 | 1537 | 1542.2 (9.3) [1534..1563] | 0.98 [0.82..1.20] |
| steps 3 | 1.5 | | | 1.54 at 2880 | 1.37 | 1574 | 1563.4 (10.0) [1541..1574] | 1.40 [1.22..1.54] |
| steps 4 | 2.0 | | | 2.04 at 2800 | 1.87 | 1609 | 1593.0 (11.1) [1575..1610] | 1.86 [1.68..2.04] |
| steps 5 | 1.0 (down from 2.0) | | | 1.94 at 79 (carry-over) | 1.11 | 1547 | 1553.4 (6.4) [1536..1565] | 1.23 [1.11..1.40] |
| steps 6 | 0.5 (down from 1.0) | | | 1.35 at 400 (carry-over) | 0.39 | 1550 | 1533.2 (13.6) [1511..1552] | 0.61 [0.22..0.90] |
| low 1 | 0.6 | 637 | 717 | 1.34 at 717 | 0.78 | 1520 | 1531.5 (11.1) [1517..1550] | 0.72 [0.55..0.83] |
| low 2 | 0.3 | | | 0.88 at 2559 | 0.26 | 1513 | 1537.2 (16.3) [1506..1550] | 0.37 [0.21..0.88] |
| low 3 | 0.2 | | | 0.91 at 1120 | 0.21 | 1550 | 1533.9 (20.5) [1500..1550] | 0.26 [0.00..0.86] |
| verify | 1.0 (3 s) | 477 | 557 | 1.28 at 557 | 1.20 | 1540 | 1544.9 (9.5) [1536..1565] | 0.99 [0.85..1.20] |

- Run length: steps 22.3 s (6 x 3.5 s + 1 s at zero), low 13.1 s, verify 3.4 s. Stop reason: script end (`$DRV:0,0`, `$DRVOFF`, `$STOP`).
- Steady speed at the 0.5, 0.3 and 0.2 targets is a limit cycle with a period of about 1 to 2 s **[estimate]** (ESC swings 1500 to 1553 us), not a plateau.
- Plateau means (ESC, speed): 1542 us / 0.98 m/s, 1545 / 0.99 (verify, agrees within 3 us), 1563 / 1.40, 1593 / 1.86.
- After a downward step the speed stays high: 1.23 m/s mean in the last 2 s of the "1.0 after 2.0" step. The unloaded wheel decays slowly, and the integral unwinds **[derived]**.
- The wheel spins up to 1.2 to 1.3 m/s within one tick of the first pulse (0.02 to 1.31 m/s in 80 ms) because the unloaded wheel has almost no inertia **[measured]**.
- Part 1 of `speed_steps.py` (open-loop raw `$ESC:1560/1590/1620/1650`, 2 s each) printed its black-box table to the console only. It was not saved, so there is no raw open-loop map **[UNKNOWN]**.

### 2.2 Wheels-up manual drive, UMB-42 before and after, 2026-12-11 13:41 to 13:56 and 17:20

Files `drv_*.txt`; script `drv_measure.py`. Steady = rows later than 1.5 s after the start, 43 to 56 rows. Speed column `spd_ctrl`.

| File | FW | Target m/s | First pulse ms | Peak m/s at ms | ESC mean (sd) [min..max] us | Jumps over 10 us | Speed mean [min..max] |
|---|---|---|---|---|---|---|---|
| `drv_before` | 2.0.15 | 0.3 | 317 | 0.93 at 637 | 1538.6 (13.6) [1508..1550] | 32 / 55 | 0.38 [0.18..0.72] |
| `drv_after` | UMB-42 dev | 0.3 | 477 | 1.20 at 717 | 1524.2 (2.2) [1522..1530] | 0 / 55 | 0.38 [0.31..0.56] |
| `drv_after2_0.15` | dev | 0.15 | 477 | 1.10 at 637 | 1519.9 (15.7) [1500..1550] | 4 / 55 | 0.26 [0.00..0.95] |
| `drv_after2_0.3` | dev | 0.3 | 557 | 1.24 at 717 | 1523.5 (2.1) [1521..1529] | 0 / 55 | 0.38 [0.30..0.57] |
| `drv_after2_0.5` | dev | 0.5 | 397 | 1.22 at 717 | 1529.6 (1.7) [1528..1533] | 0 / 55 | 0.56 [0.50..0.76] |
| `drv_after3_0.3` | dev | 0.3 | 477 | 1.18 at 637 | 1522.8 (1.6) [1521..1527] | 0 / 55 | 0.37 [0.30..0.60] |
| `drv_after3_0.5` | dev | 0.5 | 477 | 1.11 at 637 | 1532.1 (1.3) [1531..1535] | 0 / 55 | 0.55 [0.50..0.71] |
| `drv_final` | 2.0.16 | 0.3 | 557 | 1.18 at 717 | 1524.6 (2.6) [1522..1530] | 0 / 43 | 0.40 [0.33..0.61] |
| `drv_2018` | 2.0.18 | 0.3 | 397 | 1.04 at 637 | 1524.0 (1.7) [1522..1528] | 0 / 42 | 0.39 [0.31..0.58] |

- Matches the known result: ESC stdev at 0.3 m/s 13.6 us before, 1.6 to 2.6 us after; jumps over 10 us 32 of 55 before, 0 after. No difference from the summary.
- At 0.15 m/s the PID still limit-cycles. The wheel stops (reading 0 once ESC has sunk to 1517 to 1519 us), the integral recovers, the PID kicks 1550 us, the first pulse comes 0.16 s later and the reading is 0.66 m/s after 0.32 s **[measured]**, `drv_after2_0.15.txt`.
- The ESC is nearly constant but not at a true steady state: the integral keeps sinking (for 0.3: ESC 1530 to 1524 us over 1.7 s while the reading falls 0.57 to 0.37). The pairs below are quasi-steady **[derived]**.

### 2.3 Floor launch steps, 2026-12-11 14:27 to 14:35 (FW 2.0.16/2.0.17, MSP 1550, KOP 18, KOM 300)

Files `floor_steps_1.txt`, `floor_s030/050/080.txt`; script `floor_steps.py`. There is no run CSV during these runs (UMB-43 not yet fixed), so the first pulse bound is the first nonzero D1 reading. Launch ESC: 1500 us on tick 0, 1579 to 1582 on tick 1, 1591 at 318 to 398 ms, then a drop to 1562 (kick over at KOM 300), then the integral ramps about 1 us per tick.

| Run | Target | First pulse ms (reading) | First motion ms | Peak m/s at ms | Speed at end / ESC at end | ESC while moving (sd) | Run ms | Stop reason |
|---|---|---|---|---|---|---|---|---|
| `floor_steps_1` step 1 | 0.3 | 1197 (0.01) | 1437 | 0.66 at 1997 | 0.57 / 1537 (at 2957) | 1537..1567 (8.7) | 6617 for 3 steps | timer (3.0 + 2.0 + 1.5 s) |
| `floor_steps_1` step 2 | 0.5 | carry-over | | plateau 0.54 | stalls, see below | 1538..1552 (3.2) | | |
| `floor_steps_1` step 3 | 0.8 | 0.06 at 5437 | 5597 | 0.86 at 6557 (last row, after the nominal step end; 0.66 at 6477 inside it) | 0.86 / 1593 | 1579..1610 (10.5) | | |
| `floor_s030` | 0.3 | 1197 (0.22) | 1197 | 0.68 at 1998 | 0.66 / 1537 | 1537..1567 (9.4) | 2411 | not saved. 2.41 s is not the 3.0 s default **[UNKNOWN]** |
| `floor_s050` | 0.5 | 1037 (0.32) | 1037 | 0.82 at 1917 | 0.82 / 1550 | 1550..1575 (8.0) | 1972 | timer (2.0 s default) |
| `floor_s080` | 0.8 | 1037 (0.31) | 1037 | 0.89 at 1517 | 0.89 / 1571 | 1571..1588 (6.4) | 1532 | timer (1.5 s default) |

- Peaks 0.68, 0.82, 0.89 m/s are 127 %, 64 % and 11 % over target. Same as the summary.
- Plateaus (4 or more rows with speed spread of 0.04 or less and ESC spread of 3 us or less, ESC us / speed m/s): `floor_s030` 1538.5 / 0.67 (2158 to 2397 ms), `floor_steps_1` step 1 1544.5 / 0.66 and 1540.5 / 0.62, step 2 **1541.9 / 0.54** (11 rows, 3117 to 3917 ms, the longest plateau of all floor runs).
- `floor_steps_1` stall events **[measured]**: in step 2 the speed falls from 0.52 to 0.22 between 4.1 and 4.4 s while ESC rises 1543 to 1552, and reads 0 from 4477 ms (ESC 1555 to 1575). Pulses return at 5437 ms (ESC 1591) and 5597 ms (0.64, ESC 1582). In step 3 the same happens again: 0.64 at 5597, decays to 0 at 6157 (ESC 1602), restart at 6318 ms (0.13 m/s at ESC 1608) and 6477 ms (0.66 m/s at ESC 1600). The cause is not in the data (no ToF in the run CSV, no obstacle log). Break-away after a stall needed **1582 to 1610 us**; the first launch from rest moved at 1567 to 1575 us.

### 2.4 Floor launch steps, FW 2.0.19, 2026-12-11 18:40 to 18:46

Files `floor2_*`, `floor3_*`, `floor4_*`. Run CSV is present every 400 ms. "CSV window" = the 400 ms window in which the first pulse arrived (the CSV count speed first became nonzero; 0.16 = 1 pulse, 0.33 = 2 pulses at an EMA of 0.7) **[derived]**.

| Run | MSP / KOP / KOM | Target | First pulse: CSV window ms (pulses), D1 first reading ms | First motion ms | Peak m/s at ms | Speed at end / ESC at end | ESC while moving us (sd) | Run ms | Stop reason |
|---|---|---|---|---|---|---|---|---|---|
| `floor2_s030` | 1550/18/300 | 0.3 | 717 to 1117 (1), 1277 | 1277 | 0.60 at 1837 | 0.60 / 1546 | 1546..1562 (5.6) | 1985 | obstacle: s4 = 737 mm in the last row, run shorter than 3.0 s |
| `floor2_s050` | 1550/18/300 | 0.5 | 717 to 1117 (2), 877 (0.01) | 1125 | 0.71 at 1997 | 0.71 / 1548 | 1548..1565 (5.2) | 2012 | timer (2.0 s) |
| `floor2_s080` | 1550/18/300 | 0.8 | none | none | none | none | none | no run | obstacle 412 mm (s4) in the first WebSocket frame, no `$D1` rows, `STOP` without MANUAL |
| `floor3_s030` | 1545/18/300 | 0.3 | 1116 to 1516 (1), 396 (0.01) | 1276 | 0.57 at 2324 | 0.53 / 1537 | 1537..1562 (8.7) | 3019 | timer (3.0 s) |
| `floor3_s050` | 1545/18/300 | 0.5 | 717 to 1118 (1), 1037 (0.01) | 1277 | 0.64 at 1925 | 0.64 / 1549 | 1549..1562 (4.2) | 1939 | timer (2.0 s) |
| `floor4_s030` | 1535/25/400 | 0.3 | 717 to 1117 (1), 1997 | 1997 | 0.46 at 2957 | 0.46 / 1537 | 1537..1553 (5.5) | 2971 | timer (3.0 s) |
| `floor4_s050` | 1535/25/400 | 0.5 | none (D1 to 797 ms) | none | none | 0.00 / 1562 | n/a | 797 | WiFi drop: last row at 797 ms, no `STOP` event. The 500 ms manual timeout stopped the car ([[journal/2026-12-11]] Step 7) |
| `floor4b_s050` | 1535/25/400 | 0.5 | 717 to 1117 (1), 1277 | 1277 | 0.52 at 1924 | 0.52 / 1547 | 1547..1553 (2.3) | 1985 | obstacle: s4 = 849 mm in the last row, run shorter than 2.0 s |
| `floor4_s080` | 1535/25/400 | 0.8 | 1116 to 1516 (2), 1276 (0.02) | 1524 | 0.56 at 1676 | 0.56 / 1556 | 1556..1559 (1.3) | 1770 | not saved. 1.77 s is not the 1.5 s default and the last row shows no obstacle **[UNKNOWN]** |
| `floor4b_s080` | 1535/25/400 | 0.8 | none | none | none | 0.00 / 1500 | n/a | 10 | obstacle 216 mm (s1, first row), aborted |

- Plateaus: `floor2_s050` 1551.5 / 0.69, `floor3_s030` 1544.5 / 0.56 and 1540.2 / 0.57, `floor3_s050` 1551.5 / 0.60, `floor4b_s050` **1547.2 / 0.50** (rows 1677 to 1924 ms), `floor4_s030` 1538.5 / 0.45 and a creep 1552.0 / 0.10 (1997 to 2237 ms).
- Summary check: peaks match ADR-003 (0.60 and 0.71 at MSP 1550, 0.46 at 1535 for 0.3 m/s, 0.52 at 0.5 m/s). "0.49 to 0.52" at 0.5 m/s is confirmed: speed reaches 0.49 at 1677 ms and 0.52 at 1924 ms.
- Obstacle stops are derived from the last run-CSV row before `STOP` and the run length; the script's own stop message was not saved.
- Run too short to see settling: 1.9 to 3.0 s long. 0.8 m/s was never held (peak 0.89 on the old settings, 0.56 on the new, no plateau).

### 2.5 Idle soaks (ToF noise and stuck-bus events), 2026-12-11 17:21 to 18:31

Files `idle_watch*.bin.gz`; script `idle_watch.py`. Car standing still on the bench, 15 min each, Debug Probe UART.

| Soak | FW | Running time | Watchdog resets | Bus stalls | Recovery |
|---|---|---|---|---|---|
| `idle_watch` | 2.0.18 (89babd5) | 862 s | 5 (stall starts at uptime 26.9, 305.1, 11.5, 459.3, 76.6 s) | 5 | none, reboot (about 7 s each) |
| `idle_watch_umb44` (round 1) | dev, no version line | 495 s | 0 | 1 at 504.7 s | never recovered: 1818 failed attempts of 166 to 219 ms (median 216) until the capture ended near 909 s |
| `idle_watch_umb44_r2` | 2.0.18 (89babd5*) | 892 s | 0 | 2 at 233.5 and 398.7 s | 1787 and 1800 ms (CSV gaps 1881 and 1894 ms). One POR reset at 607 s of uptime, cause not in the log **[UNKNOWN]** |
| `idle_watch_umb44_2019` | 2.0.19 (e1b8c36) | 895 s | 0 | 3 at 188.2, 316.6, 755.4 s | 1736, 1748, 1787 ms (CSV gaps 1830, 1845, 1884 ms) |

- Watchdog resets 5 to 0 per 15 min, three recovered stalls in about 1.8 s: same as the summary.
- Round 1: the bus stayed dead for at least 404 s (504.7 s to the end of the capture). The final firmware never lost the bus for more than 1.9 s.
- Per-sensor restart inside a recovery (FW 2.0.19, 3 recoveries, `restart_ms`): s0 176, s1 174 to 176, s2 312 to 364, s3 362 to 363, s4 201 to 202, s5 331 to 332 ms; `cfg_ms` 2 to 3 ms. Overall 174 to 364 ms **[measured]**. The six restarts sum to about 1.6 s, the rest of the 1.74 to 1.79 s is overhead **[derived]**.

## 3. Model parameters for the simulation

### 3.1 Tachometer and timing

| Parameter | Value | Method and source | Tag |
|---|---|---|---|
| Distance per pulse | 94.2 mm | pi * WDM 0.06 / ENH 2, `$CFG` | [derived] |
| Pulse phase at start | uniform 0 to 94.2 mm | a first pulse can come after almost no travel | [estimate] |
| Speed reading | 0.0942 m / interval, held between pulses, decays after 1 s without a pulse | [[control-algorithm]], D1 rows | [measured] |
| First pulse after launch, floor | 0.72 to 1.12 s (CSV window), up to 1.52 s in two runs | 7 runs with run CSV, windows 717 to 1117 ms (5 runs) and 1116 to 1516 ms (2 runs) | [measured] |
| First pulse after launch, wheels up | 0.32 to 0.56 s | 9 `drv_*` files | [measured] |
| First usable speed reading, floor | 1.0 to 2.0 s (0.10 m/s or more at 1037 to 1997 ms) | D1 first motion column | [measured] |
| Control loop period | 80 ms, jitter -8 / +8 ms | D1 dt, 369 floor intervals | [measured] |
| Control tick body | median 11.2 ms (p5 10.5, p95 11.6, wheels up). Every 5th tick 17.2 to 19.2 ms (CSV send). Max 19.2 ms. First tick of a run 5.6 to 7.4 ms | `tick_us` in D1, 488 + 649 + 369 rows | [measured] |
| Telemetry rates | `$D1` 80 ms, run CSV 80 ms idle / 400 ms MANUAL | D1 and CSV ms columns | [measured] |
| `tx_drops` | 0 in all runs | D1 `drops` column | [measured] |

### 3.2 Drive: ESC to speed

| Parameter | Value | Method and source | Tag |
|---|---|---|---|
| ESC neutral | 1500 us. Speed reading 0 at 1517 to 1519 us, wheels up | `drv_after2_0.15` | [measured] |
| Wheels-up map, up-going | 1524 us: 0.38 m/s mean (0.31 to 0.56); 1530 to 1532: 0.55 to 0.56; 1542: 0.98; 1563: 1.40; 1593: 1.86 | plateau means of 2.1 and 2.2 | [derived] |
| Wheels-up slope | about 0.033 m/s per us from 1524 to 1542 us, 0.0173 m/s per us from 1542 to 1593 us | two-point slopes of the pairs above | [derived] |
| Wheels-up breakaway | wheel starts between 1519 and 1550 us, within 0.16 s of a 1550 us kick; first pulse 0.32 to 0.56 s at kick ESC 1532 to 1565 | `drv_*` | [measured] |
| Floor launch ESC | no pulse for 0.72 to 1.12 s although ESC is 1579 to 1594 us for the first 0.4 s; first pulses at ESC 1551 to 1583 us | floor2, 3, 4 and floor runs | [measured] |
| Floor break-away, first launch | 1551 to 1583 us (kick already over in the MSP 1535 runs) | table 2.3 and 2.4 | [measured] |
| Floor break-away after a stall | 1582 to 1610 us | `floor_steps_1` steps 2 and 3 | [measured] |
| Floor rolling range | 1537 to 1557 us holds 0.45 to 0.69 m/s. The lowest ESC with the car still rolling is 1537 us | plateaus in 2.3, 2.4 | [derived] |
| Floor static map | no clean slope: 1538.5 / 0.67 and 1538.5 / 0.45 at the same ESC, history dependent | plateaus | [estimate] |
| Static vs rolling friction | static needs 1551 to 1583 us (first launch, 51 to 83 us above neutral) and 1582 to 1610 us (re-launch); rolling holds at 1537 to 1550 us (37 to 50 us above neutral). No clean ratio | from the lines above | [estimate] |
| Speed response, floor | first order, tau about 0.27 s | log-linear fit of `floor2_s050`, 0.45 to 0.71 m/s over 0.9 s, final value 0.72 assumed | [estimate] |
| Launch acceleration, floor | 0.3 to 1.5 m/s^2 between the first readings (typically 0.7 to 0.9 at MSP 1545 and 1550, 0.3 to 0.6 at MSP 1535), falling to 0 at the plateau | `dv / dt` between consecutive pulse readings, 11 runs | [derived] |
| Coast-down, ESC 1500 | stops 0.42 to 0.95 s after STOP from 0.46 to 0.89 m/s, mean decel about 0.8 to 1.4 m/s^2 (median 1.05) | pulses rebuilt from the CSV count EMA after STOP, 11 runs. The first 100 ms after STOP is not seen | [estimate] |
| Steady ESC noise (PID, wheels up) | sd 1.3 to 2.6 us after UMB-42, 13.6 us before | table 2.2 | [measured] |
| PID launch kick | tick 1: 1579 to 1582 us, peak 1587 to 1594 us, kick ends at KOM (397 ms at 300, 477 to 557 ms at 400) | D1 rows | [measured] |
| Battery | 7.95 V at 13:41 to 13:44 | `$BAT` | [measured] |

The wheels-up pairs have no vehicle inertia and no tyre friction. Do not use them as floor friction.

### 3.3 Sensors

ToF noise at rest, static scene, FW 2.0.19 soak (`idle_watch_umb44_2019`), 10 968 rows after dropping the first 12 s and 4 s after each stall. A second static placement, the second segment of `idle_watch_umb44_r2` (3 607 rows), repeats it within 0.2 mm in the mean and 0.5 mm in the sd **[measured]**.

| Sensor (index, name) | Mean mm | Sd mm | Min..max mm | 9999 rate | 60 s block means (range) |
|---|---|---|---|---|---|
| s0 Hard-Right | 134.2 | 3.8 | 118..148 | 0.00 % | 131.8..135.3 |
| s1 Front-Right | 628.4 | 9.7 | 589..665 | 0.00 % | 627.5..629.5 |
| s2 Right 45 deg | no echo | | | 99.78 %. 24 phantom readings of 722 to 1775 mm (0.22 %) | |
| s3 Left 45 deg | 625.9 | 6.0 | 602..648 | 0.00 % | 625.4..626.3 |
| s4 Front-Left | 575.7 | 6.8 | 550..602 | 0.00 % | 575.1..576.1 |
| s5 Hard-Left | 361.9 | 4.9 | 342..381 | 0.01 % (1 row) | 361.6..362.2 |

- Noise is white: lag-1 autocorrelation 0.01 to 0.04, drift under 3.5 mm over 15 min **[measured]**. No outlier more than 60 mm from the median.
- Sd grows with distance: sd about 2.4 + 0.0083 * d mm (least squares over the five sensors, scatter of 3 mm between sensors at the same range, s1 9.7 vs s3 6.0 at 627 mm) **[estimate]**.
- Dropouts: 9999 means no target within range (SMX 2000 mm). Sensors with a target in range showed essentially none. A sensor with no target returns 9999 with a 0.2 % chance of a random 700 to 1800 mm value.
- The earlier soaks were not static (the owner moved things): sds of 12 to 460 mm and up to 28 % of 9999 on a sensor at 1.2 to 1.6 m. They are not a noise model.
- Not measured: ToF noise in motion, with a tilted car, or on other surfaces. Timing budget **[UNKNOWN]**. Detected field of view about 25 deg is from the datasheet, not measured.

Bus stalls and recovery:

| Parameter | Value | Method and source | Tag |
|---|---|---|---|
| Stall rate (idle bench) | 11 stalls in 3144 s of running = 1 per 286 s (0.21 per min). Per soak: 5 / 862 s, 1 / 495 s, 2 / 892 s, 3 / 895 s | table 2.5, mixed firmware, the pre-fix count only includes stalls that hit the watchdog | [derived] |
| Stall start times | 26.9, 305.1, 11.5, 459.3, 76.6, 504.7, 233.5, 398.7, 188.2, 316.6, 755.4 s of uptime | `$EV:...SNS_REC` | [estimate] |
| Recovery time, final FW | 1736 to 1800 ms start to end (CSV gap 1830 to 1894 ms) | 5 recoveries | [measured] |
| Failed recovery, round 1 build | 166 to 219 ms per attempt | 1818 attempts | [measured] |
| VL53L0X restart per sensor | 174 to 364 ms (see 2.5) | `restart_ms` | [measured] |
| VL53L0X config | 2 to 3 ms | `cfg_ms` | [measured] |
| During a stall | all six distances frozen, motion refused, outputs neutral ([[decisions/ADR-004 Stuck ToF I2C bus recovery]]) | CSV stops for the gap | [measured] |

Model hint: draw a stall with exponential inter-arrival, mean 290 s (bench, stationary car). The rate may differ in motion **[estimate]**.

### 3.4 Earlier PID model

`data/bench/scripts/pid_model.py` simulates the speed the old per-tick count PID saw (ENH 2, WDM 0.06, 80 ms tick). Ticks under the 0.12 m/s launch floor, out of 25: 0.2 m/s 17, 0.3 m/s 13, 0.5 m/s 5, 1.0 m/s 1, 2.0 m/s 0. It explains the jerky manual drive fixed in UMB-42 (pulses per tick 0.17 at 0.2 m/s, 1.70 at 2.0 m/s). It is a kinematic model only, no plant. Re-run output matches `/tmp/umb-bench/umb42_diag.md` **[measured]**.

## 4. Gaps: not measured, needed for the simulation

- 0.8 m/s on the floor with the new defaults: never reached (0.56 peak). On the old settings it only peaked (0.86 and 0.89 m/s) and was never held. Needs a straight of 3 m or more ([[Open questions]] Q3).
- ESC to steady speed on the floor: no clean plateaus. Needs runs of 5 s or more at fixed ESC (open loop `$ESC`), several values, speed from a longer baseline.
- Open-loop ESC map: the raw `$ESC` part of `speed_steps.py` was never saved.
- Steering: servo microseconds to wheel angle, turning radius vs servo command, yaw rate response, understeer, heading drift on straights (owner accepts it, [[journal/2026-12-11]] Step 3).
- Braking: reverse brake (RBC/RDC) and neutral coast were not logged on the floor; only the rough coast-down above.
- Reverse driving: not measured.
- IMU: gyro noise, bias drift (boot log shows bias 1.254 deg/s on 200 samples), yaw rate vs steering.
- Battery: voltage sag under load and vs time; no battery log in any floor run.
- Mass distribution per axle, center of mass height, inertia, spring rate and damping, compression travel (section 5).
- Floor surface: unknown, friction coefficient not measured.
- ToF in motion, on other surfaces and angles; ToF sample timing.
- Tachometer glitch behaviour (EMI double pulses) in motion.

## 5. Geometry (from the CAD scan)

Source: `/media/user/D/Robots/Robots/roborace/umbreon_cad/scan/scan-measurements.md` (iPhone scan, 2026-12-12, outside this repo, the CAD files are not copied). Values are scan values unless marked.

| Item | Value | Tag in the source |
|---|---|---|
| Length x width x height | about 303 x 190 x 95 mm (wing and wires included) | scan |
| Wheelbase | about 172 mm (172.45 in the CAD model) | scan |
| Track (tire centers) | about 153 mm (151.9 in the model) | scan |
| Wheel diameter | 60 mm | VERIFIED, caliper |
| Tire width | 31 to 33 mm. Model: front 27, rear 30 | scan, ASSUMED for the model |
| Mass | 1050 g, axle split not measured | VERIFIED, owner |
| Suspension droop (loaded to unloaded) | front about 15 mm, rear about 19 mm, plus or minus 4 to 5 mm per wheel | scan |
| Compression travel, springs, damping | unknown | UNKNOWN |
| Steering limit | tire hits the bumper plate at about 24 deg in the model. Firmware servo range 60 to 120 deg (plus or minus 30 deg of servo). Linkage ratio unknown | model, UNKNOWN |
| ToF height above floor | 39 mm (the table in the source; an older paragraph in the same file still says 47 mm) | model |
| ToF field of view | about 25 deg | datasheet |

ToF sensor poses, car frame (x forward, y left, mm, z = 39 mm). "From rear axle" is the distance from the middle of the rear axle:

| Sensor (firmware index) | Direction | x, y mm | From rear axle x, y mm |
|---|---|---|---|
| Hard-Right [0] | 90 deg right | 127.0, -81.2 | 226.9, -81.5 |
| Front-Right [1] | 0 deg | 133.4, -66.8 | 233.3, -67.0 |
| Right [2] | 45 deg right | 131.2, -21.4 | 231.0, -21.6 |
| Left [3] | 45 deg left | 131.2, 21.8 | 231.0, 21.6 |
| Front-Left [4] | 0 deg | 133.4, 67.2 | 233.3, 67.0 |
| Hard-Left [5] | 90 deg left | 127.0, 81.8 | 226.9, 81.5 |

The scan shows the real bumper tilted about 2 deg nose-down and rotated about 2.6 deg in yaw; the source does not know if that is real or a scan error **[UNKNOWN]**.

### Mechanism model for the simulation (CAD session 2026-12-12)

The same CAD work built a kinematic model in SolidCraft and exported it to `umbreon_cad/scan/urdf/umbreon.urdf` with STL meshes. Source: `scan-measurements.md`, section "2026-12-12 06:30 — mechanism".

| Joint | Type | Axis / point (mm) | Limits | Tag |
|---|---|---|---|---|
| Kingpin_FL / FR | cylindrical (steer + travel) | z, (72.6, 54.75 / -54.25) | steer ±24°, travel -15..0 mm | model |
| Spin_FL / FR | revolute | y, (72.6, ±76.2, 30) | none | model |
| Susp_RL / RR | slider | z, (-99.85, ±76.2, 30) | -19..0 mm | model |
| Spin_RL / RR | revolute | y | none | model |

- Kingpin_FR follows Kingpin_FL (parallel steering). Real Ackermann geometry is unknown **[ASSUMED]**.
- Spin_RR follows Spin_RL (rigid rear axle / differential) **[ASSUMED]**.
- URDF masses come from material density, not from the measured 1050 g **[ASSUMED]**. Scale them to 1050 g before use.
- Compression travel is unknown, so the model uses 0 **[UNKNOWN]**.

## Reproduce

```sh
python3 data/bench/scripts/analyze_physical_tests.py all     # wheels-up, drv, floor, idle, coast tables
python3 data/bench/scripts/pid_model.py                      # section 3.4
```

Both only read files in `data/bench/`.
