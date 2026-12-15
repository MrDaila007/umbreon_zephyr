---
tags: [design, maneuvers, testing, calibration]
date: 2026-12-13
status: draft
---

# Design: maneuver tests and calibration

Goal (owner, 2026-12-13): test and calibrate the stuck escape (drive-off) and the turnarounds separately from a race. Push the car against a wall (left or right), run one test, and the car drives out the right way. Every parameter of the maneuver (reverse time, side, reverse speed, brake, steer) is tuned once, checked by a repeatable pass/fail result, and saved. A turnaround is checked against a square or corridor of known size.

Related: [[Home]], [[control-algorithm]], [[wifi-protocol]], [[tuning-guide]], [[robot/Physical tests]], [[analysis/2026-12-13 LMS control period]], [[design/2026-12-12 Design — Virtual robot testing]], [[decisions/ADR-002 Safety policy]], [[testing/Test log]], [[Open questions]]. Tasks: UMB-27 (parent of this work), UMB-11 (steer sign fix, merged locally), UMB-64 (tick settings become ms), UMB-16 (dead sensor counts as free side).

Evidence tags: **[VERIFIED]** read in code on `feature/zephyr-v4.4` at `e6cec55` (worktree `umbreon_zephyr-pr`, cited `file:line`). **[derived]** computed from verified facts. **[estimate]** a judgement, to be checked by a test in section 9. **[ASSUMED]** not checked. **[UNKNOWN]** not known.

## 1. What exists today

| Fact | Evidence |
|---|---|
| Three maneuvers in one control-thread state machine: stuck escape BACK (wait stop → brake `RBC` for `RBM` → neutral 80 ms → reverse `RDC` up to `RDM`), wrong-direction BURST (stop `BSM`, full lock `BPS`, the BACK reverse, then forward opposite lock at `BFS` for `BFM`), LONG (wait stop ≤ 2000 ms, brake `RBC` for `LBM`, neutral 80 ms, reverse `RDC` for `LDM`, forward steer ∓700 at `min(SPD2, LFS)` for `LFM`) | [VERIFIED] `src/control.c:420-631`, `shared/settings_params.def:193-240` |
| Side rule (UMB-11): 45° sensors `IDX_LEFT`/`IDX_RIGHT`; left freer by > 50 mm → steer +600, right freer → −600, equal → by race direction. Latched for the whole reverse; burst K-turn signs are not overwritten | [VERIFIED] `control.c:425-441`, `:548-549`; 45° = indices 2/3 per the web map (`web_ui.cpp` SN6, commit `51083f4`) |
| Reverse ends when both front ToF > `FOD` **and** reverse distance ≥ 0.13 m, or at `RDM` | [VERIFIED] `control.c:399`, `:527-531` |
| Hard-coded, not settings: steer 600, side hysteresis 50 mm, min reverse 0.13 m, neutral 80 ms, LONG stop wait 2000 ms, burst steer ±1000, LONG forward steer ±700 | [VERIFIED] `control.c:436-441,399,504,567,469,455,535,583` |
| Triggers: stuck when a front ToF < `CFD` for > `STK` ticks (no speed check); stall when commanded but < 0.1 m/s for > `STL` ticks; wrong direction when the yaw integral passes `WDD` against `RCW` | [VERIFIED] `control.c:873-946` |
| The maneuver resets the IMU heading at the end of every maneuver | [VERIFIED] `control.c:542,595,623` |
| Maneuvers only drive the actuators in RUN, MONITOR or manual drive (`work_is_current_locked`); they cannot run from IDLE today | [VERIFIED] `control.c:117-123` |
| `$TEST` framework: one test at a time on the `wifi_async` thread, IDLE only, `$NAK:busy`/`$NAK:unknown_test`, every stop source cancels through `test_guard`, `$TDONE:<name>` only on normal end | [VERIFIED] `src/tests.c:786-816`, `control.c:1257-1265`, [[wifi-protocol]] Diagnostic Tests |
| `$TEST` is compiled into race builds; `$EV` is not (`CONFIG_APP_DEBUG_EVENTS=n`) | [VERIFIED] `CMakeLists.txt:97`, `race.conf` |
| Tachometer: 2 pulses per wheel turn, unsigned count, **94.2 mm per pulse** | [VERIFIED] `settings_params.def:119-126`, [[robot/Physical tests]] §1 |
| Gyro: MPU-6050 at ±500 °/s, read once per control tick, 0.4 °/s dead zone, EMA 0.3. +yaw = counter-clockwise (nose left), inferred from the wrong-way test (`RCW=1` → wrong when `turns > WDD`) | [VERIFIED] `boards/umbreon_rp2350.dtsi:134`, `src/imu.c:25-26,246-262`, `control.c:938` |
| Car: wheelbase 172 mm, track 153 mm, scan outline 303 × 190 mm, wheel steer limit about 24° in CAD, servo→wheel ratio unknown | [VERIFIED doc] [[robot/Physical tests]] §5 |
| The car runs `LMS 80`, `STK 25` (2.0 s) | [VERIFIED] [[analysis/2026-12-13 LMS control period]] addendum |
| Track 950–1300 mm (corners up to 1750); 3 touches of the same 1 m section in a lap → forced pit stop | [VERIFIED doc] `Umbreon_roborace/docs/regulations-notes.md` |

Consequences for the design:

- A single-sweep U-turn does not fit in 950 mm. At 24° the rear-axle radius is 172 / tan 24° ≈ 386 mm; the outer front corner sweeps about 536 mm; the lateral span of a 180° arc is ≈ 1.0 m **[derived, estimate: 24° may not be reached, rear overhang ASSUMED 65 mm]**. Turnarounds must be K-turns, which is what BURST and LONG are, and the corridor check is the main criterion.
- From rest, the ESC may treat the "brake" command `RBC` as reverse at once (the brake-to-reverse rule needs forward motion first). A test started against a wall from rest may then differ from a race escape **[UNKNOWN, measured by the stand test in 5.1]**.
- Without rear sensors the reverse is blind. Only time and distance caps protect the tail.

## 2. Decisions proposed

| # | Proposal | Why |
|---|---|---|
| P1 | Run the **real** maneuver code from IDLE in a new control mode `MNVTEST`, not a copy in `tests.c` | Calibration must exercise exactly what races |
| P2 | One command family `$MNV:<kind>[,k=v...]` (UMB-27), implemented as a `$TEST` entry: same IDLE rule, NAK codes, cancel sources and events | One test framework, one set of rules |
| P3 | Each run reports one `$TR:MNV` result line with metrics and PASS/FAIL, computed on the car by a pure, host-tested module `mnv_eval` | Works over WiFi and UART, race build included |
| P4 | **Bench builds only** (owner decision 2026-12-13): `$MNV` and the calibration panel are compiled only into bench builds; the race image stays minimal | Fewer features and states in the race image, less risk of hangs. Calibrated values live in NVS (`storage` partition at 0x3f0000), which survives reflashing: settings persisted across 2.0.15 → 2.0.19 flashes (`$CFG` LMS 80 in the 2026-12-12 capture). Workflow: flash bench, calibrate on the floor, `$SAVE`, flash race |
| P5 | Calibration is operator-driven: edit, run, read, repeat, Save. The "sweep" runs in the web UI or `hil_runner.py`, never as an unattended firmware loop | The car must be put back against the wall between runs |
| P6 | A dedicated calibration panel per maneuver, its parameter list generated from `settings_params.def` by a new `SETTINGS_CAL_SET` macro | Single source; owner addition 2026-12-13 |

## 3. Test list

| Kind | What it starts | Start pose | Environment |
|---|---|---|---|
| `BACK` | stuck escape (`maneuver_start_back`) | nose against a wall at 0–60°, wall on the left or right | floor or stand |
| `BURST` | wrong-direction K-turn (`maneuver_start_burst`) | middle of a taped corridor, along its axis | floor or stand |
| `LONG` | long reverse turnaround (`maneuver_start_long`) | same as `BURST` | floor or stand |
| `TURN` | the turnaround selected by `WMT` (what the race would do) | same as `BURST` | floor |

Options (all optional; unknown key or bad value → `$NAK:bad_value`):

| Key | Values | Default | Meaning |
|---|---|---|---|
| `env` | `floor`, `stand` | `floor` | `stand` = wheels up: no ToF preconditions, no corridor check |
| `side` | `L`, `R`, `auto` | `auto` | BACK: the wall side the operator set up. On the floor it is the **expected** side and a mismatch with the car's own decision fails the run; on the stand it **forces** the decision (no walls to see) |
| `dir` | `CW`, `CCW` | `RCW` | Race direction for this run only (expected turn sign, side tie-break); `RCW` itself is not changed |
| `start` | `rest`, `approach` | `rest` | `approach`: car placed 0.3–0.6 m from the wall, drives in at `SPD2` with normal steering until the real stuck trigger fires. Tests trigger + escape + drive-off like a race and avoids the from-rest ESC difference |
| `w` | 500–2000 mm | 950 | Corridor width for the footprint check |
| `exit` | 0–5000 ms | 2000 | Drive-off window after the maneuver: normal `work()` control at race speeds |

Examples: `$MNV:BACK,side=L`, `$MNV:BACK,env=stand,side=R`, `$MNV:TURN,w=950,dir=CCW`, `$MNV:BACK,side=R,start=approach`.

## 4. Firmware architecture

### 4.1 Threads and ownership

| Step | Thread | Owner of the data |
|---|---|---|
| Parse `$MNV:`, validate options, queue (like `request_test`) | UART1 RX / `wifi_cmd` | a by-value `struct mnv_req` copied into the async queue |
| `control_try_begin_test()`, preconditions, 3 s countdown with buzzer (cancellable `test_sleep_ms`) | `wifi_async` (test thread) | test thread |
| `control_mnv_test_start(&req)`: under `start_state_mutex` set `mnv_test_active`, bump `mode_generation` | test thread, mutex held | control module |
| Each tick: `imu_update()`, start the maneuver on the first tick, `maneuver_tick()`, `mnv_eval_step()`, caps; after the maneuver the exit window runs `work()` unchanged | control thread (`LMS`) | control module owns `struct mnv_eval` (static, no allocation) |
| On end or abort: copy the result into a mutex-protected slot, give a semaphore | control thread | slot owned by control, read once by the test thread |
| Format and send `$TR:MNV`, `$TDONE:mnv`; neutral through the guard | test thread | test thread |

Changes in `control.c`: `work_is_current_locked()` also accepts `mnv_test_active`; `neutralize_locked()` clears it (so `$STOP`, cutoff, recovery, `$DRVOFF`, OLED stop all end a run exactly as they cancel `$TEST`); `dbg_mode_classify` gets mode `MNVTEST` (`$EV MODE` on bench). `work()` is not modified: a re-stuck in the exit window shows up as a new maneuver phase, and its first action is `guarded_speed(0)` (`control.c:444`), so the control thread ends the run there with `restuck=1` and no second maneuver.

The control thread stays the only watchdog feeder; the test thread only waits. `$START`, `$DRVEN`, `$MONITOR`, `$SRV`, `$ESC`, `$SAVE`, `$BBOX` and another `$TEST`/`$MNV` stay `$NAK:busy` (existing guard). New: `$SET` is refused with `$NAK:busy` during an `$MNV` run, because the control thread re-reads settings every tick (`control.c:1104`) and an edit mid-run would mix two calibrations.

### 4.2 Preconditions (checked before the countdown and again on the first tick)

| Check | `floor` | `stand` | Failure |
|---|---|---|---|
| Idle, no cutoff, no recovery, nothing queued | yes | yes | `$NAK:busy` (existing) |
| 6/6 ToF online (`sensors_block_motion()` false and online = 6; UMB-16: a dead sensor reads as free) | yes | no | `$TR:MNV,res=PRE,why=tof` |
| IMU ok and sample fresh | yes | yes | `why=imu` |
| Battery ≥ `BLV` + 0.5 V | yes | yes | `why=bat` |
| Car still: no tach pulse for 500 ms | yes | yes | `why=moving` |
| BACK `start=rest`: a front ToF < `FOD`; `approach`: both front > `CFD` and < 600 mm | yes | no | `why=pose` |
| BURST/LONG/TURN: both 90° sensors < `w` and front > 600 mm | yes | no | `why=pose` |

### 4.3 Safety caps (control thread, every tick)

- Run time cap 10 s total; reverse distance cap 0.8 m (≈ 9 pulses) after which the reverse is cut to neutral and the run fails `why=rev_cap`. Both are compile-time constants in v1 [estimate; owner Q2].
- Front guard in forward phases (`BURST_FORWARD`, `LONG_FORWARD`, exit window): both front ToF < `CFD` for 2 ticks → neutral, `why=front`.
- Overspeed abort: measured speed > 1.5 m/s on the floor → neutral, `why=speed`. Commands are not altered (the test must show race behaviour); `BFS` 2.5 m/s at full lock is flagged, Q3.
- Commands in phases never change; the caps only stop. Every abort leaves ESC neutral and servo centre through `neutralize_locked()`.

## 5. Measurements and their limits

`mnv_eval` (pure C, no Zephyr) is fed once per tick with: time, phase, commanded steer and ESC sign, tach pulse delta, yaw rate, the six ToF values.

| Metric | How | Accuracy (honest) |
|---|---|---|
| `dyaw` (°) | own integral of `imu_get_yaw_rate()·dt` from the first tick (not `imu_get_heading()`, which the maneuver resets) | ±3 % gyro scale + bias × time (≈ 0.3 °/s × 5 s) + tick sampling at 12.5 Hz of rates up to ~200 °/s: about **±6–10° on 180°** [estimate]; checked by the hand-rotation step in 6.1 |
| `drev`, `dfwd` (m) | pulses × 94.2 mm, sign from the phase: brake and wait phases count as forward coast, `*_REVERSE` negative, forward phases positive | ±1 pulse (94 mm) per segment; pulses from a wheel spinning against the wall count as motion [UNKNOWN which wheel carries the sensor] |
| `dtof` (mm) | BACK: change of the front ToF minimum during the reverse; an independent check of the first ~0.5 m of reverse | ±10 mm noise, valid only while the front sees the wall |
| `x,y` path and `lat`, `lon` (mm) | dead reckoning: each pulse advances 94.2 mm along the gyro heading; the 303 × 190 body rectangle (rear-axle reference, constants) is swept along the path; `lat` = extent across the start heading, `lon` = along it | ±150 mm on a 1 m path [estimate]. Hence a MARGINAL band below |
| `wall_side`, `free_side` | start and end: smaller vs larger 45°+90° sum per side | as the ToF |
| `end` | how the reverse ended: `clear` (front clear + 0.13 m) or `timeout` (`RDM`) | exact |
| `t_ms`, per-phase `t_*` | `k_uptime_get()` at each phase change | exact to one tick (`LMS`); phases last at least the setting, up to +1 tick |
| `nchg` | direction changes (sign changes of the ESC command between non-neutral phases) | exact |
| `steer_pk` | peak \|steer command\| | exact (command, not wheel angle) |
| `restuck` | a new maneuver phase in the exit window | exact |
| `v_pk`, `bat0`, `bat_min` | tach speed peak; battery at start and minimum | as the sensors |

What the car cannot measure: tail contact during the reverse (no rear sensor, accelerometer bump detection is a possible later addition), true wheel angle, lateral slip. The result says so: footprint numbers carry `~` in the UI.

## 6. Pass criteria (defaults, owner to confirm in Q2)

Yaw sign convention: + = nose left (CCW). Wall on the left → the nose must turn right → `dyaw < 0`.

**BACK, floor** — PASS when all hold:

1. `side_ok`: the car's latched side decision equals `side` (if given). This is the owner's step test.
2. `away`: `dyaw` sign away from the wall and \|`dyaw`\| ≥ 15°.
3. `end=clear` (reverse stopped because the front was clear, not by `RDM`).
4. `drev` ≤ 0.6 m (tail stays clear of the opposite wall in a 950 mm track).
5. Drive-off: no `restuck` within `exit`, `dfwd` ≥ 0.3 m in the window, front ToF never < `CFD`.
6. Maneuver time (start to end of reverse) ≤ 3.5 s.

**BURST / LONG / TURN, floor** — PASS when:

1. \|`dyaw`\| at the end of the exit window = 180 ± 30°, sign as expected for `dir` (CW race → CCW turn, +).
2. `lat` ≤ `w` − 150 mm. `w` − 150 < `lat` ≤ `w` → **MARGINAL** (counts as fail for acceptance, shown amber). The ±150 mm is the dead-reckoning margin.
3. Time to the end of the maneuver ≤ 4 s (BURST) / 6 s (LONG).
4. `nchg` ≤ 2; no cap or guard abort; no `restuck`.

**Stand** (any kind): phases run in order; reverse engaged (≥ 2 pulses in the reverse phase, else `why=no_reverse`); each phase time = setting + ≤ 1 tick; operator confirms the wheel direction by eye (UI checkbox, stored with the result).

**Acceptance of a calibration**: 3 of 3 PASS for each case (BACK: wall left and right at about 30°, plus one head-on; turnaround: CW and CCW) with the same saved settings.

## 7. Calibration

### 7.1 Parameters covered

| Maneuver | Existing settings | Hard-coded today, proposed as settings (Q4) |
|---|---|---|
| BACK | `RBC` brake cmd, `RBM` brake ms, `RDC` reverse cmd, `RDM` reverse max ms | `RSM` reverse steer magnitude (600), `RSH` side hysteresis mm (50), `RMD` min reverse mm (130), `RNM` neutral ms (80) |
| BURST | `BSM`, `BPS`, `BFS`, `BFM`, plus `RBC`, `RBM`, `RDC`, `RDM` (shared reverse) | `BST` burst steer (1000), `RMD` |
| LONG | `LBM`, `LDM`, `LFS`, `LFM`, plus `RBC`, `RDC` (shared) | `LWM` stop wait ms (2000), `LFT` forward steer (700), `RNM` |
| Triggers (shown, read-only in the panel) | `CFD`, `STK`, `STL`, `WDD`, `WDT`, `WMT` | after UMB-64 `STK`/`STL` are ms |

All maneuver times are already ms; UMB-64 converts the tick thresholds. New settings are ms or mm, never ticks. Commands `RBC`/`RDC` are open loop (ESC µs map, `car.c:165-182`), so the result line carries the battery voltage and a calibration is tagged with it.

### 7.2 Guided step procedure (one maneuver)

1. **Setup.** Fresh battery; `$CFG` snapshot is stored by the panel; IMU gyro calibration on level ground (existing menu). Yaw check: car on the floor against a tile edge, `$IMU` heading read, rotate by hand 360°, read again; > 10° error → recalibrate before tuning.
2. **Stand check.** Wheels up: `BACK,env=stand,side=L` then `side=R`. Confirm the wheels turn toward the named wall side while reversing (wall left → wheels left → tail left, nose right) and that the reverse engages. This is UMB-27 step 0. Repeat for `BURST`/`LONG` with `dir=CW` and `CCW`.
3. **Floor, wall left.** Push the nose against a wall at about 30°, wall on the left. Panel: select BACK, wall L, press Run; 3 s countdown; the car escapes and drives off for `exit`.
4. **Read.** The result row next to the parameters shows PASS/FAIL, the failed criterion and a hint: `away` small → raise `RSM` or `RDM`; `end=timeout` → raise `RDM` or check `FOD`; `drev` too long → lower `RDM`/`RDC`; `restuck` → longer reverse or larger `RSM`; `no_reverse` → raise `RBM` or \|`RBC`\|; `side_ok` false → check the 45° sensors and `RSH`.
5. **Adjust** a parameter in place (`$SET`, not saved) and press Run again. Repeat 3–5.
6. **Wall right**, then head-on and the `start=approach` variant, same loop.
7. **Accept** at 3/3 per case: press **Save** (`$SAVE`). **Revert** sends `$LOAD` (back to NVS; it reverts every unsaved setting, the panel says so) and re-reads `$CFG`.
8. **Record** a row in [[testing/Test log]] and attach the run CSV (section 8.3).

Turnarounds: same loop in a taped corridor `w` = 950 mm (and the 1300 mm straight if 950 fails), car centred on the axis, `dir=CW` and `CCW`.

### 7.3 Guided sweep (optional)

In the panel or `hil_runner.py --profile mnv`: choose one parameter and 3–5 values. For each value: `$SET` → prompt "reposition the car" → Run → collect. Score = PASS count, then the margin (\|`dyaw`\| above the minimum, `w − lat`, time). The best value is proposed; the operator confirms → `$SET` + `$SAVE`, or Revert. Like `$TEST:pidtune` it suggests, it never saves on its own.

## 8. Reporting

### 8.1 Protocol (always on, race build included)

```
$T:MNV,phase=countdown|run|exit|done,kind=BACK        progress, one per phase change
$T:MNVP,t=840,x=-120,y=35,h=-12.4                     path point per tach pulse (≤ 12.5 Hz)
$TR:MNV,kind=BACK,env=floor,start=rest,side=L,dec=L,res=PASS,why=-,dyaw=-38.5,drev=-0.47,
  dtof=402,dfwd=0.75,lat=310,lon=820,end=clear,t=2980,tb=650,tn=80,tr=1600,nchg=2,steer_pk=600,
  v_pk=0.71,restuck=0,tof0=120/140/90/600/300/880,tof1=1450/1500/400/700/380/900,bat0=7.92,
  bat_min=7.41,lms=80,fw=2.0.22
$TDONE:mnv
```

The `$TR:MNV` line is one line (wrapped here), under the 384-byte `wifi_cmd_printf` buffer (`wifi_cmd.c:229`) [derived: about 330 bytes]. A cancelled run sends `$T:MNV,phase=aborted,src=<src>` with partial metrics and no `$TDONE`, like `$T:CAL,phase=aborted`. Bench builds also emit `$EV MNV` phase events as today. Exact field names belong to the interface step.

### 8.2 Web UI calibration panel (`esp8266/main/web_ui.cpp`)

A separate tab **Maneuver Cal**, not the full settings table:

- **Maneuver selector**: Stuck escape (BACK), Burst K-turn, Long turnaround, Race turnaround (`TURN`, shows which of the two `WMT` selects).
- **Run bar**: side buttons **Wall L / Wall R / Auto** (BACK) or **CW / CCW** (turnarounds), Floor/Stand toggle, start Rest/Approach, corridor `w`, **Run** (confirm dialog on floor), **STOP** always visible, countdown display.
- **Parameter block**: only the parameters of the selected set (section 7.1), generated from `settings_params.def`, value with range and unit, edited in place (`$SET` on change, amber "unsaved" marker), shared parameters marked "also used by BURST/LONG". Trigger settings read-only. **Save** (`$SAVE`) and **Revert** (`$LOAD` + `$CFG`). Editing is disabled while a run is active.
- **Last result** beside the parameters: PASS/FAIL/MARGINAL badge, failed criterion, hint, key numbers.
- **Path canvas**: the `$T:MNVP` path with the swept body, start pose, corridor lines at ±`w`/2.
- **History**: last 20 runs (browser `localStorage`) with the parameter values used; **CSV** download.

### 8.3 Test log CSV

`data/bench/<date>-mnv/mnv_runs.csv`, one row per run: `date,fw,commit,build,kind,env,start,side,dir,w,res,why,dyaw,drev,dtof,dfwd,lat,lon,end,t,nchg,steer_pk,v_pk,restuck,bat0,bat_min,<all set parameters>,operator_note`. One summary row per session in [[testing/Test log]].

### 8.4 Generated calibration sets (owner addition)

A new optional macro in `shared/settings_params.def`, outside the groups:

```c
SETTINGS_CAL_SET(MNV_BACK,  "Stuck escape", "RBC RBM RNM RDC RDM RSM RSH RMD", "CFD STK")
SETTINGS_CAL_SET(MNV_BURST, "Burst K-turn", "BSM BPS BST RBC RBM RNM RDC RDM RMD BFS BFM", "WDD WMT")
SETTINGS_CAL_SET(MNV_LONG,  "Long turn",    "LWM RBC LBM RNM RDC LDM LFT LFS LFM", "WDD WMT")
```

Arguments: id, label, editable keys, read-only keys. A list (not a per-parameter tag) because `RBC`/`RDC`/`RDM` belong to several sets. `tools/gen_settings.py` rejects an unknown key and emits the web set table (as for the parameter table); `--check` keeps it in sync in CI. Firmware consumers that do not define the macro get an empty default at the top of the file, so existing X-macro expansions are unchanged. Before T4 adds the new keys, the sets list only existing ones.

### 8.5 OLED (recommended: minimal version)

Tests menu → **Maneuver** → choose set → choose side/direction → **Run** (same `$MNV` path, countdown on screen, click = stop). Result screen: PASS/FAIL, `why`, `dyaw`, `drev`. **Params** opens the existing edit screen on the set's keys only (array generated from `SETTINGS_CAL_SET` in `src/settings_menu.c`), then Save / Revert. Reason: on the floor the phone is often not at hand, and the encoder menu already has the edit screen (`src/screens/screen_edit.c`). No path plot and no history on the OLED.

## 9. Host, SIL and HIL testability

- **Host unit** (`tests/test_mnv_eval.c`, new): synthetic traces → metrics and verdicts: straight reverse, ideal K-turn (180°, known `lat`), slip (pulses with zero yaw), wall-left vs wall-right signs, MARGINAL band, line formatting ≤ 384 bytes.
- **Host integration** (`tests/test_maneuver.c`, existing fakes of control.c): scripted ToF per tick (wall left / right at 30°), assert IDLE → `MNVTEST` → IDLE, latched side, phase order, `$STOP` mid-reverse neutralises and ends with `aborted`, caps, NAK when blind/cutoff/busy, `$SET` refused during a run, re-stuck in the exit window ends the run without a second maneuver.
- **SIL** (after the virtual-robot milestones): scenarios `mnv_back_wall_{left,right}_{0,30,60}`, `mnv_turn_corridor_950_{cw,ccw}` with `commands: [{t: 0.5, cmd: "$MNV:BACK,side=L"}]`. New oracle `mnv_selfcheck`: the firmware verdict matches the model truth (true yaw, true swept footprint, no contact), and the reported `dyaw`/`lat` are within the error stated in section 5. This measures the self-measurement error before trusting it on the floor.
- **HIL** (`tools/hil_runner.py --profile mnv --allow-motor`, UMB-27): step 0 steer sign confirmation by the operator, then the cases wall L/R × CW/CCW and the turnarounds, prompts between runs, JSON report like the other profiles, optional sweep.

## 10. Implementation tasks

| # | Task | Depends on | Size |
|---|---|---|---|
| T1 | `src/mnv_eval.{c,h}`: odometry, swept footprint, criteria, result formatter + host unit tests | — | M |
| T2 | Control `MNVTEST` mode: start/poll API, caps, front guard, re-stuck end, `$SET` lock, host integration tests | UMB-11 merged, T1 | M |
| T3 | `$MNV:` parser, `tests.c` entry, preconditions, countdown, `$T`/`$TR` lines; [[wifi-protocol]] section | T2, interface review | S |
| T4 | Promote `RSM RSH RMD RNM BST LWM LFT` to settings (defaults = today's constants, no behaviour change) | Q4; coordinate with UMB-64 | S |
| T5 | `SETTINGS_CAL_SET` macro + generator + web set table + `--check` | T4 (or existing keys first) | S |
| T6 | Web UI Maneuver Cal tab (8.2) + JS tests in `esp8266/test/web_ui` | T3, T5 | M |
| T7 | OLED minimal maneuver menu (8.5) | T3, T5 | S |
| T8 | `hil_runner.py --profile mnv` (UMB-27) | T3 | S |
| T9 | Docs: [[control-algorithm]] maneuver section, [[tuning-guide]] calibration procedure, Test log CSV | T3 | S |
| T10 | SIL scenarios + `mnv_selfcheck` oracle | virtual robot M2+ | M |
| T11 | Floor calibration session with the owner; values recorded in an ADR | T6 or T8 | owner |

UMB-64 is not blocking: the tests report ms; the read-only `STK`/`STL` display follows whatever unit the `.def` has. UMB-11 must be merged first (it is on `feature/zephyr-v4.4`, not pushed).

## 11. Risks

| Risk | Mitigation |
|---|---|
| Self-measurement error gives false PASS/FAIL (gyro sampled at 12.5 Hz, 94 mm pulses, wheel slip) | MARGINAL band, `dtof` cross-check, yaw hand check, SIL `mnv_selfcheck`, tape corridor for the eye |
| Test from rest differs from a race escape (ESC brake vs reverse from rest) | stand test measures it; `start=approach` variant reproduces the race trigger |
| Blind reverse hits something | reverse distance and time caps, countdown, foam on the tail, operator STOP |
| `BFS` 2.5 m/s at full lock is violent on the floor | stand first, overspeed abort, Q3 |
| Open-loop `RBC`/`RDC` drift with battery voltage | voltage in every result; re-check when the start voltage differs by > 0.4 V; closed-loop reverse is a later option |
| Flash wear from repeated saves | Save only on accept; runs use `$SET` |
| Race-image exposure | IDLE only, same guard as `$TEST`; nothing changes in RUN |

## 12. Owner questions

1. ~~Include `$MNV` in the race image?~~ **Decided 2026-12-13: bench builds only** (P4).
2. Accept the default thresholds: BACK \|`dyaw`\| ≥ 15°, drive-off 2 s and ≥ 0.3 m without re-stuck, reverse ≤ 0.6 m; turnaround 180 ± 30°, `lat` ≤ `w` − 150 mm, ≤ 4 s / 6 s; acceptance 3/3 per case?
3. Burst forward at 2.5 m/s with full lock: test as is behind the stand-first rule, or lower `BFS` before floor tests?
4. Promote the hard-coded constants (steer 600, hysteresis 50 mm, min reverse 130 mm, neutral 80 ms, LONG wait 2000 ms, burst 1000, LONG forward 700) to settings so they can be calibrated?
5. Target corridor for turnarounds: 950 mm (narrowest straight) or the place where wrong-direction actually happens (corners up to 1750 mm)?
