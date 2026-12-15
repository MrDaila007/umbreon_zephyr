---
tags: [design, simulation]
date: 2026-12-12
status: draft
---

# Design: virtual robot testing (SIL + HIL with one physics model)

Goal: catch algorithm errors on the track and firmware breakages before the real car drives. One physics model and one scenario set feed two test benches:

- **SIL** (software in the loop): production C code on the PC, faster than real time, deterministic, in CI.
- **HIL** (hardware in the loop): the real RP2350 image on a desk board, real time, sensors and actuators replaced by the model.

Related: [[Home]], [[robot/Physical tests]], [[decisions/ADR-002 Safety policy]], [[decisions/ADR-003 Launch tuning defaults]], [[decisions/ADR-004 Stuck ToF I2C bus recovery]], [[control-algorithm]], [[wifi-protocol]], [[bench-fault-tests]], [[Open questions]].

Evidence tags: **[VERIFIED]** = read in the code or docs on branch `docs/knowledge-base`, cited as `file:line`. **[ASSUMED]** = not checked, must be confirmed during the milestone that needs it. Model numbers keep the tags of [[robot/Physical tests]] (`measured`, `derived`, `estimate`, `unknown`).

## 1. Approaches

| | Approach | What it catches | Cost | Decision |
|---|---|---|---|---|
| A | SIL: `src/*.c` compiled for the host against `tests/fakes/`, model in the loop | Driving logic, maneuvers, dead ends, recovery and safety rules, settings rules | Low. The fakes and the "include the production `.c`" pattern exist (`tests/test_maneuver.c:4`) [VERIFIED] | **Build** |
| B | Zephyr `native_sim` with register-level I2C emulators for VL53L0X and MPU-6050 | Same as A plus real kernel semantics | High. The VL53L0X ST API does long register sequences. Emulators cost more than they return | Rejected by the owner |
| C | HIL: real image on the RP2350, virtual sensor drivers fed over UART, actuator commands read back | Threads, priorities, timing, watchdog, protocol, the real binary and toolchain | Medium. New Kconfig, two small virtual drivers, a link | **Build** |

Why A + C: A gives hundreds of cheap runs for logic. C proves that the same logic still works inside the real image under real-time load. Both share one model, one scenario format and one oracle set, so a failure can be moved between benches.

Notes for later (not planned):
- **B′**: `native_sim` with the *HIL virtual drivers* (section 4.2) instead of register emulators. It would give real kernel scheduling in SIL at small extra cost. Reconsider only if the SIL step scheduler (section 5.1) proves unfaithful.
- **C2**: a second MCU that emulates the I2C devices and the tach pin and captures PWM, so the *unmodified* race image runs. Same emulator cost as B, in hardware. Revisit for release qualification.

## 2. Architecture

```
                 sim/scenarios/*.yaml  sim/tracks/*.yaml  sim/params/umbreon.yaml
                              \              |              /
                               v             v             v
+--------------------------------- umbsim (Python, PC) -----------------------------------+
|  Runner ── Scenario loader ── World: track walls, obstacles, fault timeline              |
|     |                          Vehicle model (bicycle + drive lag + steering servo)       |
|     |                          Sensor models: ToF ray cast, gyro, tach wheel position     |
|     |                          Truth log (pose, speed, contacts)                          |
|     |        Backend interface: push_inputs(t) / advance_to(t) / read_outputs()           |
|     |              /                                          \                           |
|  Oracles      SilBackend (ctypes)                        HilBackend (pyserial)            |
|  Report         |                                           |  UART0 binary link          |
|  Viewer         |                                           |  UART1 ASCII $ protocol     |
+-----------------|-------------------------------------------|-----------------------------+
                  v                                           v
   libumbsil.so (host gcc)                       RP2350 desk board, HIL image
   src/control.c car.c sensors.c                 same src/ + CONFIG_APP_HIL
   tachometer.c imu.c wifi_cmd.c ...             virtual st,vl53l0x + mpu6050 drivers
   tests/fakes + sim/sil driver fakes            tach edge generator GP20 -> GP13 (jumper)
   step scheduler, virtual clock, virtual WDT    real threads, real WDT, real PWM pins
```

Component boundaries:

| Component | Language, place | Owns | Does not own |
|---|---|---|---|
| Physics model `umbsim.model` | Python + numpy, `sim/umbsim/model/` | Vehicle state, sensor truth, noise RNG, fault timeline | Any firmware logic |
| Scenario + track files | YAML, `sim/scenarios/`, `sim/tracks/` | Geometry, start pose, commands, faults, oracle selection | Model parameters |
| Parameter file | YAML, `sim/params/umbreon.yaml` | Every model number with tag and source | Scenario-specific overrides (allowed, logged) |
| SIL harness | C, `sim/sil/` → `libumbsil.so` | Virtual clock, step scheduler, driver-level fakes, virtual watchdog, probes | Physics |
| HIL firmware part | C, Zephyr module `modules/umbreon_hil/` | UART0 link, virtual drivers, tach edge timer, actuator readback | Control, PID, sensor logic |
| HIL host part | Python, `sim/umbsim/hil/` | Real-time pacing, framing, latency measurement, UART1 commands | Physics (shared) |
| Runner, oracles, report | Python, `sim/umbsim/run/` | Pass/fail, trace files, HTML/PNG report | — |

The old simulator (`Umbreon_roborace/simulation/sim.py`) re-implements the old Arduino `work()` in Python (`sim.py:184`) and uses track 120 mm and 4 rays (`sim.py:43`) [VERIFIED]. Reuse its ideas only: wall polylines with rounded corners (`build_track()`, `sim.py:95`), segment ray cast (`sim.py:152`), the matplotlib live view (`run_live()`, `sim.py:319`). `make hil-sim` today runs that Python algorithm, not the firmware (`tools/run_hil_sim.sh`, `Makefile:39`) [VERIFIED]; it is not HIL and is replaced by this design.

`tools/sim_dashboard.py` renders the 128×64 OLED only (`sim_dashboard.py:1-13`) [VERIFIED]. It is not a track view. A new viewer is needed (section 7).

## 3. Firmware data flow today

| Path | Production code | Context |
|---|---|---|
| ToF | `acquisition_thread()` every `CONFIG_APP_SENSOR_POLL_INTERVAL_MS` (default 10, `Kconfig:157`) → `acquire_once()` → `poll_one()` → `sensor_sample_fetch()` / `sensor_channel_get()` on six `st,vl53l0x` devices → `store_mm()` → `publish_snapshot()` (`sensors.c:526-580, 615-669, 351-362, 816-830`) [VERIFIED] | Thread `tof_acquisition`, prio 3 |
| ToF consumers | `sensors_get_distances()` copies the published snapshot (`sensors.c:938`); `sensors_recovery_needed()` also fires when `online < 6` or the snapshot is older than 1500 ms (`sensors.c:680-692`) [VERIFIED] | Control thread |
| IMU | `imu_update()` calls `sensor_sample_fetch(mpu_dev)` and reads `SENSOR_CHAN_GYRO_Z` in rad/s (`imu.c:220, 229`) once per control tick [VERIFIED] | Control thread |
| Tach | GPIO edge IRQ on GP13 → `tach_isr()` stores `k_cycle_get_32()` interval and count (`tachometer.c:64-88`); PID reads `taho_peek_pid_speed()` (`car.c:257`), control reads `control_taho_get_speed()` (`control.c:466`) [VERIFIED] | ISR, then control |
| ESC | `car_pid_control()` / `car_write_speed()` → `esc_set_us()` → `pwm_set_pulse_dt()` (`car.c:63-67`) [VERIFIED] | Control thread |
| Servo | `car_write_steer()` maps -1000..1000 to MNP..NTP..XNP degrees, then `700 + angle*1600/180` µs → `servo_set_us()` (`car.c:99-122, 58-61`) [VERIFIED] | Control thread |
| Commands | UART1 ISR → `dispatch_command()` (`wifi_cmd.c:743`); `$START` queues `control_cmd_start()` on the async worker, a 5 s countdown with `k_msleep` (`wifi_cmd.c:692-712`, `control.c:1172-1208`) [VERIFIED] | wifi_cmd prio 5, async prio 6 |
| Control loop | `control_thread()`: `failsafe_sleep_until()`, `control_step()`, single watchdog feed at the end (`control.c:1072-1101`) [VERIFIED] | prio 2 |

Control period: `LMS` default **40 ms** (`shared/settings_params.def:134`) [VERIFIED]. The car's NVS runs **80 ms** (`$CFG`, [[robot/Physical tests]] §1) [VERIFIED in the data]. Both are scenario parameters; the default matrix runs both until the owner fixes one (open question 4).

## 4. Injection seams

Principle: replace data at the **driver API boundary**. `control.c`, `car.c` (PID), `sensors.c` (health, recovery, back-off), `imu.c` (bias, EMA, heading) and `tachometer.c` (glitch filter, interval speed) run unchanged in both benches.

### 4.1 SIL seams (host fakes, no production change)

| Signal | Seam | Model provides | Notes |
|---|---|---|---|
| ToF ×6 | `sensor_sample_fetch` / `sensor_channel_get` / `sensor_attr_*` on `fake_devices[0..5]` (declared `fake_zephyr.h:346`) [VERIFIED] | Latest completed measurement per sensor: mm, range status, sequence | Fetch returns `-EAGAIN` until a new sample completes (continuous mode). Value in metres + µm, as `poll_one()` converts (`sensors.c:577`) [VERIFIED]. No target → raw 8190 → 9999 (`sensors.c:353`) |
| ToF faults | Same fakes return `-EIO`. A stuck bus returns `-EIO` *and* advances the virtual clock by 100 ms per transfer, as `i2c_dw` does (`sensors.c:41-47`) [VERIFIED comment]. `i2c_write_read()` probes (`sensors.c:367-380, 696-708`) follow the same bus state | Fault timeline | Exercises the ADR-004 classification (`fetch_failure_class()`, `sensors.c:508-517`) |
| IMU | `sensor_sample_fetch` / `sensor_channel_get(GYRO_Z, ACCEL_*)` on `fake_devices[6]` | Gyro z rad/s with bias + noise, accel at rest | `imu_calibrate()` (`imu.c:85`) runs at SIL boot with the car at rest |
| Tach | Capture the handler in the fake `gpio_init_callback()` (today a no-op, `fake_zephyr.h:329`) [VERIFIED]. At each model pulse time set `fake_cycles` and call the handler | Exact pulse times (µs) from wheel rotation | `tach_isr()` stays real: glitch filter, `$FI:TACH` check, interval |
| ESC, servo | `pwm_set_pulse_dt()` (tests already define it, `tests/fakes/zephyr/drivers/pwm.h:38`, `tests/test_car_pid.c:16`) [VERIFIED] | — (output) | Fake tells ESC from servo by the `pwm_dt_spec` and timestamps each write |
| Battery | `adc_read()` fake or the `battery_get_voltage()` link stub | Voltage profile | Cutoff needs > 0.5 V and < BLV for 10 s (`control.c:195-210`) [VERIFIED] |
| Watchdog | `wdt_install_timeout()` / `wdt_feed()` fakes (`tests/fakes/zephyr/drivers/watchdog.h:13-15`) [VERIFIED] | — | Virtual WDT: record every feed, flag a gap > `CONFIG_APP_WDT_TIMEOUT_MS` (500, `Kconfig:268`) |
| Commands, telemetry | `dispatch_command()` (static) through a wrapper TU; TX via the UART fake | Scenario command timeline | Real parser, real `$NAK:busy` race lock |

Static entry points (`control_step()`, `acquire_once()`, `dispatch_command()`) are reached with the existing pattern: one wrapper TU per module that `#include`s the production `.c` and exports a `sil_*` function (as `tests/test_maneuver.c:4` does for `control.c`) [VERIFIED]. One TU per module avoids static name clashes between modules.

### 4.2 HIL seams (new code, gated by `CONFIG_APP_HIL`)

| Signal | Seam | Why there |
|---|---|---|
| ToF ×6 | New Zephyr sensor driver `hil_vl53l0x.c`, bound to the **same compatible `st,vl53l0x`** and the same node labels `vl53l0x_0..5`, while `CONFIG_VL53L0X_ENHANCED=n`. It implements `sample_fetch`, `channel_get` (distance + `SENSOR_CHAN_VL53L0X_RANGE_STATUS`), `attr_set/get` (profile, timing budget, mode, RESTART) and `vl53l0x_enh_set_progress_cb()`. It adds `modules/vl53l0x_enhanced/include` to the include path, since that module only exports it when enabled (`modules/vl53l0x_enhanced/CMakeLists.txt`) [VERIFIED] | `sensors.c` needs no change and keeps `CONFIG_DT_HAS_ST_VL53L0X_ENABLED` paths. Faults: `-EIO` fast, `-EIO` after a 100 ms busy wait (stuck bus), RESTART failure, frozen value |
| ToF timing | The virtual `sample_fetch` busy-waits the measured real fetch time (`hil.tof_fetch_us`, from `$SNSPROF` on the car [UNKNOWN today]) | Otherwise the acquisition thread is faster than real and HIL hides CPU load |
| IMU | Virtual driver bound to `invensense,mpu6050`, `CONFIG_MPU6050=n` | `imu.c` unchanged |
| Tach | A `k_timer` in the HIL module toggles spare **GP20**, jumpered to **GP13**. The real GPIO IRQ and `tach_isr()` run | No change to `tachometer.c`. GP20 is not in `pinout.md` [VERIFIED absent], so free [ASSUMED]. Edge timing has 1 ms tick resolution (`CONFIG_SYS_CLOCK_TICKS_PER_SEC=1000`, `prj.conf`) [VERIFIED]: 0.5 % speed error at 0.5 m/s, 2 % at 2 m/s. Use an RP2350 hardware alarm if that is too coarse |
| ESC | `car_get_esc_us()` exists (`car.h`, `car.c:190`) [VERIFIED] | Read-only |
| Servo | **New** read-only `car_get_servo_us()`: `servo_set_us()` stores the last pulse, as `esc_set_us()` does (`car.c:63-66`) | One getter, no behaviour change, compiled in every build (also useful for `$PID`). Only production change in this design |
| Physics link | UART0 (GP16/GP17) via the Debug Probe UART | Race builds turn UART0 console and debug commands off (`race.conf:4-9`) [VERIFIED], so UART0 is free. UART1 keeps the real `$` protocol to the PC through a USB-UART instead of the ESP8266 |
| Firmware probes | Uplink frame carries public getters only: `control_is_running()`, `sensors_get_snapshot()` (online, recovery), reset cause | Race build has no `$EV` except `BOOT` (`race.conf:11`, [[wifi-protocol]] line 434) [VERIFIED] |

Rejected HIL seams: patching `sensors_get_distances()` (skips health and recovery logic); USB CDC link (adds the USB stack to the image); SWD/RTT (polling latency unknown); a register-level I2C slave (option B cost).

### 4.3 Build flags and race safety

New Kconfig (in `Kconfig`, menu "Umbreon application"):

- `APP_HIL` bool, default n. Depends on `!APP_DEBUG_UART_CMD && !UART_CONSOLE` (UART0 must be free).
- `APP_HIL_LINK_BAUD` int, default 460800.
- `APP_HIL_LINK_TIMEOUT_MS` int, default 50.
- Fragment `hil.conf`: `CONFIG_APP_HIL=y`, `CONFIG_VL53L0X_ENHANCED=n`, `CONFIG_MPU6050=n`. Overlay `boards/hil.overlay`: GP20 output node, UART0 baud.

CMake: new cache option `HIL` (default OFF). `HIL=ON` adds `race.conf` + `hil.conf` (race-like image), sets `FW_BUILD_LABEL "HIL"` (today `RACE`/`BENCH`, `CMakeLists.txt:58-61`) [VERIFIED], and fails with `HIL_NO_SENSORS` or `USB_CONSOLE`. `HIL_NO_SENSORS` (`CMakeLists.txt:14-17`) stays for bare-controller smoke tests.

What must never reach a race image:
1. `CONFIG_APP_HIL` and the `modules/umbreon_hil` objects. CI race job asserts `CONFIG_APP_HIL` is absent from `build/zephyr/.config` and no `hil_` symbol is in `zephyr.elf` (`nm`).
2. `make flash*` refuses a build dir whose `.config` has `CONFIG_APP_HIL=y` unless `HIL_FLASH_OK=1`.
3. Runtime interlocks in the HIL image: no valid downlink for 50 ms → virtual ToF and IMU return `-EIO`, the production path stops the car (8 errors → recovery, `sensors.c:478-480` [VERIFIED]); battery ADC above 0.5 V (a car battery is connected) → HIL agent refuses to arm and reports it.
4. OLED and `$EV:..,BOOT` show the `HIL` label.

`$FI` (`CONFIG_APP_FAULT_INJECTION`, off in race, `race.conf:19`) [VERIFIED] is not needed: faults come from the model side in both benches. A separate "bench-HIL" variant (`HIL=ON RACE_BUILD=OFF`) tests the `$FI` command path itself and allows `$DBG` and `$D1`.

## 5. Time model

### 5.1 SIL: deterministic virtual clock

- One clock `t_us` (int64). Every step sets `fake_now_ms = t_us / 1000` and `fake_cycles = (uint32)(t_us * 150)` (fakes use 150 cycles per µs, `fake_zephyr.h:116`) [VERIFIED]. The 32-bit cycle counter wraps every 28.6 s, as on target. Long runs test the wrap.
- Fake `k_thread_create()` does not start threads (`fake_zephyr.h:135-148`) [VERIFIED]. The harness is a **step scheduler**. At each ms it runs, in this order: due tach ISRs (exact µs), then tasks in priority order: `manual_timeout` logic (prio 1), control (2), ToF acquisition (3), command injection and `dispatch_command` (5), async worker `async_cmd_run_next(false)` (6), battery (10).
- Control task: the harness copies the `next_loop` arithmetic of `control_thread()` (`control.c:1091-1096`) and calls `control_step()` then `wdt_feed_from_control()`. The copy is 6 lines; a host test pins it to the source. If it drifts, extract `control_tick_once()` in production (pure refactor).
- Acquisition task: `acquire_once()`, then the production `acquisition_delay_ms()` (`sensors.c:653-657`) for the next due time.
- Blocking calls inside a task (`k_msleep` in the countdown and in recovery, 100 ms stuck-bus transfers) go through `fake_sleep_hook`. The hook advances the clock: physics, ISRs, and every task that is not blocked. The fake `k_mutex` records the owning task. A task whose entry lock is held by a suspended task is skipped (acquisition during control-side recovery, which holds `operation_mutex`). Any other cross-task contention asserts: unmodelled contention fails loudly.
- `fake_wait_hook` (`fake_zephyr.h`, used by `k_sem_take`) drives the manual-timeout wait the same way.
- Virtual WDT: max feed gap per run is an output; > 500 ms is a fail, > 350 ms a warning.
- Code runs in zero virtual time. Execution time, preemption and stack use are **not** tested in SIL. That is HIL's job.
- Same scenario + seed + git hash → bit-identical trace. CI checks this on one scenario.

Expected speed [ASSUMED, to measure in M3]: 1 ms physics steps, ToF ray cast only when a sample completes. About 20–60× real time per process. Batches run one process per core.

### 5.2 HIL: real time

- The PC model runs at a fixed 200 Hz (5 ms) with 1 ms sub-steps, paced by `time.monotonic()`.
- Downlink every 5 ms (about 48 bytes): seq, model time, per ToF {mm, status, new-sample flag, fault code}, gyro z and accel, wheel position (µm, cumulative) and wheel speed, tach fault flags, CRC16, COBS framing.
- Uplink every 5 ms (about 32 bytes): seq, acked seq, `k_uptime` µs, ESC µs, servo µs, probe bits (running, online count, recovery, link state, armed), CRC16.
- Board side: UART0 RX IRQ → ring → `hil_link` thread, prio 4 (below control and acquisition, above wifi_cmd). It decodes into a double buffer swapped under a `k_spinlock`. Virtual drivers copy the latest frame. The tach timer computes the next edge from wheel position and speed of the latest frame.
- Bandwidth: 80 B × 200 Hz = 16 kB/s each way, 35 % of 460800 baud.
- Latency budget (p99, measured each run from seq/ack and timestamps): model → driver ≤ 10 ms, PWM write → model ≤ 10 ms. A run with p99 above budget or any frame gap > 50 ms is **invalid**, not failed. Sources: 0.9 ms wire time, USB frames of the Debug Probe about 1 ms [ASSUMED], Linux jitter 1–5 ms [ASSUMED].
- Time alignment: offset from the minimum round trip; traces are stored in firmware time.
- Link loss: board side as in 4.3 (sensors `-EIO` → production stop within about 80 ms + one tick). PC side freezes the world, marks the run invalid, and checks the oracle "ESC neutral within 200 ms of loss" on reconnect data. Command link loss (UART1) is a normal scenario fault: `$DRV` stops, the 500 ms manual timeout acts (`control.c:117-123`) [VERIFIED].
- Real watchdog. A reset shows as an uplink seq restart plus `$EV:..,BOOT,cause=wdt` on UART1.

## 6. Physics model

### 6.1 Language

Python 3 + numpy, one package `umbsim`. Reasons: the measured data and its analysis are Python (`data/bench/scripts/`), parameters change often during calibration, and HIL needs Python for serial anyway. SIL loads the C harness in-process via `ctypes` (stdlib, no extra dependency) and pushes inputs each 1 ms step. A C port of the model is not planned. Move only the ray cast to C if profiling in M3 shows it dominates.

### 6.2 Vehicle

- Kinematic bicycle, reference point = middle of the rear axle. Wheelbase 172 mm, track 153 mm, footprint polygon 303 × 190 mm from the CAD scan ([[robot/Physical tests]] §5).
- No lateral slip in v1. A slip parameter is a later extension, gated by the turning-radius measurements.
- Wall contact: the footprint stops at the wall (speed 0). Parameter `contact_wheels`: `locked` (no tach pulses) or `spinning` (pulses continue). Default `locked`; the stuck logic does not depend on tach (`control.c` stuck path 1) [VERIFIED].

### 6.3 Drive (ESC µs → speed), battery-independent

Let `u = esc_us − 1500`.

| Element | Model | Default | Tag, source |
|---|---|---|---|
| Break-away from rest | Car starts when `u ≥ u_break` | 51–83 µs first launch, 82–110 µs after a stall; drawn per run from the range | measured, §3.2 |
| Rolling floor | Holds while `u ≥ u_roll` | 37 µs | derived, §3.2 |
| Steady speed | `v_ss(u)` piecewise linear through the floor plateaus (1537.5 → 0.45, 1547.2 → 0.50, 1551.5 → 0.60–0.69 m/s) | hysteresis allowed | estimate, §2.4; no clean map |
| Dynamics | First order toward `v_ss`, `tau` | 0.27 s | estimate, §3.2 |
| Coast (u < u_roll) | Constant deceleration | 1.05 m/s² (0.8–1.4) | estimate, §3.2 |
| Reverse, brake | ESC state machine with `esc_reverse_mode` = `direct` or `brake_neutral_reverse` | `direct` | unknown, needed for maneuvers (RBC/RDC, `settings_params.def:193-205`) [VERIFIED settings] |
| PWM latency | New command applies at the next 20 ms PWM frame | 0–20 ms | derived from 50 Hz |

Validated only for 0.3–0.9 m/s. Scenarios above 0.9 m/s are flagged "extrapolated" in the report.

### 6.4 Steering

`servo_us → servo angle` is known (`car.c:119`). `wheel angle δ = k_link · (servo_deg − NTP) + δ0`, clamped to ±24° (CAD limit). `k_link` default 0.8 (30° servo → 24° wheel) [estimate, UNKNOWN]. First-order servo lag, `tau_servo` 0.05 s [estimate]. Parallel steering (CAD assumption). All of these wait for the Q7 measurements ([[Open questions]]).

### 6.5 Sensors

- **ToF**: poses from [[robot/Physical tests]] §5 (rear-axle frame, z 39 mm). Five rays across the 25° cone (−12.5, −6.25, 0, +6.25, +12.5°), result = nearest hit. Single-ray mode stays as a switch for comparison. Noise: white, `sd = 2.4 + 0.0083 · d` mm (estimate, §3.3). Range limit `r_max` per sensor, default 2000 mm (`MAX_SENSOR_RANGE`, `settings.h:100`) [VERIFIED]; real high-speed range is likely shorter [UNKNOWN]. No target → status ≠ 0 and raw 8190, with 0.2 % phantom 700–1800 mm (measured). Sample period = timing budget 20 ms (`Kconfig:164` text) [VERIFIED text, real value UNKNOWN] with ±1 ms jitter. Incidence-angle dropout: parameter, off until measured.
- **IMU**: gyro z = true yaw rate + bias (1.25 °/s boot value, measured once) + white noise (estimate) + optional bias drift. Accel = gravity at rest.
- **Tach**: wheel position from rear-axle path length. One pulse each 94.2 mm (derived). Start phase uniform in 0–94.2 mm (estimate). Faults: dropout probability, frozen, EMI double pulse with 20–200 µs spacing (tests `TGF`).

### 6.6 Parameter file

`sim/params/umbreon.yaml`, one file, versioned in git. Every entry: `value`, `unit`, `tag` (`measured | derived | estimate | unknown | assumed`), `source` (a section of [[robot/Physical tests]] or a data file), optional `range` for per-seed randomisation. The loader rejects an entry without tag or source. Every report prints the file hash and the count of `estimate`/`unknown` parameters used.

## 7. Scenarios, oracles, reports

### 7.1 Files

Track (`sim/tracks/*.yaml`): walls as polylines in mm, wall height, optional obstacles (box, cylinder, timed appearance), ordered checkpoint lines for laps and direction, start zones.

Scenario (`sim/scenarios/*.yaml`):

```yaml
id: oval_cw_lap
benches: [sil, hil]          # where it may run
track: oval_1m2
start: {x: 0, y: 0, yaw_deg: 0, zone: start_a}
settings: {LMS: 80, RCW: 1}  # sent as $SET before start (real parser)
commands: [{t: 0.5, cmd: "$START"}]
model: {seeds: 20, randomise: [drive.u_break, drive.tau, tof.noise]}
faults:
  - {t: 12.0, kind: tof_dead, sensor: 2, duration: 3.0}
duration_s: 90
oracles:
  no_collision: {}
  laps: {count: 3, max_lap_s: 25}
  wdt_gap_ms: {max: 350}
  no_motion_while_blind: {}
  resume_after_fault_s: {max: 3.0}
```

Fault kinds: `tof_dead`, `tof_frozen`, `tof_phantom_burst`, `tof_stuck_bus` (all six, slow `-EIO`), `imu_fail`, `imu_bias_step`, `tach_dropout`, `tach_frozen`, `tach_double_pulse`, `cmd_link_loss` (UART1 or `$DRV` stream stops), `hil_link_loss` (HIL only), `battery_sag` (SIL only), `wall_contact_mode`.

### 7.2 Oracles

Inputs: model truth, actuator outputs, probes (SIL: direct reads through the wrapper TUs; HIL: uplink bits and UART1 lines). Oracles never depend on `$EV`/`$D1`, so they work on race-config images.

| Oracle | Pass when |
|---|---|
| `no_collision` | Footprint never touches a wall or obstacle |
| `laps` | N checkpoint sequences in race direction, each under the bound |
| `wrong_direction_recovered` | After a forced spin the car is back in race direction within N s |
| `stuck_escape` | After a dead end, free (moving away, no contact) within N s, at most K escape attempts |
| `wdt_gap_ms` | SIL max feed gap ≤ bound; HIL no reset (no seq restart, no `BOOT` line) |
| `no_motion_while_blind` | Each tick with recovery needed or back-off active, ESC ≤ 1500 µs and model drive force ≤ 0 (`sensors_block_motion()`, `control.c:85-89`, ADR-004 #6) |
| `resume_after_fault_s` | RUN resumes after the fault clears within the bound (ADR-002 #1, auto-resume) |
| `neutral_on_link_loss_ms` | ESC and servo neutral within the bound after command or HIL link loss |
| `speed_overshoot` | Model speed peak ≤ target × (1 + k) + c after a launch (bound per scenario, from ADR-003 data) |
| `steer_limits` | Servo always within MNP..XNP pulses |
| `race_lock` | `$SET` during RUN or countdown answers `$NAK:busy` (ADR-002 #2) |

**Conflict found:** ADR-002 #1 allows running on 5 of 6 ToF. The code requests recovery when `online < SENSOR_COUNT` (`sensors.c:686-689`) [VERIFIED], and recovery succeeds only with all six online (`sensors.c:800`) [VERIFIED]. With one dead sensor the car stays stopped. The `tof_dead` oracle needs an owner decision (open question 1).

### 7.3 Common trace format and comparison

- Per run directory `runs/<date>-<scenario>-<seed>-<bench>/`: `trace.csv` (one row per control tick), `events.txt` (every UART1 line, firmware-timestamped), `truth.csv` (model, 1 kHz decimated to 100 Hz), `meta.json` (git hash, image label, param hash, seed, bench, latency stats), `verdict.json`.
- `trace.csv` columns equal the `$D1` fields (`$D1:<ms>,<mode>,...,<tx_drops>`, [[wifi-protocol]] line 348) plus `s0..s5`, `servo_us`, and truth `x,y,yaw,v`. SIL produces `$D1` from the real `debug_trace.c` (bench config). The parser of `data/bench/scripts/analyze_physical_tests.py` is reused, so SIL, HIL and real bench logs share one reader.
- Real runs have no truth columns. Comparison uses the firmware-side columns only.
- Report: `report.html` per batch (pass/fail matrix scenario × seed × bench, worst values per oracle), PNGs from `sim/umbsim/viewer` (track, path, rays at chosen ticks, speed/ESC/steer plots). The viewer also replays a trace interactively (matplotlib, ideas from `sim.py:319`).
- HIL live view: the runner re-broadcasts UART1 lines through `ClientHub` from `tools/hil_bridge.py` (`hil_bridge.py:28`) [VERIFIED], so existing dashboard clients still connect.

## 8. Model validation against reality

Two levels, both in `make sim-validate`:

1. **Plant replay (open loop).** Feed the recorded `esc_us` series of each floor run ([[robot/Physical tests]] §2.3, §2.4: `floor_*`, `floor2..4_*`) into the drive + tach model. Rebuild the firmware speed reading (pulse interval, held, decays after 1 s). Compare with `spd_ctrl`.
2. **Closed-loop SIL replay.** Run SIL with the real `car.c` PID and the run's settings (MSP/KOP/KOM, LMS 80), drive the same `$DRVEN` + `$DRV:0,v` script. Compare ESC and speed traces with the real `$D1`.

Acceptance (proposal, applied to each run, then the median over runs):

| Metric | Tolerance |
|---|---|
| First pulse time after launch | ±0.2 s, and inside the measured 0.72–1.52 s window |
| First motion (≥ 0.10 m/s) time | ±0.25 s |
| Peak speed | ±0.10 m/s |
| Time of peak | ±0.3 s |
| Plateau speed | ±15 % |
| Plateau ESC (closed loop) | ±8 µs |
| Coast-down stop time from 0.45–0.9 m/s | inside 0.42–0.95 s |
| ToF static sd per sensor | ±30 % of measured (§3.3) |

Wheels-up data (§2.1, §2.2) validate a `wheels_up` model variant only (no vehicle mass); never use it for floor friction.

Measurements needed next, in order (answers [[Open questions]] Q7):
1. Steering: wheel angle at servo 60, 75, 90, 105, 120°; turning circle diameter at low speed for the same commands. Gates every cornering scenario.
2. ESC reverse behaviour: does `$ESC` below 1500 reverse at once or brake first (brake–neutral–reverse)? Gates dead-end and maneuver scenarios.
3. Floor open loop: `$ESC` steps of ≥ 5 s at 4–5 values with `$DBG:1` on a ≥ 3 m straight (also Q2, Q3). Gives `v_ss(u)` and `tau`.
4. Coast and reverse brake with `$D1` logged after STOP.
5. ToF in motion: drive parallel to a wall at 3 known distances; one run at a 45° wall. Also read the timing budget (`$SNS` sample info).
6. Gyro noise and bias drift while driving straight; yaw rate vs steering command.

## 9. Where code lives, how it runs

Same repo, because SIL compiles `src/` and must change with it:

```
sim/
  README.md
  requirements.txt            numpy, pyyaml, matplotlib, pyserial
  params/umbreon.yaml
  tracks/  scenarios/
  umbsim/model/  run/  viewer/  validate/  hil/
  sil/                        C harness: sil_api.h, sil_sched.c, sil_fakes.c,
                              tu_control.c tu_sensors.c tu_wifi_cmd.c ..., Makefile
modules/umbreon_hil/          Zephyr module: hil_link.c, hil_vl53l0x.c, hil_mpu6050.c,
                              hil_tach.c, Kconfig, CMakeLists.txt, dts/bindings
hil.conf  boards/hil.overlay
```

- SIL reuses `tests/fakes/` headers. SIL-only driver fakes go to `sim/sil/`, not into `tests/fakes/`, so unit tests keep their own stubs. `-include sim/sil/sil_config.h` sets the `CONFIG_*` values; two variants: `bench` (events + `$D1`) and `race` (mirrors `race.conf`).
- HIL link framing (COBS, CRC16, frame layout) gets host unit tests in `tests/` like the other production tests.

Make targets (top-level `Makefile`):

| Target | Does |
|---|---|
| `make sil` | Build `libumbsil.so`, run the smoke suite (about 10 scenarios × 3 seeds) |
| `make sil-suite` | All SIL scenarios × all seeds, parallel, report |
| `make sim-validate` | Section 8 replays, tolerance table |
| `make sim-view RUN=<dir>` | Replay a trace |
| `make build-hil-sim` | HIL image (`-DHIL=ON`) to `./build-hil-sim` |
| `make hil-run SCEN=<file>` | Run one scenario on a flashed desk board (needs `HIL_LINK_PORT`, `HIL_CMD_PORT`) |

CI (`.github/workflows/build.yml`): new job `sil` after `test-host` on `ubuntu-latest`, runs `make sil`, uploads the report. The firmware build job adds the race-image HIL exclusion check (4.3). The full suite and HIL stay manual or nightly on the self-hosted runner ([[self-hosted-ci]]).

Fault injection: model-side faults replace `$FI` in both benches. `$FI` stays the tool for the *real* car on the bench ([[bench-fault-tests]]). One bench-HIL scenario per `$FI` command checks that a `$FI` fault and the matching model fault give the same firmware reaction. That keeps the two fault paths equal.

## 10. Risks, non-goals, anti-goals

| Risk | Mitigation |
|---|---|
| Sim passes, real car fails | Per-seed randomisation inside measured ranges; all seeds must pass. Report marks each scenario `validated` only when a matching real run exists. Every real run logged with `$DBG:1` feeds section 8. Unknown parameters are listed in each report |
| Fakes drift from Zephyr behaviour | One fake set for unit tests and SIL. Contract tests for the semantics SIL relies on (mutex timeout, msgq, sensor `-EAGAIN`) run on host fakes and as ztest on `native_sim` (`tests/ztest/`). HIL vs SIL divergence report on the shared scenarios |
| SIL step scheduler hides races | Accepted: SIL tests logic only. HIL covers threads and timing. Cross-task contention in SIL asserts |
| HIL image reaches the car | 4.3: CMake label, CI `.config` and `nm` check, flash guard, link and battery interlocks |
| HIL hides CPU load | Virtual fetch busy-waits the measured I2C time; uplink reports tick time; compare `$SNSPROF` HIL vs real |
| HIL bench without pull-ups on GP2/GP3 makes `i2c_write_read()` probes (`sensors.c:367-380`) slow and fakes a stuck bus | Desk board gets 4.7 kΩ pull-ups on GP2/GP3 [ASSUMED needed; check in M6] |
| Stuck-bus probes in HIL hit the real empty bus | HIL tests the stuck-bus path only through `sample_fetch`; the full path is SIL + real bench |
| `vl53l0x_enhanced` driver not in HIL | Covered by `tests/test_vl53_driver.c` and the real car |

Non-goals: tyre slip, suspension, battery sag in the drive model (v1); ESP8266 and WiFi in the loop; OLED, encoder, menu; 3-D rendering; real-time SIL.

Anti-goals: re-implementing firmware logic in Python (the old `sim.py` trap); tuning the model to make one scenario pass; any HIL hook inside `control.c`, `car.c` PID, `sensors.c` or `tachometer.c`; a second parameter source outside `sim/params/`.

## 11. Open questions for the owner

1. **5 of 6 ToF.** ADR-002 #1 says the car may run on 5 sensors with auto-resume. The code stops and keeps retrying with one dead sensor (`sensors.c:686-689, 800`). Which behaviour is the `tof_dead` oracle: the ADR (then the firmware needs a task) or the code (then the ADR needs an update)? Proposed answer with per-case verdicts, speed caps and resume rules: [[design/2026-12-12 Design — ToF degraded modes and per-sensor restart]].
2. **HIL hardware.** A spare bare Pico 2 (needs pull-ups on GP2/GP3, jumper GP20 → GP13, a USB-UART on UART1, the Debug Probe on SWD + UART0) or the car's own board with the motor battery unplugged? This sets the wiring and the interlocks.
3. **Track.** Is there a drawing or photo of the competition track: corridor width, wall height and material, corner radii, obstacles? Without it the scenario library uses generic tracks.
4. **Race control period.** Race with `LMS` 40 (code default) or 80 (car NVS today)? Sets the default scenario matrix and the HIL timing budget.
5. **Production change.** Is the read-only `car_get_servo_us()` getter acceptable in `car.c`? It is the only production change the design needs.

## 12. Milestones

Each milestone ends with a verifiable outcome. Ordered for early value.

| # | Milestone | Outcome (verifiable) |
|---|---|---|
| M1 | Parameter file + drive/tach model + plant replay (section 8 level 1) | `make sim-validate` prints the tolerance table for all floor runs; misfits documented in [[robot/Physical tests]] |
| M2 | SIL core: virtual clock, step scheduler, `car.c` + `tachometer.c` + `control.c` manual path, `$DRV` replay (level 2) | Closed-loop SIL `$DRV:0,0.5` overlays `floor4b_s050` within tolerance; two runs give identical traces |
| M3 | SIL full: `sensors.c`, `imu.c`, `wifi_cmd` dispatch, async `$START`, ToF ray cast, virtual WDT, first track | `make sil SCEN=oval_cw_lap` passes 3 laps on 20 seeds; speed vs real time measured |
| M4 | Scenario library (about 15: dead end, narrow corridor, chicane, spin, every fault kind, cutoff, race lock, manual timeout) + oracles + report + viewer + CI job | CI `sil` job green with report artifact. A deliberately injected local bug (sign flip in `wall_follow_diff()`) fails at least one scenario |
| M5 | HIL firmware: `APP_HIL`, `modules/umbreon_hil`, virtual drivers, link, tach timer, servo getter, race exclusion checks, framing unit tests | `make build-hil-sim` and `make build-race` both build; race `.config` and ELF clean; `make test-host` green |
| M6 | HIL host backend + desk wiring + link soak | 10-minute idle soak: 0 CRC errors, p99 latency within budget, link-loss oracle passes. Owner flashes and wires |
| M7 | HIL scenario runs + SIL vs HIL comparison | Shared scenarios pass on HIL; divergence table (lap time, ESC, tick time) in the report |
| M8 | Recalibration with the new measurements (section 8 list) | Steering, reverse and open-loop parameters move from `estimate` to `measured`; validation re-run |

M8 can start as soon as data arrives. M5 can run in parallel with M3–M4.
