# WiFi Command Protocol

## Transport

- Primary physical link: UART1 at 115200 baud (GP4 TX, GP5 RX)
- Debug physical link: UART0 at 115200 baud (GP16 TX, GP17 RX)
- Bridge: ESP8266 with custom firmware on UART1 (transparent serial-to-WiFi)
- Format: ASCII, prefix `$`, terminator `\n`
- Responses use the same format. They are copied to the debug UART only in a bench build with `CONFIG_APP_WIFI_DEBUG_UART_MIRROR=y` (default off); the race build has no UART0 console at all

### Line framing

- A line ends at `\n` or `\r`; `\r\n` counts as one terminator and empty lines
  are ignored. Lines may arrive split over any number of UART reads.
- Maximum line length is **511 bytes** (excluding the terminator). A longer line
  is discarded whole, up to and including its terminator, and answered with a
  single `$NAK:overflow`; it is never truncated and dispatched.
- **Garbage resync.** A line holding any non-printable byte (outside
  `0x20..0x7E`, except TAB) is garbage — typically ESP8266 boot output at the
  wrong baud — and is dropped silently. While the current line is garbage or
  overflowing, a `$` starts a new line, so `<junk>$STOP\n` still executes
  `$STOP` (an overflowed prefix is reported once with `$NAK:overflow`). A `$`
  inside a clean printable line (e.g. an ESP log `got $START`) is ordinary text
  and never becomes a command. Senders should still terminate lines with `\n`.
- If the firmware RX ring (512 bytes) overruns because the command thread was
  starved, the line in progress and everything up to the next terminator are
  dropped and reported with one `$NAK:overflow`; earlier complete lines are still
  executed, later lines are accepted again from the next line start.
- A line containing a NUL byte is discarded silently (a following `$` resyncs).
- The same framing applies to commands typed on the debug UART0
  (`CONFIG_APP_DEBUG_UART_CMD`); its `$NAK:overflow` goes out like every other
  reply.

## Command Reference

### Connection

| Command | Response | Description |
|---------|----------|-------------|
| `$PING` | `$PONG` | Connectivity check |
| `$HELP` | Command list | Print all available commands |

### Autonomous Control

| Command | Response | Description |
|---------|----------|-------------|
| `$START` | `$ACK` then `$STS:RUN` | Start autonomous mode (5 s countdown) |
| `$STOP` | `$ACK` then `$STS:STOP` | Stop all motors immediately; cancels a running `$TEST` and discards queued `$TEST`/`$START`. The STOP beep plays only if something was active or an output was not neutral; a repeated `$STOP` on an idle car is silent but still acked |
| `$STATUS` | `$STS:RUN`, `$STS:STARTING`, `$STS:MONITOR` or `$STS:STOP` | Query current state (`STARTING` = countdown) |

The 5-second countdown after `$START` allows the operator to place the robot
on the track. The robot begins driving when the countdown expires.

### Settings Management

| Command | Response | Description |
|---------|----------|-------------|
| `$GET` | `$CFG:KEY=VAL,...` | Dump all runtime parameters (see table below) |
| `$SET:KEY=VAL,...` | `$ACK` or `$NAK` | Set one or more parameters |
| `$SAVE` | `$ACK` or `$NAK:busy` | Persist current settings to NVS flash. Only while idle (no RUN/countdown/MONITOR/`$DRVEN`, no ToF recovery, no `$TEST`): the flash erase stalls code execution from flash |
| `$LOAD` | `$ACK` or `$NAK:no_saved_config` | Reload settings from NVS |
| `$RST` | `$ACK` | Reset all settings to compile-time defaults |

Setting keys and defaults — see [Configuration Parameters](#configuration-parameters).

Example: `$SET:KP=80,KI=30,SPD1=3.0`

`$SET` is atomic: unknown keys, malformed/overflowing numbers, NaN/Inf,
out-of-range values, or invalid final combinations return `$NAK:invalid_settings`
and leave every setting (including the active tachometer filter) unchanged.
Repeated keys use the last valid value. Cross-field constraints are checked after
all tokens: `1500 <= MSP <= XSP <= 2000`, `1000 <= BSP <= 1500`, and
`0 <= MNP <= NTP <= XNP <= 180`. Booleans/mode selectors accept only 0 or 1.
For example, `$SET:MSP=1800,XSP=1900` succeeds regardless of key order.
Menu edits use the same validation; an invalid edit remains on the edit screen.
Loading legacy NVS normalizes these invariants in RAM without writing flash.

### Manual Drive

| Command | Response | Description |
|---------|----------|-------------|
| `$DRVEN` | `$ACK` | Enable manual drive mode |
| `$DRV:steer,speed` | — | Drive command: steer (-1000..+1000), finite speed (0..5 m/s) |
| `$DRVOFF` | `$ACK` | Disable manual drive, stop motors |
| `$SRV:angle` | `$ACK`, `$NAK:bad_value` or `$NAK:busy` | Raw servo angle, `MNP`..`XNP` degrees; held 500 ms |
| `$ESC:us` | `$ACK`, `$NAK:bad_value` or `$NAK:busy` | Raw ESC pulse width, `BSP`..`XSP` µs; held 500 ms |
| `$SRVCAL:angle` | `$ACK`, `$NAK:bad_value`, `$NAK:busy` or `$NAK:disabled` | Servo calibration: raw angle `0`..`180` degrees regardless of `MNP`..`XNP` (the limits being calibrated). Same rules as `$SRV`: strict decimal, idle only, held 500 ms (a wizard resends every ~200 ms). Bench builds only (`CONFIG_APP_SERVO_CAL`); race builds reply `$NAK:disabled` |

Manual drive commands (`$DRV`) have a **500 ms safety timeout**. If no new
valid command arrives within that window, motor and steering are neutralized,
PID state is reset, and manual/autonomous/countdown/monitor/maneuver activity is
cancelled. A new `$DRVEN` is required before another `$DRV`, or use `$START`
for autonomous mode. `$DRV` alone cannot rearm. The deadline is enforced by a
separate priority-1 thread (2 KiB stack), independent of `LMS`, including 1000 ms.
Fresh commands recompute the deadline; malformed commands do not extend it.
A `$DRV` while already in manual drive only refreshes steer, speed and the deadline; it does not reset
per-mode state, so RUN CSV telemetry keeps its normal divider rate in `MANUAL`.
`$DRVEN`, `$DRVOFF`, `$START`, `$MONITOR`, and `$STOP` neutralize on transition.

`$SRV` and `$ESC` are raw bench commands. They bypass PID and are accepted
only while the car is idle (no RUN/countdown/MONITOR/`$DRVEN`, no recovery, no
low-voltage cutoff, no `$TEST`); otherwise `$NAK:busy`. The value must be a
plain unsigned decimal (digits only: no sign, spaces, hex or fraction) inside
the configured envelope, else `$NAK:bad_value` and nothing is written:

- `$ESC`: `BSP`..`XSP` µs (defaults 1460..1600). Neutral 1500 is always inside
  because `BSP <= 1500 <= XSP`. Deeper reverse needs the ESC brake-to-reverse
  sequence, so use `$TEST:esc` for that.
- `$SRV`: `MNP`..`XNP` degrees (defaults 60..120), the same raw angle space as
  the steering limits.

A raw output is **held for 500 ms**, like `$DRV`: if no further valid `$ESC` or
`$SRV` arrives within 500 ms of the last one, the ESC is set to neutral and the
servo to center (`NTP`), `$EV:<ms>,STOP,src=raw_timeout` is emitted (bench
builds with `CONFIG_APP_DEBUG_EVENTS`) and `$STS:STOP` is sent. Re-send
the command at least every ~400 ms to keep a value. While a raw output is held
the car is not idle, so `$SAVE`, `$BBOX`, `$TEST` and IMU calibration return
`$NAK:busy` / refuse; `$STOP` and every mode entry end the hold immediately.
`$START`, `$DRVEN` and `$MONITOR` also return `$NAK:busy` while a `$TEST` runs
(see [Diagnostic Tests](#diagnostic-tests)).
Malformed `$DRV` returns `$NAK:bad_drv`; a disabled/inhibited drive returns `$NAK:busy`.
A low-voltage cutoff also exits monitor mode and prevents rearming until the
configured low-voltage condition clears.

### Diagnostics

| Command | Response | Description |
|---------|----------|-------------|
| `$DIAG` | Multi-line | System diagnostics (sensors, IMU, battery, tachometer) |
| `$RECOVER` | `$T:SNS,phase=manual_recovery_start` then `manual_recovery_done,ok=...` | Stop and queue ToF recovery; duplicate requests return `$NAK:busy` |
| `$SNSPROF` | `$SNSPROF`, `$SNSHIST`, six `$SNSSTAT` lines | Acquisition timing, freshness and quality counters |
| `$SNS` | `$SNS:d0,d1,d2,d3,d4,d5,online=<n>,restarts=<n>` | Raw sensor distances (mm), sensors online, total sensor restarts |
| `$IMU` | `$IMU:ok=<0\|1>,yaw=...,hdg=...` | Yaw rate (°/s) and heading (°). `ok` = MPU-6050 initialized at boot, not the health of the last sample: a failing read (`$EV:..,IMU,state=fail`) keeps `ok=1` and freezes `yaw`/`hdg` |
| `$PID` | `$PID:KP=...,KI=...,KD=...,SPD=...,TAHO=<pulses>,TSPD=...,ESC=<us>` | PID gains; `SPD` = speed the PID sees (m/s, same estimate as `$D1` `spd_ctrl`), `TSPD` = count/EMA estimate (see `$D1` `spd_count`), `ESC` = current pulse |
| `$I2C` | `$I2C:VL53=<n>,MASK=<hex>,ADDRS=30-35,DEF29=<0\|1>,STUCK=<0\|1>` | Probe the six VL53L0X addresses. `STUCK=1`: a slow failed transfer showed a stuck i2c1; the probe stopped early and `MASK`/`VL53` are partial (unprobed sensors read 0, they are not known to be absent) |
| `$BAT` | `$BAT:voltage` | Battery voltage (V) |
| `$BEEP` | `$ACK` | Play default buzzer chime |
| `$BEEP:freq,ms` | `$ACK` or `$NAK:bad_beep` | Play buzzer tone, 100-5000 Hz, 10-2000 ms. Plain unsigned decimals; malformed or out-of-range values are refused, not clamped |
| `$SYS` | `$SYS:UP=..,BAT=..,MNP=..,XNP=..,NTP=..,LOOP=..,SNS=..,RST=<cause>,PFAULT=<0\|1>,WDTREF=<n>` | System info. `RST` = reset cause of this boot (see Boot Messages), `PFAULT=1` when a fatal-error record from the previous session is held in the black box, `WDTREF` = refused watchdog feeds from non-control threads (should stay 0) |
| `$BBOX` | `$BBH`, `$BBF`, `$BB`..., `$BBEND` or `$NAK:busy` | Black-box dump (see below). Only while idle (same rule as `$SAVE`); `$NAK:disabled` when `CONFIG_APP_BLACKBOX=n` |
| `$LOG:ON` | `$ACK` | Enable debug log forwarding |
| `$LOG:OFF` | `$ACK` | Disable debug log forwarding |
| `$DBG:<n>` | `$ACK` or `$NAK:bad_value` | Extended telemetry level 0-2 (see below); `$NAK:disabled` in race builds |
| `$DBG?` | `$DBG:<n>` | Query extended telemetry level |

`$DIAG` ends with `TXD=<n>`: messages dropped whole because the UART1 TX ring
and its overflow buffer were full (wraps at 2^32). TX is all-or-nothing per
message, so a dropped message never appears as a truncated line.

Text and menu recovery requests run in the control thread after neutralization.
Motion starts are rejected as busy until recovery completes. Recovery leaves the
car stopped and requires explicit rearming, including automatic recovery.
ToF acquisition/scanning is serialized with recovery; all snapshots remain readable.

#### ToF acquisition profiler

`$SNSPROF` returns eight lines from one copied snapshot: one `$SNSPROF` summary,
one `$SNSHIST`, and six `$SNSSTAT` lines in the existing sensor order. There is
no additional ACK. It works while stopped and performs no I2C operations.
Existing `$SNS`/CSV formats are unchanged; `$SNS` now reads the cached distances.

- Common `at`: response uptime in ms; use it to group interleaved lines.
- Summary: `period` is the configured acquisition period in ms; `n` is scan count;
  `over` counts scans taking at least one configured period; `last/min/max/sum`
  are scan times in us (sum is cumulative); `wait` is maximum operation-lock wait
  in ms; `online`, `recovery` (latched request), and `active` (recovery executing)
  describe sensor state. Scan times exclude lock wait and snapshot publication,
  but include preemption, readiness checks, reads and optional health scans.
- Histogram `bins`: cumulative counts for scan times <=500, <=1000, <=2000,
  <=5000, <=10000, <=20000, <=50000, and >50000 us; disjoint buckets.
- Per sensor: `i`, `mm`, `seq` (complete acquisitions), `age` (ms since the last
  complete host read, -1 if unavailable), `available` (sample since last reset),
  `status` (ST optical range status; 0 means valid), `attempt`, `empty` (EAGAIN),
  `err` (fetch/channel failures, including interrupt-clear failure), `invalid`
  (completed reads with nonzero range status), and `budget` (read-back timing
  budget in us; 0 when not configured). Optical status is diagnostic: existing
  distance clamping/sentinel policy is retained. Timestamp is not exposure time.
- Counters are cumulative since boot, not reset on recovery, and wrap modulo
  2^32; `sum` is 64-bit. Recovery verification reads count towards per-sensor
  counters but not regular scan timings. Do comparisons without intervening recovery.
- Poll this diagnostic at most once per second for measurements. Compute fresh
  Hz as `1000 * delta(seq) / delta(at)` and optical-valid Hz from
  `delta(seq) - delta(invalid)`. Report ages/errors as well as rate. This adds
  roughly 1 KB per response to the normal telemetry load; lost/missing lines
  must be excluded rather than interpreted as zero counts.

Build the default with `make build-bench`; compare using
`make build-bench SENSOR_POLL_MS=5 BENCH_BUILD_DIR="$PWD/build-bench-5ms"`.
This changes acquisition only; `$SET:LMS=...` still changes the control period.
The 5 ms configuration needs target timing/quality measurements before selecting
it for driving. I2C stays at 400 kHz maximum and optical budget at 20 ms.

When logging is enabled, debug messages from any module are forwarded over
WiFi with the `$L:` prefix: `$L:message text here`.

### Diagnostic Tests

| Command | Description |
|---------|-------------|
| `$TEST:lidar` | Continuous sensor readings for 10 s |
| `$TEST:servo` | Sweep servo through full range |
| `$TEST:taho` | Display tachometer readings for 5 s |
| `$TEST:esc` | Ramp ESC speed up and down |
| `$TEST:speed` | PID step response test |
| `$TEST:autotune` | PID auto-tuning (Ziegler–Nichols style, wheels up) |
| `$TEST:pidtune` | On-track FOPDT + IMC/PI suggestions (car on track, reactive steer) |
| `$TEST:reactive` | Reactive steering test (no PID) |
| `$TEST:cal` | ESC calibration sequence |

**Motor tests:** elevate the car for `esc`, `speed`, `autotune`. **`pidtune`** is
meant for the real track (low-speed steps, safety speed cut at ~0.5 m/s).

Tests run one at a time on the `wifi_async` worker thread.

- **Start:** only the names above are accepted (exact, lowercase); anything else
  returns `$NAK:unknown_test`. A test starts only while the car is idle (no
  RUN/countdown/MONITOR/`$DRVEN`, no ToF recovery), with no battery cutoff
  latched, no other test running and nothing queued; otherwise `$NAK:busy`.
  The worker re-checks this when it dequeues the test and replies `$NAK:busy`
  if a stop or mode change happened in between.
- **Stop:** every stop source cancels a running test immediately: `$STOP`,
  OLED STOP/click on the test screen, encoder long hold, battery cutoff, ToF
  recovery start (automatic or `$RECOVER`), `$DRVOFF`. The stop source writes
  ESC neutral and servo center first; the test's own actuator writes are
  refused from that moment and its sleeps return at once, so it exits without
  driving the ESC again (no `$TDONE`). Stop sources also discard every queued
  `$TEST`/`$START`. An interrupted `$TEST:cal` saves nothing, keeps `CAL` and reports
  `$T:CAL,phase=aborted`.
- **While a test runs:** `$START`, `$DRVEN`, `$MONITOR`, `$SRV`, `$ESC` and
  another `$TEST` return `$NAK:busy` (as do `$SAVE`/`$BBOX`). The OLED stays on
  so the running-test screen's click-to-stop works.
- **Events:** `$EV:..,TEST,name=<test>,state=start`, then `state=end` or
  `state=cancelled,src=<wifi|menu|encoder|cutoff|recovery|recover|neutral>`
  (`neutral` = `$DRVOFF`).

### Track Learning

Not implemented in this firmware: there is no `$TRK` handler, so `$TRK:*`
lines are ignored like any unknown command. (Removed from this document on
2026-12-10; the ESP8266 web UI Track tab is to be removed, UMB-33.)

### Telemetry Stream

When the robot is running (autonomous or manual), it streams CSV telemetry
at approximately 25 Hz:

```
#ms,s0,s1,s2,s3,s4,s5,steer,speed,target,yaw,heading
```

| Field | Unit | Description |
|-------|------|-------------|
| ms | ms | Timestamp (uptime) |
| s0–s5 | mm | Sensor distances (HR, FR, R, L, FL, HL) |
| steer | -1000..+1000 | Steering command |
| speed | m/s | Measured speed |
| target | m/s | Target speed |
| yaw | °/s | Yaw rate |
| heading | ° | Integrated heading |

### RUN Sub-State Stream

During autonomous mode, the robot sends sub-state telemetry at 5 Hz (every
200 ms) plus on entry/exit of recovery maneuvers (`go_back`, wrong-direction):

```
$RUN:<state>,<stuck_time>,<turns>,<how_clear>,<diff>
```

| Field | Type | Description |
|-------|------|-------------|
| state | 0–6 | 0=CLEAR, 1=BLOCKED, 2=STUCK_WAIT, 3=REVERSE, 4=WRONG_DIR, 5=STALL, 6=SENSOR_RECOVERY |
| stuck_time | int | Time the front has been blocked (ms; escape triggers above `STK`). Before FW 2.0.24 this was a tick count |
| turns | float | Integrated heading change (°), triggers wrong-dir at `WDD` |
| how_clear | 0–2 | Number of front sensors detecting an obstacle |
| diff | int | Steering decision value (after coefficient) |

### Debug Event Log (`$EV`)

Bench builds (`CONFIG_APP_DEBUG_EVENTS=y`, default) emit one line per state
transition, never per tick. Race builds (`race.conf`) disable it.

```
$EV:<uptime_ms>,<CODE>[,k=v,...]
```

| Code | Payload | Emitted when |
|------|---------|--------------|
| `MODE` | `from=<mode>,to=<mode>` | Control mode changes (checked once per control tick). Modes: `IDLE`, `COUNTDOWN`, `RUN`, `MANUAL` (`$DRV`), `MONITOR`, `RECOVERY` |
| `MNV` | `phase=<phase>,steer=<cmd>,esc=<us>` | Maneuver phase changes; `steer` is the last steering request (-1000..1000), `esc` the last ESC pulse |
| `STUCK` | `fl=<mm>,fr=<mm>,ticks=<n>` | Sensor-confirmed stuck trigger (front-left/right distances, stuck counter) |
| `STALL` | `spd=<m/s>,tgt=<m/s>` | Motor-stall trigger (measured vs commanded speed) |
| `WRONGDIR` | `mode=imu\|sensor,turns=<v>` | Wrong-direction trigger with the accumulator that fired |
| `STOP` | `src=wifi\|menu\|encoder\|drv_timeout\|cutoff\|recovery` | Motion neutralized; `wifi` = `$STOP`, `menu` = OLED STOP, `encoder` = long hold while running, `drv_timeout` = no `$DRV` for 500 ms |
| `SNS_REC` | `state=start,manual=0\|1` / `state=end,ok=0\|1,online=<n>` | ToF array recovery start/end. After a failed or aborted recovery (dead i2c1) the next attempt waits 500 ms, 1 s, then 2 s (success resets); no events meanwhile and the car stays stopped (`$RECOVER` is not delayed) |
| `SNS_OFF` / `SNS_ON` | `idx=<0-5>` | One sensor goes offline/online (restart result) |
| `I2C_REC` | `rc=<errno>` | The acquisition worker hit a stuck i2c1 (slow failed transfer), aborted its scan, marked all six sensors not valid (`SNS_OFF` x6, `online=0`) and ran the app's i2c1 bus recovery (GP2/GP3 clocked as GPIO, STOP, pinmux restored, controller reset). `rc=0` SDA is free again, `rc=-16` (`-EBUSY`) a slave still holds SDA; at most once per second |
| `IMU` | `state=fail,rc=<errno>` / `state=ok` | IMU sample reads start failing / recover |
| `BAT_CUTOFF` | `state=on\|off,v=<volts>` | Low-voltage cutoff latched / cleared |
| `FI` | `tof<n>=off\|on`, `imu=fail\|ok`, `tach=freeze\|ok`, `hang=control`, `fault=now`, `all=clear` | `$FI` injection accepted (bench only) |
| `TEST` | `name=<test>,state=start\|end` / `state=cancelled,src=<src>` | `$TEST:<name>` begins / returns / was cancelled by a stop source (see Diagnostic Tests) |

Maneuver phases: `NONE`, `BACK_WAIT_STOP`, `BACK_BRAKE`, `BACK_NEUTRAL`,
`BACK_REVERSE`, `LONG_WAIT_STOP`, `LONG_BRAKE`, `LONG_NEUTRAL`, `LONG_REVERSE`,
`LONG_FORWARD`, `BURST_STOP`, `BURST_PRE_STEER`, `BURST_FORWARD`.
Payloads are truncated to keep each line under 160 bytes.

### Black Box (`$BBOX`)

The control thread records one entry per control tick (all modes, also in race
builds) into a 100-entry ring (4 s at 40 ms) in RAM that is not cleared at
reset. The fatal-error handler adds a fault record. After a watchdog reset, a
fail-safe (software) reset or with a stored fault, the previous session is
**frozen**: nothing new is recorded until it has been dumped. A dump with no TX
drops releases it and recording restarts; otherwise it stays frozen for a
retry. Power-on (random RAM) fails the magic/CRC check and starts empty.

```
$BBH:boot=<n>,cause=<cause>,entries=<k>,fault=<0|1>,frozen=<0|1>
$BBF:reason=<n>,pc=0x..,lr=0x..,xpsr=0x..,cfsr=0x..,hfsr=0x..,mmfar=0x..,bfar=0x..,thread=<name>,ms=<uptime>
$BB:<ms>,<mode>,<phase>,<steer>,<esc>,<spd>,<mintof>,<yaw>,<tick_us>,<flags>
$BBEND
```

`boot` counts resets since the ring was initialized; `cause` is the reset that
froze the session (or started it). `$BBF` appears only with `fault=1`;
`reason` is the Zephyr `K_ERR_*` code (on Cortex-M the detailed
`K_ERR_ARM_*` code, e.g. 36 = undefined instruction), `pc`/`lr`/`xpsr` come
from the exception frame. `cfsr`/`hfsr`/`mmfar`/`bfar` are read in the fatal
handler, after Zephyr's fault decoder has already cleared the CFSR status
bits, so they are usually 0 / stale; rely on `reason` and `pc`. `$BB` lines are oldest first:
`mode` = 0 IDLE, 1 COUNTDOWN, 2 RUN, 3 MANUAL, 4 MONITOR, 5 RECOVERY;
`phase` = maneuver phase index (0 = `NONE`, order as listed above); `steer` =
request -1000..1000; `esc` = ESC pulse µs; `spd` = speed the PID sees in cm/s (pulse-interval
estimate with `CONFIG_APP_CONTROL_INSTANT_TACHOMETER=y`, the default);
`mintof` = smallest of the six ToF distances in mm (9999 = no target); `yaw` =
yaw rate in 0.1 °/s; `tick_us` = control tick duration; `flags` bits: 1 battery
cutoff, 2 ToF recovery, 4 `$DRVEN`, 8 `$TEST` running, 16 fewer than 6 ToF
online. The dump is paced (8 lines, then 60 ms pause): ~0.8 s for 100 entries.

### Extended Telemetry (`$DBG`, `$D1`, `$D2`)

`$DBG:<n>` selects the level (0 = off, the boot default; not persisted). The
value must be exactly `0`, `1` or `2` (no sign, spaces or suffix). While the
car is in `RUN`, `MANUAL` or `MONITOR` the control loop sends, every tick:

- level >= 1:
  `$D1:<ms>,<mode>,<mnv_phase>,<steer_cmd>,<esc_us>,<spd_ctrl>,<spd_count>,<target>,<pid_p>,<pid_i>,<pid_d>,<yaw_rate>,<turns>,<tick_us>,<tx_drops>`
- level 2 additionally:
  `$D2:<ms>,<age0>,...,<age5>,<st0>,...,<st5>,<online>`

| Field | Description |
|-------|-------------|
| mode, mnv_phase | Names as in the event table |
| steer_cmd, esc_us | Last steering request and ESC pulse (us) |
| spd_ctrl | Speed the control loop feeds to the PID and the stall/maneuver checks (m/s): pulse-interval estimate with `CONFIG_APP_CONTROL_INSTANT_TACHOMETER=y` (default), else the count/EMA estimate. Read without side effects |
| spd_count | Count-based EMA speed (m/s), read without advancing it. Only CSV telemetry and `$TEST` loops advance it, so it reads `0.00` in `MANUAL` and lags in `RUN`; with 2 pulses/rev a short window also quantizes it (bench 2026-12-10) |
| target | PID setpoint after slew limiting (m/s) |
| pid_p, pid_i, pid_d | Last PID tick term contributions (ESC us) |
| yaw_rate | Filtered yaw rate (deg/s) |
| turns | Wrong-direction accumulator of the active detector (IMU deg or sensor units) |
| tick_us | Duration of the previous control tick body (us) |
| tx_drops | Same counter as `$DIAG` `TXD` |
| age0-5 | ms since each ToF sample's last complete read; -1 when unavailable |
| st0-5 | ST range status of the last read (0 = valid); -1 when unavailable |
| online | ToF sensors online |

Each tick adds about 80 bytes (`$D1`) plus about 50 bytes (`$D2`), i.e. up to
~3.3 KB/s at a 40 ms loop out of ~11.5 KB/s at 115200 baud; watch `tx_drops`. Race builds compile this out and answer `$NAK:disabled`.

### Fault Injection (`$FI`, bench only)

Bench builds (`CONFIG_APP_FAULT_INJECTION=y`, default) can make a component
look dead to the production code paths, so the existing detection, events and
recovery react as they would to a real failure. Race builds (`race.conf`) do
not contain the code; every `$FI` command returns `$NAK:disabled`.
Procedures: [bench-fault-tests.md](bench-fault-tests.md).

| Command | Response | Effect |
|---------|----------|--------|
| `$FI:TOF=<0-5>,off` / `,on` | `$ACK` | ToF sensor `<n>` stops producing samples: every read and restart returns `-EIO` (error counters, `SNS_OFF`, recovery, `online` drops) / restore |
| `$FI:IMU=fail` / `ok` | `$ACK` | `imu_update()` fetch returns `-EIO` (heading frozen, `$EV:..,IMU,state=fail,rc=-5`) / restore |
| `$FI:TACH=freeze` / `ok` | `$ACK` | Tachometer ISR ignores pulses: count/interval frozen, speed decays to 0 / restore |
| `$FI:HANG=control` | `$ACK` or `$NAK:busy` | Control thread spins at its next tick without feeding the watchdog: reset within ~0.5 s. Idle only (no motion mode, recovery or `$TEST`) |
| `$FI:FAULT` | `$ACK` or `$NAK:busy` | After 100 ms (TX flush) executes an undefined instruction on the command thread: UsageFault, fail-safe neutral, black-box fault record, reboot. Idle only |
| `$FI:CLR` | `$ACK` | Clear every injection (also a `HANG` not yet taken) |
| `$FI?` | `$FI:tof=<hex>,imu=ok\|fail,tach=ok\|freeze` | Active injections; `tof` bit `n` = sensor `n` (`09` = sensors 0 and 3) |

Parsing is strict (exact uppercase keys, lowercase values, one digit for the
sensor, no spaces); anything else returns `$NAK:bad_value`. Injections are
RAM-only (cleared by any reset) and allowed while driving, except `HANG` and
`FAULT`. Each accepted command emits `$EV:..,FI,<what>=<state>` (see `$EV`).

### ESP flash bridge (`$ESPFLASH`, `$ESPRST`, UART0 bench only)

Accepted only on the UART0 debug console of a bench build
(`CONFIG_APP_ESP_FLASH_BRIDGE=y`), never over WiFi; race builds ignore them.
Replies are written to UART0 only. `$ESPFLASH` needs an idle car, then bridges
UART0 <-> UART1 raw until 45 s of silence: `$ESPFLASH:READY`, later
`$ESPFLASH:DONE,reason=idle|no_traffic|cap,h2e=N,e2h=N,drop=N,rst=N`;
`$ESPFLASH:NAK:busy|gpio|uart|mute` on refusal. `$ESPRST` resets the ESP
(idle car only: `$ESPRST:OK` / `$ESPRST:NAK:busy|gpio`). Details, wiring and recovery:
[esp-flash-via-rp.md](esp-flash-via-rp.md).

### Boot Messages

The robot sends status messages during startup:

```
$BOOT:SNS=6,FW=<version> (<hash>) <channel>,RST=POR,SUBJ=<subject>
$EV:4012,BOOT,cause=por,prev_fault=0
$BOOT:READY,UP=4200
```

Until the control thread starts (`control_init`, shortly before
`$BOOT:READY`) nothing may move the car. Commands that can (`$ESC:`, `$SRV:`,
`$SRVCAL:`, `$DRV:`, `$DRVEN`, `$START`, `$MONITOR`, `$TEST:`, `$RECOVER`) are
answered `$NAK:not_ready` and do nothing, and the OLED menu gets the same
reply for START, tests and SNS-recover. Nothing would release a raw hold or
tick a mode before then, and the first-boot ESC calibration may still be
running. `$STOP`, `$DRVOFF`, `$GET`/`$SET` and the read-only diagnostics work
from the start. Battery cutoff is also only evaluated once the control thread
runs, so a low battery during boot is not yet acted on.

The first-boot ESC calibration (about 7 s, only while `CAL=0`) reports
`$T:CAL,phase=esc_max|esc_min|esc_neutral|done` and then `$TDONE:cal`, like
`$TEST:cal`. Any stop source (`$STOP`, `$DRVOFF`, menu STOP, encoder, ...)
during it writes neutral to the ESC at once and no further calibration pulse
is written afterwards. The run ends with `$T:CAL,phase=aborted` (no
`$TDONE:cal`), `CAL=1` is neither applied nor saved and the next boot
calibrates again. `$TEST:cal` aborts the same way. The abort ends at a commit
point right after the final neutral phase: `CAL=1` is applied and saved only
if no stop arrived before it, and a stop after it leaves the calibration
completed (`done`, `CAL=1` saved, ESC neutral), so the reported result always
matches the saved state. A stop is honoured only while the calibration
runs, or in the tiny window between reading the epoch and claiming the run
(then `phase=aborted` is reported). A `$STOP` sent earlier in boot does not
suppress the calibration; this is deliberate, because the web UI may send
`$STOP` on connect. If `CAL=1` cannot be saved (NVS failure) the run reports
`$T:CAL,phase=save_failed`, no `$TDONE:cal`, and `CAL` returns to its previous
value. Battery cutoff is not evaluated
during first-boot calibration (control thread not started); that is tracked
separately.

`$EV:..,BOOT` is sent in every build (also race). `cause` is one of
`watchdog`, `software`, `pin`, `por`, `brownout`, `debug`, `other`;
`software` means the fail-safe fatal-error handler rebooted the MCU after
setting ESC/servo to neutral. `prev_fault=1` means a fault record is held for
`$BBOX`. `RST=` keeps the legacy tokens (`WDT`, `SW`, `PIN`, `POR`, `BROWNOUT`,
`UNK`). The car never starts by itself after any reset: RUN needs `$START` or
the menu. The hardware watchdog (500 ms, `CONFIG_APP_WDT_TIMEOUT_MS`) starts
with the control thread and is fed only by it.

`FW` and read-only `$GET` key `FWV` both come from `src/version.h` plus the
current Git commit detected during the firmware build, for example
`2.0.25 (d6f1af8) dev`, `2.0.19 (e1b8c36) stable` or `2.0.25 (d6f1af8) dev+dirty`.
The last word is the channel; `+dirty` means the firmware was built from a
dirty worktree. The channel is `dev`
unless built with `make build-stable` (see README "Stable channel"). `SUBJ` is the last commit subject. Run `make install-hooks`
once to enable automatic patch bumps before each commit, or use
`make version-patch`, `make version-minor`, `make version-major`, and
`make version-bump VERSION=x.y.z` manually.

## Configuration Parameters

Compile-time defaults are in `shared/settings_params.def` (expanded by `settings_defaults()`). **`$LOAD`**
restores the last **`$SAVE`** blob; **`$RST`** resets to these defaults. NVS
format version may bump when new fields are added; firmware keeps migration code
for recent saved versions and fills new fields from defaults.

The settings record is **version 14** (128 bytes). v14 stores `MNP`/`XNP`/`NTP`
as unsigned bytes; v10..v13 declared them signed, so values above 127 (for
example `XNP=150`) came back corrupted after `$SAVE` and a reboot. Loading a
v10..v13 record reads the same bytes as unsigned and recovers the saved value;
the next `$SAVE` writes v14. Older firmware does not know v14 and falls back to
defaults after a downgrade.

Example:

```
$SET:KP=30,KI=45,KD=0,TGF=400,CKU=45,LFS=0.12,LFM=400
$SAVE
```

Sensor distance units match `$SNS` output and current firmware constants
(`cm x 10`; `9999` means no wall / out of range in telemetry paths).

<!-- settings-params:begin -->
| Key | Description | Default | Range | Unit |
|-----|-------------|---------|-------|------|
| FOD | Front obstacle threshold; selects blocked speed/steering when a front sensor is closer | 800 | 10..2000 | cm×10 |
| SOD | Side-open threshold; if both sides are open, wall-follow bias is used | 600 | 10..2000 | cm×10 |
| ACD | All-close threshold; if all sensors are close, wall-follow bias is used | 400 | 10..2000 | cm×10 |
| CFD | Close-front threshold used by stuck detection | 200 | 10..2000 | cm×10 |
| KP | PID proportional gain | 66.4 | 0..5000 |  |
| KI | PID integral gain | 243.5 | 0..10000 |  |
| KD | PID derivative gain | 4.16 | 0..2000 |  |
| MSP | Minimum forward ESC pulse; PID feedforward floor / motor dead-zone compensation | 1535 | 1500..2000 | µs |
| XSP | Maximum forward ESC pulse; final PID output clamp | 1600 | 1500..2000 | µs |
| BSP | Reverse ESC pulse used by direct `car_write_speed(-x)` mapping endpoint | 1460 | 1000..1500 | µs |
| KOP | Start-kick strength; percent of forward ESC span `(XSP - 1500)` | 25.0 | 0..80 | % |
| KOM | Start-kick duration after forward command from rest | 400 | 0..5000 | ms |
| CKU | Extra launch ESC microseconds at full steering lock while speed is below ~0.12 m/s | 30 | 0..120 | µs |
| MNP | Servo angle at full left command | 60 | 0..180 | ° |
| XNP | Servo angle at full right command | 120 | 0..180 | ° |
| NTP | Servo neutral angle | 90 | 0..180 | ° |
| ENH | Encoder holes (magnets) per wheel revolution | 2 | 1..2000 | count |
| WDM | Wheel diameter used for speed/distance from tachometer | 0.060 | 0.01..1 | m |
| TGF | Tachometer glitch reject threshold | 500 | 1..500 | µs |
| LMS | Control loop period | 40 | 10..1000 | ms |
| SPD1 | Target speed when path ahead is clear | 0.48 | 0..5 | m/s |
| SPD2 | Target speed when front obstacle logic selects blocked/slow mode | 0.32 | 0..5 | m/s |
| SLW | PID setpoint slew limit; `0` disables smoothing | 0.85 | 0..20 | m/s² |
| COE1 | Steering coefficient when path is clear | 0.28 | 0..5 |  |
| COE2 | Steering coefficient when front is blocked | 0.65 | 0..5 |  |
| WDD | Wrong-direction heading threshold before long recovery maneuver | 120.0 | 1..360 | ° |
| RCW | Race direction flag: `1` clockwise, `0` counter-clockwise | 1 | 0/1 | bool |
| STK | Time the front stays blocked before the short reverse escape (ms, independent of `LMS`) | 320 | 0..10000 | ms |
| STL | Time the car stays below 0.1 m/s while a speed is commanded before the stall escape (ms, independent of `LMS`; `0` disables) | 2000 | 0..20000 | ms |
| WDT | Wrong-direction detection source: `0` IMU heading (integrated yaw, threshold `WDD`), `1` side-sensor balance (threshold `WST`) | 0 | 0/1 | enum |
| WMT | Wrong-direction maneuver: `0` long reverse (`LBM`/`LDM`/`LFS`/`LFM`), `1` burst turn (`BSM`/`BPS`/`BFS`/`BFM`) | 0 | 0/1 | enum |
| WST | Side-sensor wrong-direction threshold (`WDT=1`); compared with the accumulated left/right balance, sign follows `RCW` | -20.0 | -10000..10000 |  |
| RBC | Reverse brake command for ESC brake phase | -250 | -1000..0 | speed cmd |
| RDC | Reverse drive command after brake-neutral phase | -380 | -1000..0 | speed cmd |
| RBM | Reverse brake phase duration | 650 | 0..5000 | ms |
| RDM | Short reverse drive phase timeout | 2600 | 0..5000 | ms |
| LBM | Long/wrong-direction reverse brake phase duration | 1100 | 0..5000 | ms |
| LDM | Long/wrong-direction reverse drive phase timeout | 2400 | 0..5000 | ms |
| LFS | Long/wrong-direction final forward speed cap; actual target is `min(SPD2, LFS)` | 0.18 | 0..2 | m/s |
| LFM | Long/wrong-direction final forward phase duration | 550 | 0..5000 | ms |
| BSM | Burst maneuver: stop phase duration | 100 | 0..5000 | ms |
| BPS | Burst maneuver: full-lock pre-steer duration before driving | 20 | 0..5000 | ms |
| BFS | Burst maneuver: forward speed | 2.5 | 0..5 | m/s |
| BFM | Burst maneuver: forward phase duration | 900 | 0..5000 | ms |
| IMR | IMU rotate flag used by navigation orientation | 1 | 0/1 | bool |
| SVR | Reverse servo command direction | 0 | 0/1 | bool |
| CAL | ESC calibrated flag | 0 | 0/1 | bool |
| BEN | Battery monitoring enabled flag | 0 | 0/1 | bool |
| BML | Battery voltage multiplier for ADC divider calibration | 4.85 | 0.1..20 |  |
| BLV | Battery low voltage threshold | 6.0 | 0.1..20 | V |
<!-- settings-params:end -->

The table is generated from `shared/settings_params.def` by
`python3 tools/gen_settings.py`; edit the `.def` file, not the table. The same
file feeds the car's validation, defaults, `$CFG` reply and OLED menu, and the
ESP8266 web UI. "Range" is inclusive and enforced by `$SET`; `0/1` entries are
switches.

Read-only keys appended on `$GET` (not writable via `$SET`): `IMU`, `DBG`, `SNS`,
`SMX`, `FWV`. The channel and dirty flag are the last word of `FWV`
(`dev`, `stable`, `dev+dirty`); there are no separate keys (`$CFG` line budget).

Float keys are printed with `%.6g` (up to 6 significant digits, no trailing
zeros, e.g. `KP=30`, `SPD1=0.48`), so a `$GET` → `$SET` round trip (web UI
Read → Write) leaves every value bit-identical. Parsers must accept plain
decimals and, for very small or large values, exponent form (`5e-05`).

---

## Bridge extras (ESP only, not forwarded to the car)

- The WS hello line and the `#ESPVER:<label>` reply end with
  ` heap=<free>/<min-ever-free>` (bytes), appended in ESP 1.1.0.
- `GET /ota/nonce` + `POST /ota` (HTTP, port 80) update the bridge firmware; they
  need the OTA key and a single-use nonce, and `$STOP` is sent to the car (and
  repeated about every second) for the whole upload. WS lines `# OTA: begin|ok, rebooting|failed: ...`
  are broadcast and telemetry is paused during the upload.
  See `esp8266/docs/ota.md`.
- `#OTASTATE` returns `# OTA: boot rst=<n> intent=<0|1> state=<0 valid|1 pending> attempts=<n> slot=0x<offset>` to the asking client only (never forwarded to the car). Use it to watch an OTA update and rollback (`esp8266/docs/ota.md`).

## Internal Bridge Protocol (Pico ↔ ESP)

These messages are exchanged directly between the RP2350 (Pico) and the
ESP8266 over UART1. They are **never forwarded** to TCP/WebSocket clients.

### Status Poll

The Pico sends `#WIFISTATUS\n` every 10 s (on the k_poll timeout). The ESP
intercepts it and replies with a multi-line block:

```
# Mode: STA
# SSID: <hex>
# IP: 192.168.1.42
# RSSI: -65
# ESP: 1.0.0 (abc1234) dev
# Status: ready
```

`# ESP:` carries the bridge firmware label (UMB-68); `wifi_status_update()`
ignores keys it does not know, so no car change is needed.

In AP mode the `# RSSI:` line is omitted, `# AP Pass:` carries the XOR+hex
encrypted AP password (same cipher as SSID), and IP is the AP gateway address
(`192.168.4.1` by default).

The `# SSID:` value is XOR-encrypted with the shared PSK and hex-encoded (see
Cipher section below). The Pico decrypts it and stores the plain SSID in
`ws_ssid`. The IP is stored as-is in `ws_ip`.

Pico getters updated on every poll:

| Function | Returns |
|----------|---------|
| `wifi_status_is_ready()` | `true` when `# Status: ready` |
| `wifi_status_is_ap()` | `true` when `# Mode: AP` |
| `wifi_status_get_rssi()` | RSSI dBm (0 in AP mode) |
| `wifi_status_get_ssid()` | Decrypted SSID string |
| `wifi_status_get_ip()` | IP address string |
| `wifi_status_get_ap_pass()` | Decrypted AP password (AP mode only) |

### Credential Provisioning

To change the ESP WiFi credentials at runtime, call `wifi_cfg_set(ssid, pass)`
from the Pico (must be called from the `wifi_cmd` thread, e.g. inside
`dispatch_command`).

**Wire format:**

```
$WIFICFG:<hex>\n
```

where `<hex>` = `cfg_to_hex(cfg_xor("ssid\tpassword"))`.

The payload before encryption is `ssid` + tab (`\t`) + `password`, up to
96 bytes (32 SSID + 1 tab + 63 password). Maximum hex length: 192 chars.

**Retry behaviour:** The Pico retransmits on each 10 s timeout until it
receives `$WIFICFG:ACK`, up to `CFG_MAX_RETRIES` (5) attempts. On NAK or after
all retries the counter is cleared.

**ESP response:**

| Response | Meaning |
|----------|---------|
| `$WIFICFG:ACK\r\n` | Credentials saved to NVS; ESP restarts in ~300 ms |
| `$WIFICFG:NAK\r\n` | Payload malformed (invalid hex or missing tab separator) |

After restart the ESP reads the NVS override (`wifi_ovrd` namespace) on boot
with priority over compile-time credentials (`wifi_config.h`).

### Cipher (`wifi_cipher.h`)

The header `src/wifi_cipher.h` (identical copy in `umbreon_esp_web/main/`)
provides three static inline helpers used by both firmwares:

| Function | Description |
|----------|-------------|
| `cfg_xor(in, out, n)` | XOR stream with 16-byte PSK; same operation for encrypt/decrypt |
| `cfg_to_hex(data, n, out, sz)` | Encode bytes as lowercase hex |
| `cfg_from_hex(s, out, max)` | Decode hex string to bytes |

The PSK (`CFG_PSK[16]`) must be identical in both builds. Rotate by editing
both headers together.
