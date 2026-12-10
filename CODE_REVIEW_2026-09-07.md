# Code Review — Umbreon Zephyr

**Date:** 2026-09-07
**Branch:** feature/zephyr-v4.4
**Reviewer:** manual source read (no build / no target run)
**Scope:** `src/` — control, sensors, car, tachometer, imu, settings, battery, encoder, wifi_cmd, buzzer, main

Method: static read-through only. Findings are `[ASSUMED]` until reproduced on host/target
unless marked otherwise. Line numbers refer to the tree at commit `5f8e377`.

---

## Summary

| Severity | Count | Items |
|----------|-------|-------|
| HIGH     | 2     | H-1 manual-drive comms-loss keeps motor running; H-2 `$SET` skips sanitize (NaN / cross-field) |
| MEDIUM   | 3     | M-1 `$RECOVER` doesn't stop control loop; M-2 `maneuver_start_long()` missing `mnv_deadline`; M-3 `sensors_poll()` reentered from 3 threads |
| LOW      | 4     | L-1 `monitor_mode` sticky; L-2 `imu_update()` `prev_us` on failure; L-3 instant-tach spikes; L-4 assorted minor |

---

## HIGH

### H-1. Manual-drive comms loss does not stop the motor

**File:** `src/control.c:828-859` (also `:861-885`)

`drv_active` is gated on `k_uptime_get() - last_drv_ms < 500`, clearly intended as a
dead-man timeout on the `$DRV` stream. When it expires and nothing else is active, the
control loop falls through to:

```c
} else {
    /* Idle — still send telemetry */
    send_idle_telemetry();
}
```

`send_idle_telemetry()` only polls sensors + IMU + emits a telemetry row. It never calls
`car_write_speed(0)` and never calls `car_pid_control()` again. The ESC PWM is written
**only** inside `car_pid_control()` (`src/car.c:265`), so on link loss it freezes at the
last commanded value and the vehicle keeps driving. `manual_mode` also stays `true`.

**Failure scenario:** operator drives via `$DRV:0,2.0`, Wi-Fi drops. After 500 ms
`drv_active` goes false; car continues at ~2 m/s indefinitely with no steering updates.

**Fix:** in the idle branch (and on any manual→non-manual transition) force
`car_write_speed(0)` / `car_write_steer(0)` and `car_pid_reset()`. The low-voltage branch
should do the same regardless of `running || countdown || drv_enabled`.

---

### H-2. `$SET` never re-sanitizes the live config

**Files:** `src/wifi_cmd.c:558-578` (`cmd_set`), `:431-500` (`parse_set_pair`);
`src/settings.c:294-365` (`sanitize_cfg`)

`sanitize_cfg()` performs cross-field fixups (`max_speed >= min_speed`, ranges) and
`isfinite()` guards. It runs only in `settings_init/load/save/reset`. `cmd_set()` applies
each `parse_set_pair()` under the lock and returns — no sanitize. `parse_set_pair()` only
applies per-field `CLAMP`/`MAX` on some keys; floats go straight through `strtof`.

Concrete consequences on a live, unsaved config:

- `$SET:XSP=1200` while `min_speed=1540` ⇒ `max_speed < min_speed`.
  `src/car.c:264` `CLAMP(esc_val, NEUTRAL_SPEED, c.max_speed)` then has `lo(1500) > hi(1200)`,
  so `MIN(MAX(x,1500),1200) == 1200` — ESC pinned at 1200 µs (unintended braking/reverse)
  whenever the PID runs.
- `$SET:KP=nan` ⇒ `strtof("nan")` ⇒ `pid_kp = NaN` ⇒ NaN through `output`
  (`src/car.c:240`) ⇒ `(int)NaN` at `src/car.c:259` is undefined behaviour.
- `$SET:LMS=999999` ⇒ `loop_ms` is only lower-bounded (`MAX(atoi,10)`); loop period
  becomes minutes until a save clamps it.

**Fix:** expose `settings_sanitize()` and call it at the end of `cmd_set()` and the menu
SET path, or route runtime writes through a validating setter.

---

## MEDIUM

### M-1. `$RECOVER` text command runs array recovery without stopping the control loop

**File:** `src/wifi_cmd.c:756-762` vs. menu path `:915-916`

The OLED menu path (`MCMD_SNS_RECOVER`) calls `control_cmd_stop()` before
`sensors_recover_all()`. The `$RECOVER` text command does not. During an autonomous run
this puts `sensors_recover_all()` (`restart_one(..., force=true)` + `k_msleep(40)` loops,
`src/sensors.c:408-453`) on the wifi thread while `control_thread` keeps calling
`sensors_poll()` every 40 ms on the same I²C devices, and recovery writes
`distances[i] = 9999` while the navigation logic reads it.

**Fix:** call `control_cmd_stop()` at the start of the `$RECOVER` handler, matching the
menu path.

---

### M-2. `maneuver_start_long()` does not set `mnv_deadline`

**File:** `src/control.c:298-305`; consumed stale at `:398-404`

`maneuver_start_back()` (`:281`) and `maneuver_start_burst()` (`:293`) both set
`mnv_deadline` before entering their state machine. `maneuver_start_long()` does not, but
`MNV_LONG_WAIT_STOP` reads it:

```c
case MNV_LONG_WAIT_STOP:
    if (control_taho_get_speed() < 0.1f || now >= mnv_deadline) {
```

It runs against a stale value from a previous maneuver, or `0` on the first
wrong-direction event of a session — in which case `now >= 0` is always true, so it skips
the wait-for-stop and issues the reverse-brake command while still moving forward,
subverting the ESC brake→neutral→reverse sequencing the surrounding code is built around.
This is the **default** wrong-direction maneuver (`WRONG_MANEUVER_LONG`, `settings.c:279`).

**Fix:** set `mnv_deadline = k_uptime_get() + <timeout>` in `maneuver_start_long()` before
`mnv = MNV_LONG_WAIT_STOP`.

---

### M-3. `sensors_poll()` is not reentrant but is called from three threads

**File:** `src/sensors.c:372-396` (`sensors_poll` / `sensors_poll_mask` / `poll_one`)

Callers:
- `control_thread` — every cycle
- `wifi_cmd_thread` — `$SNS`, `$RECOVER`
- `wifi_async_thread` — countdown telemetry in `control_cmd_start()` (`src/control.c:964`),
  `$TEST`

`poll_one()` mutates `distances[]`, `recovery_requested`, `vl53_error_count[]`,
`vl53_oor_since_ms[]`, `vl53_last_ok_ms[]` with no mutex. Concurrent calls race →
spurious `recovery_requested`, inconsistent distance snapshots, double recovery.

**Fix:** guard the ToF array with a mutex, or restrict polling to the control thread and
have other consumers read a published snapshot (`sensors_get_distances()`).

---

## LOW

### L-1. `monitor_mode` is only ever cleared in `control_cmd_stop()`

**File:** `src/control.c:987-993` (`control_cmd_monitor`), `:862-885` (low-voltage branch)

After `$MONITOR` → `$START` → low-voltage cutoff, `monitor_mode` is still set, so the
"stopped" car re-enters `work_monitor()` and actively steers toward walls.
`control_cmd_start()` and the low-voltage cutoff should clear `monitor_mode`.

### L-2. `imu_update()` skips `prev_us` update on fetch failure

**File:** `src/imu.c:166-169`

On a failed `sensor_sample_fetch`, the function returns before updating `prev_us`. The
next successful call computes `dt` across the gap and, if it lands under 0.5 s, integrates
`yaw_rate * dt` with a stale rate into `heading`. Update `prev_us` (or clamp) on the
failure path.

### L-3. `taho_get_instant_speed()` is unbounded for a short interval

**File:** `src/tachometer.c:150-166`

A single pulse pair just above the 500 µs glitch filter yields ~190 m/s. With
`CONFIG_APP_CONTROL_INSTANT_TACHOMETER` this feeds `low_speed` in the stall detector
(`src/control.c:680, 701`) and can mask a real stall. Add a sane upper clamp.

### L-4. Assorted minor

- `tx_free()` (`src/wifi_cmd.c:213`) is defined but unused.
- `btn_long_hold_sent` is not explicitly initialised in `encoder_init()`
  (`src/encoder.c:223` sets `btn_hold_sent` but not the long-hold flag; works only via
  static zero-init).
- `ws_ssid` / `ws_ap_pass` are written byte-by-byte by `cfg_xor` on the wifi thread and
  read by the display thread with no synchronisation — transient garbled text.
- `cmd_get()`'s `static char out[1024]` (`src/wifi_cmd.c:507`) is close to the actual
  formatted length; adding fields will silently truncate the `$CFG` line (and drop its
  trailing `\n`).

---

## Not bugs (checked)

- `control.c:731` `turns += imu_get_yaw_rate() * (c->loop_ms / 1000.0f)` — divisor is
  `1000.0f`, float division, OK.
- Wrong-direction SENSOR mode (`control.c:720-729`) with the default
  `wrong_sensor_thresh = -20.0f` is symmetric and does not self-trigger; only misbehaves
  if a user sets a positive threshold.
- `taho`/`k_cycle_get_32()` wrap handling in `tachometer.c` is correct (unsigned delta).
- NVS settings versioned migration (`settings.c`) handles v10–v13 with per-version
  checksums.
