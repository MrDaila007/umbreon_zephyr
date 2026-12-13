# Control Algorithm

## Overview

The robot uses a reactive wall-following algorithm with PID speed control,
stuck detection, and wrong-direction recovery. The control loop runs at 25 Hz
(40 ms period) in a dedicated Zephyr thread (priority 2, 4 KB stack).

ToF acquisition runs independently every 10 ms (priority 3, 2 KB stack),
including during countdown, manual driving and maneuvers. Sensors retain their
20 ms continuous-ranging budget. Each consumer copies the latest distances;
a faster polling attempt is not necessarily a new measurement. The control
period and its iteration-based calculations are unchanged. See
[sensor acquisition contract](../specs/coder-sensor-acquisition.md).

## Control Loop

```
┌─ Sense ──────────────────────────┐
│  ToF snapshot    — 6× VL53L0X    │
│  imu_update()    — gyro Z        │
│  taho_get_speed()— encoder       │
└──────────────────────────────────┘
              ↓
┌─ Decide ─────────────────────────┐
│  Wall-follow steering            │
│  Speed selection                 │
│  Stuck / wrong-dir detection     │
└──────────────────────────────────┘
              ↓
┌─ Actuate ────────────────────────┐
│  car_write_steer()               │
│  car_write_speed_ms()            │
│  car_pid_control()               │
└──────────────────────────────────┘
              ↓
┌─ Report ─────────────────────────┐
│  Telemetry CSV over WiFi         │
│  Black-box entry, watchdog feed  │
└──────────────────────────────────┘
```

## Wall-Following Steering

The steering command is computed from the difference between right-side and
left-side sensor readings:

```
if both sides open (> SOD):
    diff = 800                      # bias toward right wall
else:
    diff = sensor[RIGHT] - sensor[LEFT]

# blend in hard-side sensors (25% weight)
diff += (sensor[HARD_RIGHT] - sensor[HARD_LEFT]) * 0.25

steer = diff * steering_coefficient
```

The steering coefficient adapts to the situation:
- **Clear path** (front distance ≥ FOD): `coef = COE1` — gentle turns
- **Blocked path** (front distance < FOD): `coef = COE2` — sharper turns

See `shared/settings_params.def` for current defaults (`COE1` / `COE2`).

## Speed Selection

| Condition | Target Speed | Description |
|-----------|-------------|-------------|
| Front clear (≥ FOD) | SPD1 | Straight / clear-path cruise (m/s) |
| Front blocked (< FOD) | SPD2 | Slow segment for turns (m/s) |
| Track learning active | Learned profile | Anticipatory braking |

`car_write_speed_ms()` receives this target each loop. Optional **`spd_slew` (SLW)**
limits how fast the **internal setpoint** ramps toward that target (m/s² of
reference motion). **`0`** disables slew (instant command).

## PID Speed Controller

The PID controller runs every control loop iteration (40 ms). Measured speed
comes from the encoder (`taho`) and wheel diameter; it is **EMA-filtered** (α=0.7).
With `CONFIG_APP_CONTROL_INSTANT_TACHOMETER` (default) the input is the pulse-interval
speed `max(last interval, time since last pulse)`, read without advancing the shared
count window (`taho_peek_pid_speed()`), so it decays smoothly between pulses at low speed.
It reads 0 after a 1 s PID stale window (`TAHO_PID_STALE_US`; 0.094 m/s at 1 s, below the
0.12 launch floor after ~0.79 s) instead of 500 ms, which would zero speeds below
~0.19 m/s between pulses. Plausibility is judged on the speed implied by the last pulse
interval alone: above 10 m/s (EMI double pulse) the reading is implausible and stays so
until a pulse with a plausible interval arrives (it does not become plausible again as it
ages). The PID holds its previous measured value for up to 3 consecutive implausible
ticks (`TAHO_PID_HOLD_TICKS`), then falls back to the per-tick pulse count: sustained
chatter then reads high (power is cut, the safe direction) and a stalled wheel reads 0
within a few ticks. Because the 1 s window leaves a stopped wheel reading 0.19..0.12 m/s,
the launch decisions (start kick, corner kick, launch floor) also treat the wheel as at
rest when more than 500 ms have passed without a pulse. With the option off the input is
the per-tick pulse count (0 on any pulse-less tick) and it is zeroed after >500 ms without
a pulse. The control.c stuck/stall checks keep the 500 ms rule.

Launch windup (UMB-40, option on): on a launch from rest the first pulse can take ~1 s, and
the integral keeps winding up meanwhile (it is not frozen: the car may need the extra
throttle to break away). The launch arms on a forward edge from rest (including a recent
stop, >500 ms without a pulse); mid-drive it re-arms only when the 1 s PID reading has
decayed below 0.10 m/s (wheel really stopped, ~0.94 s without a pulse). Slow cruise
(>= 0.12 m/s) and dropouts shorter than ~0.9 s never re-arm. On the first plausible pulse
after arming (not an EMI double pulse) a positive integral is capped so that its term is
at most `LAUNCH_I_CAP_US` (10 us) instead of zeroed, which keeps the ESC above the
breakaway floor (ff + 10 us); a negative one is kept. This reduces the overshoot above the
target that followed (not yet measured on the car).

```
ref = slew_limited_setpoint(target_speed, spd_slew)   # optional ramp
error = ref - filtered_speed

# Integral on error; integral state clamped to ±50
I_state += error * dt

# Derivative on measurement (reduces kick when ref steps)
D = -Kd * (filtered_speed - prev_filtered) / dt

ff = (ref > threshold) ? (MSP - neutral_us) : 0
output = ff + Kp*error + Ki*I_state + D

# Optional start kick for KOM ms after forward edge from rest (KOP % of XSP-MSP)
output += kick_boost(...)

esc = neutral + output  → clamp to [neutral, XSP]
```

Default gains are set from on-track **`$TEST:pidtune`** logs (see `settings_validation.c`);
re-tune after mechanical or ESC changes.

The tachometer provides speed feedback via optical encoder pulses.

## Stuck Detection

The robot detects stuck conditions when:
1. Front sensors report close distance (< CFD), AND
2. Measured speed is near zero

A counter increments each loop iteration while stuck. When it exceeds `STK`
(default 320 ms; converted to `ceil(STK / LMS)` ticks, independent of `LMS`). Per-tick filters and decays are anchored at the validated 80 ms control period: `LMS 80` behaves exactly as before and `LMS 40` reproduces that LMS-80 time behaviour, not the old per-tick LMS-40 one, the escape sequence triggers:

```
1. Latch the steer side at the escape trigger (`maneuver_start_back`); neutralize; wait for speed < 0.1 m/s or the `reverse_drive_ms` deadline
2. Brake using `reverse_brake_cmd` for `reverse_brake_ms`, then neutral for 80 ms
3. Reverse using `reverse_drive_cmd` with the latched steer until front sensors are clear and
   >= 0.13 m travelled, or `reverse_drive_ms` expires (the only bound: no rear sensors)
4. Wheels return to the latched steer, heading reset, resume normal control
```

**Reverse steering ("nose toward free space").** Convention: `+steer` = wheels
right. Reversing with wheels right swings the tail right and the **nose left**.
The car therefore steers toward the *near* wall so the nose points at free space.
The side is chosen once at escape start (`|left - right| > 50 mm`) and is
**latched**: it is not recomputed during the reverse.

| Case | Steer during reverse | Nose turns |
|------|----------------------|------------|
| left more space | +600 | left |
| right more space | -600 | right |
| equal sides, CW (`RCW=1`) | -600 | right (race direction) |
| equal sides, CCW | +600 | left (race direction) |

## Wrong-Direction Detection

The IMU integrates yaw rate to track cumulative heading change. If the robot
turns more than `WDD` degrees (default 120°) in the direction opposite to
`RCW` (race clockwise flag), it performs an emergency recovery:

```
1. Neutralize; wait for speed < 0.1 m/s or a fresh 2000 ms stop deadline
2. Brake using RBC for LBM, then neutral for 80 ms
3. Reverse using RDC for LDM
4. Forward at min(SPD2, LFS) for LFM, then resume normal control
```

Long maneuver steering: initial lock `+1000` (CW) / `-1000` (CCW) while stopping, forward at `-700` (CW) / `+700` (CCW). Reverse `+1000` and forward `-700` both turn the nose left (CW), so the sequence is kinematically consistent.

Short **burst** variant (K-turn, enabled by the wrong-direction burst setting):
reverse with a planned `+1000` (CW) / `-1000` (CCW), then forward with `-1000`
(CW) / `+1000` (CCW). The planned signs are not overridden by the side rule
above, and sensors never change them mid-reverse.

## Manual Drive Mode

When enabled via `$DRVEN`, the control loop accepts direct steering and speed
commands via `$DRV:steer,speed`. Manual commands have a 500 ms timeout —
if no valid command arrives within that window, a dedicated thread neutralizes
motor and steering and invalidates pending control work. A new `$DRVEN` or
`$START` is required. See [protocol semantics](wifi-protocol.md#manual-drive).

Long maneuver entry initializes a fresh 2000 ms stop deadline. It proceeds when
speed drops below 0.1 m/s or this deadline expires, then follows the configured
brake, 80 ms neutral, reverse, and capped forward phases. STOP/timeout/recovery
invalidate the maneuver immediately; the control thread discards its stale
phase data before doing further work.

Instantaneous tachometer speed uses `max(last interval, time since last pulse)`.
Above 10 m/s it falls back to the existing filtered estimate. The 500 ms stale
pulse cutoff and unsigned cycle subtraction remain. IMU fetch/channel failures
invalidate the integration interval; the next valid sample updates the filter
without integrating across the gap.

## Thread Architecture

| Thread | Priority | Stack | Period | Role |
|--------|----------|-------|--------|------|
| manual_timeout | 1 | 2048 B | semaphore / 500 ms deadline | Independent manual safety timeout |
| control | 2 | 4096 B | 40 ms | Main control loop |
| tof_acquisition | 3 | 2048 B | 10 ms | Read ready ToF samples and publish snapshots |
| wifi_cmd | 5 | 2048 B | event-driven | Command parsing |
| battery | 10 | 1024 B | 500 ms | Voltage monitoring |
| Tachometer ISR | — | — | edge-triggered | Pulse counting |

Inter-thread communication:
- **Mode mutex and generation**: command threads publish modes/manual snapshots; control commits actuator writes only for the current generation. The timeout thread neutralizes under the same mutex. Sensing, sleeps, and telemetry stay outside it.
- **Recovery request**: command/menu threads neutralize and mark one pending request; control owns recovery execution.
- **Sensor locks**: complete driver operations use operation → snapshot lock order; all distance consumers use only the snapshot lock. Control also checks the scan timestamp so a blocked acquisition thread cannot silently leave it using stale snapshots.
- **Atomic variables**: tachometer ISR → PID (pulse count, interval)
- **Settings ownership**: settings publishes validated transactions; all runtime readers take copies.
- **WiFi status**: UART decodes locally, publishes under a mutex; each display render takes one copy.
- **IMU mutex**: serializes sampling, calibration, heading reset, and accessor reads; the timeout thread does not acquire it.
