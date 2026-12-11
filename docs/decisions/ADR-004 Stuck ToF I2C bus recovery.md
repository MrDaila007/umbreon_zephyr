---
tags: [decision, sensors, safety]
date: 2026-12-11
status: accepted
decided_by: user
---

# ADR-004: Stuck ToF I2C bus recovery without starving the watchdog

## Context

The idle car beeped now and then: these were watchdog resets (`UMB-44`). The ToF bus I2C1 (GP2 SDA, GP3 SCL, six VL53L0X) sometimes sticks. Each transfer then takes about 100 ms. The control thread waited `K_FOREVER` on a mutex held by a 6-sensor scan (600 ms or more) and missed the 500 ms watchdog. On RP2350, `i2c_recover_bus()` is a no-op (the `i2c_dw` driver has no recovery callback).

## Decisions

1. A scan aborts after two consecutive slow bus faults. A fast `-EBUSY`/`-ETIME` counts at once.
2. Real bus recovery in `src/i2c_bus_recover.c`: up to 9 SCL clocks until SDA is high, a STOP, then pinctrl, reset and `i2c_configure` restore on every path.
3. Recovery takes the sensor lock in 50 ms slices and feeds the watchdog; the wait is capped at 300 ms.
4. Back-off between recovery attempts: 500, 1000, 2000 ms. `$RECOVER` bypasses it.
5. The VL53L0X driver calls a progress callback between restart steps, which feeds the watchdog. Setup chains stop at the first failed call.
6. While ToF recovery is needed or backing off, motion and bench actuator commands are refused, and outputs stay neutral every tick.
7. `$I2C` reports `STUCK=0|1`. Restart logs show `restart_ms` and `cfg_ms`.

Commit `e1b8c36`, FW 2.0.19.

## Evidence

- 15-minute idle soak before the fix: 5 watchdog resets.
- After the fix (FW 2.0.19, bench): 0 resets. Three bus stalls, each recovered in about 1.8 s, all six sensors back.
- Measured on target: restart 174–364 ms per sensor, configuration 2–3 ms.

## Not solved (see [[Open questions]])

- Why the bus sticks (wiring, EMI, a sensor).
- GP2/GP3 are hard-coded in the recovery code, not taken from the devicetree.
- The driver maps all bus errors to `-EIO`, so a fast bus fault looks like a NACK.
- `i2c_dw` keeps a sticky abort state after recovery.
- About 600 ms without a feed remains if the bus dies exactly during StopMeasurement.

Related: [[Home]], [[decisions/ADR-002 Safety policy]], [[hardware]], [[journal/2026-12-11]]
