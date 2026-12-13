---
tags: [questions]
---

# Open questions

| # | Question | Why it matters | Blocks | Answer |
|---|---|---|---|---|
| Q1 | Why does the ToF I2C1 bus stick (wiring, EMI, one sensor)? | Each stall stops the car for about 1.8 s. | Race reliability | — see [[decisions/ADR-004 Stuck ToF I2C bus recovery]] |
| Q2 | How does the car behave on the track at race speeds 0.32 and 0.48 m/s with the new launch defaults? | Floor runs were short. | Closing `UMB-40` | — |
| Q3 | Does the launch cap slow the rise to 0.8 m/s? | The cap drops ESC by about 27 µs at the first pulse. | Tuning high targets | Needs a straight of 3 m or more |
| Q4 | More tachometer resolution (more pulses per turn or another sensor)? | With 94 mm per pulse the PID is blind for the first ~9 cm. | Low-speed control | — see [[decisions/ADR-003 Launch tuning defaults]] |
| Q5 | Take the ToF pins for bus recovery from the devicetree instead of hard-coding GP2/GP3? | A pin change would silently break recovery. | — | — |
| Q6 | Make the VL53L0X driver pass `-EBUSY`/`-ETIME` up? | Fast bus faults look like a NACK today. | — | — |
| Q7 | Which of the missing simulation measurements come first: steering angle vs servo, turning radius, braking, floor friction, battery sag (list in [[robot/Physical tests]])? | The car cannot be calibrated in simulation without them. | Simulation | — |
| Q8 | Maneuver test thresholds: BACK \|dyaw\| ≥ 15°, drive-off 2 s and ≥ 0.3 m without re-stuck, reverse ≤ 0.6 m; turnaround 180 ± 30°, width ≤ corridor − 150 mm, ≤ 4 s / 6 s; accept a case after 3/3 runs? | Pass/fail of every calibration run. | UMB-27 implementation | — see [[design/2026-12-13 Design — Maneuver tests and calibration]] §6 |
| Q9 | Burst K-turn forward at 2.5 m/s with full lock (car NVS BFS 2.5, BFM 900): test as is after the stand check, or lower BFS before floor tests? | Safety of the first floor runs. | UMB-27 floor tests | — |
| Q10 | Make the hard-coded maneuver constants settings (steer 600, side hysteresis 50 mm, min reverse 130 mm, neutral 80 ms, LONG wait 2000 ms, burst steer 1000, LONG forward 700)? | Only settings can be calibrated without reflashing. | UMB-27 | — |
| Q11 | Size turnarounds for the 950 mm straight or for corners up to 1750 mm (where wrong direction actually happens)? | Footprint pass criterion. | UMB-27 | — |
| Q12 | Simulator questions (deferred by the owner 2026-12-13): track photo/drawing; which existing physical measurements to reproduce first | Sim validation. | Simulator (on hold) | Partly answered: HIL board = separate Pico 2 / Pico 2 W; `car_get_servo_us()` only in a HIL/sim build flag; first reproduce existing measurements |

Related: [[Home]]
