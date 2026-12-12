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

Related: [[Home]]
