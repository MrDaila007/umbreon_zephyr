# Passive background log, 2026-12-12

## Setup [VERIFIED]
- Debug Probe (2e8a:000c) UART on `/dev/ttyACM0`, 115200. `/dev/ttyUSB0` not touched. No flash/reset/openocd.
- Tool: `../scripts/passive_capture.py 1800 console.log` (stored gzipped as `console.log.gz`) (pyserial, host epoch timestamp per line). The only bytes sent: `$GET`, `$SNS`, `$SNSPROF`, once at the start and once at the end (read-only per docs/wifi-protocol.md: `$SNSPROF` does no I2C, `$SNS` reads cached values). Old `idle_watch.py` was NOT used because it sends `$DBG:2`.
- Capture: 1803 s (2026-12-12 host epoch 1797111803..1797113608), 23052 lines. Analysis: `analyze.py` (same dir).
- Firmware `FWV=2.0.19 (e1b8c36)` (from `$GET`). Bench build (UART0 console, `$EV` enabled). WiFi capture not done (skipped, not trivial).
- Uptime at start 14013 s (3.9 h), at end 15816 s: no reset for the whole 4.4 h. No boot banner in the log.

## Results [VERIFIED unless marked]
| Item | Value |
|---|---|
| Boot banners / watchdog resets | 0 / 0 (uptime monotonic; `restarts` counter 258 -> 324) |
| `$EV` counts | SNS_OFF 66, SNS_ON 66, I2C_REC 11, SNS_REC 22 (11 start+11 end), MODE 22, STOP 12 (11 src=recovery, 1 src=cutoff), BAT_CUTOFF 1 |
| Bus stalls (I2C_REC, "I2C1 stuck") | 11 in 1803 s = one per 164 s (earlier soak: one per ~286 s). Intervals s: 45,130,512,230,77,20,59,22,272,9 |
| Recovery time (SNS_REC start->end) | 1768..1878 ms, typical 1872 ms (earlier: ~1.8 s). Control stream gaps 1.87-1.97 s (11 gaps) |
| restart_ms per sensor (66 restarts) | s0 159-209, s1 173-177, s2 416-418, s3 360-362, s4 199-203, s5 277-333 (very repeatable) |
| Sensors online | always 6 in `$SNS`/recovery lines; all 6 go SNS_OFF together in every stall |
| 9999 share in idle CSV (22273 rows) | s0 43.2%, s5 18.3%, s1..s4 0.0%. `$SNSSTAT` cumulative since boot: s0 invalid 58%, s5 55% at start; s1..s4 <0.001% |
| `$SNSPROF` start -> end | over 92 -> 120 (period overruns), max=325024 us unchanged, err per sensor 19-29 -> 23-37 |
| IMU | no `$EV IMU` errors. yaw 0.0 at rest; heading -14.6 -> -14.9 (0.3 deg/10 min drift while still) |
| Log levels | err 90 (i2c_dw 52, VL53L0X_ENH 38), wrn 215 (sensors 143, VL53L0X_ENH 72); all inside stall episodes except one `ABR and STOP`/write-fail/ClearInterrupt cluster at uptime ~14450 s with no I2C_REC |
| Battery | one `$EV:14104440,BAT_CUTOFF,state=on,v=6.00` + `STOP src=cutoff`; no `state=off` afterwards; no `$BAT` samples in the stream |
| `#WIFISTATUS` | literal line every 10 s (180 lines), no `$EV` WiFi events |

Disturbance [VERIFIED from data, cause ASSUMED]: at uptime ~14795 s heading changed -14.7 -> -6.4 with yaw up to 21 deg/s, and s0/s5 changed from 9999/~100 to ~540/~330 mm; at ~14960 s a speed value up to 4 m/s-like decayed (tacho moved by hand) with steer/target 0. [ASSUMED] The owner moved the car / spun a wheel; so the run was not strictly at rest.

## Findings (candidate tasks)
1. **High: ToF bus stall rate and cost regressed vs soak.** 11 stalls/30 min (1 per 164 s vs 286 s), each a ~1.9 s full-array outage, STOP + MODE=RECOVERY. Evidence: 11 `I2C_REC`, `rc=0`. Task: "Root-cause i2c1 stalls on idle bench (~1/164 s on 2.0.19) and avoid the whole 6-sensor restart". Likely cause of recovery length: sequential restart_ms 159-418 each, 1.87 s total [ASSUMED].
2. **High: low-voltage cutoff latched at v=6.00 with BLV=6 and never cleared.** Exact-threshold value suggests quantisation or bench supply on the probe/USB; cutoff blocks rearming. Task: "Verify BAT_CUTOFF on bench: log voltage periodically, add hysteresis/`$EV` state=off, check 6.00 reading".
3. **Medium: UART console output is interleaved mid-line** (log lines, `$EV`, CSV, `$SNS`) - e.g. `... [vl53l0x@31] r$EV:14273786,SNS_ON,idx=4 / estarted`; 1 of 22299 CSV rows corrupted, many log lines split. Task: "Make console TX line-atomic (log vs telemetry)".
4. **Medium: stall also stops/leaves recovery while IDLE** (`$RUN:6` emitted, STOP src=recovery 11x) - expected, but a bench stall interrupts telemetry for 1.9 s; consider recovery of single sensor.
5. **Low: one i2c error burst without bus recovery** (ABR and STOP, write failed, ClearInterrupt failed on sensor 1, uptime ~14450 s) - check it self-heals silently.
6. **Low: s0 (hard-right) and s5 (hard-left) report 9999 55-58% of samples** over the 4 h uptime (open space / range) - not a fault; check `SMX=2000` vs 9999 sentinel handling [ASSUMED: environmental].
7. **Low: `$SNSPROF over` grows (92->120) and max=325 ms** acquisition interval: matches the 1.9 s recoveries.
8. **Low: heading drift 0.3 deg/10 min at rest; yaw jitter 0.0**, fine. `#WIFISTATUS` literal text every 10 s on the console is noise.
