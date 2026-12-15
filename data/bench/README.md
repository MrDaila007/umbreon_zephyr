# data/bench: raw physical test data

Raw logs of the Umbreon race car bench and floor tests, 2026-12-10 and 2026-12-11 (CET). Copied from `/tmp/umb-bench/` so they survive a reboot. Original file names are kept. Nothing here was edited.

This directory is outside the Obsidian vault. The analysis is in the vault note `docs/robot/Physical tests.md`. Recompute every table with `python3 scripts/analyze_physical_tests.py all` (reads only these files, opens no device).

Times of the idle soaks are the end time of the file minus the capture length (start inferred). Times of the `drv_*` and `speed_*` files are file modification times. Floor times come from the first PC timestamp in each file.

Not copied on purpose: ELF images, build logs, ESP build log and index page, host test logs, review logs, patches, `wifi_config.h` and anything with credentials.

## Formats

- **D1 CSV** (`speed_*_d1.csv`): header `t,ms,mode,phase,steer,esc,spd_f,spd_i,target,p,i,d,yaw,turns,tick_us,drops`. One row per control tick (80 ms). `t` is PC seconds since the script start. In `speed_steps_d1.csv` and `speed_low_d1.csv` the live speed is `spd_i` and `spd_f` is 0.00. In `speed_verify_d1.csv` it is the other way round (a bench build with the columns swapped).
- **D1 lines** (`$D1:ms,mode,phase,steer,esc_us,spd_ctrl,spd_count,target,p,i,d,yaw,turns,tick_us,tx_drops`): see `docs/wifi-protocol.md`. `spd_ctrl` is the speed the PID used (pulse interval). `esc_us` is the ESC pulse in microseconds. `target` is the slew-limited setpoint.
- **Run CSV** (`ms,s0..s5,steer,speed,target,yaw,heading`): s0 Hard-Right, s1 Front-Right, s2 Right 45 deg, s3 Left 45 deg, s4 Front-Left, s5 Hard-Left, in mm (9999 = no target). 80 ms in idle, every 400 ms in MANUAL (divider 5).
- **floor text files**: each line is a PC epoch timestamp (seconds, WebSocket frame arrival time, not the car time) plus one car line (`$D1:` row, run CSV row, `$EV`, `$ACK`). `#STEP <m/s>` marks the start of a step.
- **drv text files**: raw UART capture (no PC timestamp), `$D1:` and CSV lines mixed with `$ACK`, `$EV`, `$BAT`.
- **idle `.bin.gz`**: raw UART bytes with ANSI colour codes and CR/LF log lines, gzip. Decompress with `gzip -dc`.

## Files

| File | Date, time (CET) | Firmware | Condition | Script | Format |
|---|---|---|---|---|---|
| `speed_steps_d1.csv` | 2026-12-10 19:13 | ~2.0.14 era (owner; no version string in file) | wheels up, Debug Probe UART | `scripts/speed_steps.py` part 2: `$DRV` steps 0.5, 1.0, 1.5, 2.0, 1.0, 0.5 m/s, 3.5 s each, then 0 for 1 s. Part 1 (open-loop `$ESC:1560/1590/1620/1650`, 2 s each) was printed only, not saved | D1 CSV, 280 rows |
| `speed_low_d1.csv` | 2026-12-10 19:15 | same | wheels up | `scripts/speed_low.py`: 0.6, 0.3, 0.2 m/s, 4 s each, then 0 | D1 CSV, 165 rows |
| `speed_verify_d1.csv` | 2026-12-10 19:19 | a bench build, columns swapped | wheels up | `scripts/speed_verify.py`: 1.0 m/s for 3 s | D1 CSV, 44 rows |
| `drv_before.txt` | 2026-12-11 13:41 | 2.0.15 (cf78544 per `get_2015.txt`), before UMB-42 | wheels up, `$BAT:7.95` | `scripts/drv_measure.py` 0.3 m/s, 6 s | UART capture |
| `drv_after.txt` | 13:44 | UMB-42 dev build (2.0.16) | wheels up, `$BAT:7.95` | `drv_measure.py` 0.3 m/s | UART capture |
| `drv_after2_0.15.txt`, `_0.3.txt`, `_0.5.txt` | 13:48 | UMB-42 dev build | wheels up | `drv_measure.py` 0.15, 0.3, 0.5 m/s | UART capture |
| `drv_after3_0.3.txt`, `_0.5.txt` | 13:54 | UMB-42 dev build | wheels up | `drv_measure.py` 0.3, 0.5 m/s | UART capture |
| `drv_final.txt` | 13:56 | UMB-42 final (2.0.16) | wheels up | `drv_measure.py` 0.3 m/s, 5 s | UART capture |
| `drv_2018.txt` | 17:20 | 2.0.18 (89babd5) | wheels up | `drv_measure.py` 0.3 m/s, 5 s | UART capture |
| `floor_steps_1.txt` | 14:27:44 | 2.0.16/2.0.17 (owner) | floor, WiFi, MSP 1550 / KOP 18 / KOM 300 | `scripts/floor_steps.py` 0.3 (3 s), 0.5 (2 s), 0.8 (1.5 s) in one run | floor text |
| `floor_s030.txt`, `floor_s050.txt`, `floor_s080.txt` | 14:34:06, 14:34:35, 14:35:04 | 2.0.16/2.0.17 | floor, same settings | `floor_steps.py` single step | floor text |
| `floor2_s030/050/080.txt` | 18:40:05, 18:40:42, 18:40:55 | 2.0.19 (e1b8c36) | floor, MSP 1550 / KOP 18 / KOM 300 | `floor_steps.py` | floor text |
| `floor3_s030.txt`, `floor3_s050.txt` | 18:41:51, 18:42:10 | 2.0.19 | floor, MSP 1545 / 18 / 300 | `floor_steps.py` | floor text |
| `floor4_s030.txt`, `floor4_s050.txt`, `floor4b_s050.txt`, `floor4_s080.txt`, `floor4b_s080.txt` | 18:44:15, 18:44:30, 18:45:57, 18:46:21, 18:46:32 | 2.0.19 | floor, MSP 1535 / KOP 25 / KOM 400. `floor4_s050` cut short by a WiFi drop. `floor4b_s080` aborted by an obstacle at 216 mm | `floor_steps.py` | floor text |
| `idle_watch.bin.gz` | 2026-12-11 17:21 to 17:36 | 2.0.18 (89babd5), before the UMB-44 fix | bench, car standing still, Debug Probe UART, 15 min | `scripts/idle_watch.py` | raw UART gzip. 5 watchdog resets |
| `idle_watch_umb44.bin.gz` | 17:41 to 17:56 | UMB-44 round 1 dev build (no version line in the log) | same | `idle_watch.py` | raw UART gzip. Bus stuck for good after 504 s |
| `idle_watch_umb44_r2.bin.gz` | 17:57 to 18:12 | UMB-44 round 2 dev build, `2.0.18 (89babd5*)` | same | `idle_watch.py` | raw UART gzip. One POR reset of unknown cause at 607 s |
| `idle_watch_umb44_2019.bin.gz` | 18:16 to 18:31 | 2.0.19 (e1b8c36), final | same | `idle_watch.py` | raw UART gzip. 0 resets, 3 bus stalls |
| `get_2015.txt` | 13:01 | 2.0.15 (cf78544) | bench | manual `$GET` over UART (helper not kept). Truncated at `SPD2` | `$CFG:` line + CSV |
| `get_raw.txt` | 13:02 | 2.0.15 (cf78544) | bench | manual `$GET` over UART (helper not kept) | full `$CFG:` line + CSV |

## Scripts (`scripts/`)

| Script | Purpose |
|---|---|
| `speed_steps.py`, `speed_low.py`, `speed_verify.py` | Wheels-up closed-loop `$DRV` steps over the Debug Probe UART (`/dev/ttyACM0`). Write the `*_d1.csv` files |
| `drv_measure.py` | One manual `$DRV` at a fixed speed, prints `$D1` statistics (ESC stdev, jumps over 10 us) |
| `floor_steps.py` | Floor steps over the WiFi WebSocket. Stops when a front ToF reads under 1000 mm |
| `step_stats.py` | Summary of one floor file (first motion, peak, last speed) |
| `idle_watch.py` | Logs the UART for N seconds and re-enables `$DBG:2` after each reboot |
| `pid_model.py` | Earlier small model: speed the per-tick count PID would see (ENH 2, WDM 0.06, 80 ms tick). Result is in the vault note |
| `analyze_physical_tests.py` | Added 2026-12-12. Recomputes the vault tables from the files above |

The measurement scripts open serial or network devices. Do not run them without the car prepared (wheels up for the bench ones).
