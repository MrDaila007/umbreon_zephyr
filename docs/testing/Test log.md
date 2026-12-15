---
tags: [testing]
created: 2026-12-13
---

# Test log

One row per hardware test or capture, newest first. It ties each result to the firmware version and commit, the build, the setup and the settings, so a change in behaviour can be traced to a step. Raw data is in `data/bench/` (outside the vault, see `data/bench/README.md`). Analysis: [[robot/Physical tests]]. Stall trend: [[testing/i2c1 stall rate]].

Registry of all versions with status and the last stable one: [[testing/Firmware versions]].

Firmware version to commit map (from `src/version.h` at each commit; commit times CET):

| FW | Commit | Commit time | Change |
|---|---|---|---|
| 2.0.15 | `cf78544` | 2026-12-11 00:46 | refuse motion before control starts |
| 2.0.16 | `f031fc8` | 2026-12-11 13:55 | speed PID from pulse interval (UMB-42) |
| 2.0.17 | `e493d2e` | 2026-12-11 14:52 | manual `$DRV` keeps mode state (UMB-43) |
| 2.0.18 | `89babd5` | 2026-12-11 14:57 | launch windup cap (UMB-40) |
| 2.0.19 | `e1b8c36` | 2026-12-11 18:15 | stuck ToF bus recovery (UMB-44, [[decisions/ADR-004 Stuck ToF I2C bus recovery]]) |
| 2.0.20 | `6295983` | 2026-12-11 18:54 | launch defaults MSP 1535, KOP 25, KOM 400 (not flashed as of 2026-12-13) |

A time shown as "before 13:41" or "after 14:57" is bounded by neighbours, not measured. Times of dev builds are earlier than their commit time. Battery voltage was logged only in T-20261211-03 and -04 (7.95 V) and, as a cutoff event, in T-20261212-01.

## Log

| ID | Date | FW (commit) | Build | Setup | Settings vs defaults | Duration | Result | Data | Related |
|---|---|---|---|---|---|---|---|---|---|
| T-20261215-02 | 2026-12-15 11:48–11:53 | ESP 1.1.0 (`2999bbe`) with OTA_KEY set by owner | ESP release build | FTDI on ESP UART (log capture, recovery path); key in owner-made `~/.config/umbreon/ota_key` (0600) | — | ~5 min | Keyed image flashed via FTDI (app only, 0x10000). `/ota/nonce` 200. **OTA:** `esp_ota.py --allow-same` uploaded 538 960 B in ~9 s → `HTTP 200 … sha256=a1d8…, rebooting`; WS: `# OTA: begin`, `# OTA: ok, rebooting`, `# OTA: stack http min free 2448 bytes`; UART banner after reboot, no rollback line; after reconnect `/ota/nonce` 200 (not pending) → new image in ota_1 validated. Heap 46–47 KB free, min 39–41 KB. **Negative:** wrong HMAC → 403 `authentication failed`; missing auth → 401; reused nonce → 403 `nonce missing, expired or already used`; no `# OTA: begin` on WS for any of them | Tool reported "ESP did not come back": the PC auto-switched to InnoWarsaw while the AP was down, not an ESP fault. Rollback path not exercised. Car bridge not checked (FTDI attached) | UMB-69 |
| T-20261215-01 | 2026-12-15 11:38–12:00 | ESP 1.1.0 (`2999bbe`) | ESP release build, two-OTA table | FTDI on ESP UART (`/dev/ttyUSB1`); car on Debug Probe. Full 2 MB backup of ESP 1.0.0 first | — | ~20 min | Flash hashes verified. First boot: SDK asserted in `esp_mac_init()` on `Init NVS error=4365` (`ESP_ERR_NVS_NO_FREE_PAGES`) in a loop — the new table shrinks NVS 0x6000→0x4000 and overwrites its tail with otadata. `esptool erase_region 0x9000 0x4000` fixed it: banner `# ESP: 1.1.0 (2999bbe) dev`, AP 192.168.4.1, HTTP/WS up. Over WiFi: page 200, WS hello `heap=46140/35708`, `#ESPVER` OK, `/ota/nonce` → 403 (no OTA_KEY). Docs fixed (`181b642`). PC WiFi adapter (RTL8822BU) hung again and was replugged | OTA upload and rollback not tested (no key); car bridge not checked (FTDI attached) | UMB-69 |
| T-20261214-03 | 2026-12-14 19:20 | car 2.0.27 bench (`7035b65` dev+dirty) + ESP 1.0.0 (`981fdfb`) | bench | FTDI disconnected, ESP↔car UART restored, Debug Probe on UART0. PC USB WiFi adapter (RTL8822BU) firmware hung and had to be replugged | — | ~1 min | Over WS: hello `ESP=1.0.0 (981fdfb) dev`; `#ESPVER` OK; `$GET` → full `$CFG` (~470 bytes, ends `FWV=2.0.27 (7035b65) dev+dirty`); 113 telemetry lines in ~9 s. Car bridge confirmed; the earlier lack of reply was the FTDI on the UART lines | — | UMB-55, UMB-68 |
| T-20261214-02 | 2026-12-14 15:25–15:40 | ESP pre-1.0.0 (`dcad330`), then ESP 1.0.0 (`981fdfb`); car 2.0.27 | ESP release build from `umbreon_zephyr-mono` | ESP flashed via FTDI on `/dev/ttyUSB1` (backup of the old 2 MB flash first: `umbreon_zephyr-mono/data/bench/2026-12-14-esp-flash/esp_backup_before.bin`, not in git). Debug Probe unplugged | — | ~15 min | Both flashes verified by hash. AP `Umbreon` up, saved PC profile connects. Web page has the side-sensor map and the ESP badge; WS hello `ESP=1.0.0 (981fdfb) dev`, `#ESPVER` OK. After the 1.0.0 flash the AP did not appear until a second reset (`esptool chip_id --after hard_reset`). `$GET` over WS: no reply from the car while the FTDI stays attached | — | UMB-55, UMB-68 |
| T-20261214-01 | 2026-12-14 15:12 | 2.0.27 (`7035b65`, label `dev+dirty`: untracked capture dir) | bench + `CONFIG_APP_WIFI_DEBUG_UART_MIRROR=y` | Wheels not driven, Debug Probe SWD + UART. Flash via `make flash-probe`, 3 resets via openocd. Config backed up before flash | NVS from 2.0.19: LMS 80, MSP 1535, KOP 25, KOM 400, STK 25 → 2000 ms, STL 50 → 4000 ms | ~15 min | Boot OK, `$BOOT:READY` at 7.4 s, 6/6 ToF, IMU bias 1.218 °/s, CSV telemetry flowing. NVS v14→v15 migration: STK 2000, STL 4000, all other keys identical to the backup. `$SAVE` OK; after reset no re-migration, values kept. `$CFG` 451 bytes. A first bench build without the UART0 mirror showed no protocol output on UART0 (not a fault: replies go to WiFi only) | `data/bench/2026-12-14-preflash/`, `data/bench/2026-12-14-flash-2.0.27/` | UMB-64, UMB-65 |
| T-20261212-01 | 2026-12-12 22:43 | 2.0.19 (`e1b8c36`) | bench | Idle on the bench, Debug Probe UART, passive (only `$GET`/`$SNS`/`$SNSPROF` sent, no `$DBG`). Uptime 3.9 h at start, no reset. Battery at BAT_CUTOFF v=6.00 from t=91 s. Car touched near t=782 s and t=947 s [ASSUMED] | MSP 1535, KOP 25, KOM 400 (in NVS); LMS 80, BLV 6, DBG 1, SNS 6 | 1803 s | 11 I2C_REC stalls (1 per 164 s, 22 per h), 0 resets, recovery 1.77 to 1.88 s, 2 of 11 with rc=-16. 1 BAT_CUTOFF | `data/bench/2026-12-12-passive/` (`analyze.py`) | UMB-56, UMB-60, [[testing/i2c1 stall rate]] |
| T-20261211-19 | 2026-12-11, after 18:46, time not recorded | 2.0.19 (`e1b8c36`) [VERIFIED later by `$GET` in T-20261212-01] | bench | Owner power cycle, `$GET` | MSP 1535, KOP 25, KOM 400 saved to NVS | n/a | `RST=por`, settings persisted; lesson `$RST` is not a reboot | none saved | [[journal/2026-12-11]] Step 8, [[decisions/ADR-003 Launch tuning defaults]] |
| T-20261211-18 | 2026-12-11 18:44 to 18:46 | 2.0.19 (`e1b8c36`) | race or bench [UNKNOWN] | Floor, WiFi, owner present, obstacle stop at front ToF < 1000 mm | MSP 1535, KOP 25, KOM 400 | 5 runs, 0.01 to 2 s each | 0.3 m/s peak 0.46; 0.5 holds 0.50 to 0.52; 0.8 peak 0.56 (not reached). WiFi drop in `floor4_s050` | `data/bench/floor4_*.txt`, `floor4b_*.txt` | UMB-40, [[robot/Physical tests]] 2.4 |
| T-20261211-17 | 2026-12-11 18:41 | 2.0.19 (`e1b8c36`) | same | Floor, same as above | MSP 1545, KOP 18, KOM 300 | 2 runs | 0.3 m/s peak 0.57, 0.5 m/s peak 0.64 | `data/bench/floor3_*.txt` | UMB-40 |
| T-20261211-16 | 2026-12-11 18:40 | 2.0.19 (`e1b8c36`) | same | Floor, same as above | MSP 1550, KOP 18, KOM 300 | 3 runs | 0.3 peak 0.60, 0.5 peak 0.71; 0.8 aborted by obstacle 412 mm | `data/bench/floor2_*.txt` | UMB-40 |
| T-20261211-15 | 2026-12-11 18:16 | 2.0.19 (`e1b8c36`) | bench | Idle soak, car standing still, Debug Probe UART, `idle_watch.py` ($DBG:2), fresh boot | defaults of 2.0.15 assumed [ASSUMED]; DBG 2 set by script | 895 s run (capture 15 min) | 0 resets, 3 bus stalls (1 per 298 s), recovery 1.74 to 1.79 s | `data/bench/idle_watch_umb44_2019.bin.gz` | UMB-44, [[decisions/ADR-004 Stuck ToF I2C bus recovery]] |
| T-20261211-14 | 2026-12-11 17:57 | 2.0.18* (`89babd5` + UMB-44 round 2, dev) | bench | Idle soak, as above. Car was moved during the second segment | as above | 892 s run | 0 watchdog resets, 2 stalls (1 per 446 s), recovery 1.79 and 1.80 s, one POR reset at 607 s (cause unknown) | `data/bench/idle_watch_umb44_r2.bin.gz` | UMB-44 |
| T-20261211-13 | 2026-12-11 17:41 | UMB-44 round 1 dev build (no version line) | bench | Idle soak, as above | as above | 495 s run (capture 15 min) | 0 resets, 1 stall at 504.7 s that never recovered (1818 failed attempts of ~216 ms) | `data/bench/idle_watch_umb44.bin.gz` | UMB-44 |
| T-20261211-12 | 2026-12-11 17:21 | 2.0.18 (`89babd5`), before the UMB-44 fix | bench | Idle soak, as above, car moved by owner at times | defaults of 2.0.15 assumed [ASSUMED]; DBG 2 set by script | 862 s run (capture 15 min) | 5 watchdog resets, each from a bus stall (1 per 172 s; only stalls that hit the watchdog are counted, so this is a lower bound), reboot ~7 s each | `data/bench/idle_watch.bin.gz` | UMB-44 |
| T-20261211-11 | 2026-12-11 17:20 | 2.0.18 (`89babd5`) | bench | Wheels up, Debug Probe UART | defaults | 5 s | `$DRV` 0.3 m/s: ESC sd 1.7 us, 0 jumps over 10 us of 42 | `data/bench/drv_2018.txt` | UMB-42 |
| T-20261211-10 | 2026-12-11, 14:57 to 17:20, time not recorded | 2.0.18 | bench | Car with FW 2.0.18, manual mode | defaults | short | 12 CSV lines in MANUAL at 399 to 401 ms (before the fix: 0) | not saved | UMB-43, [[journal/2026-12-11]] Step 4 |
| T-20261211-09 | 2026-12-11 14:34 | 2.0.16 or 2.0.17 | race or bench [UNKNOWN] | Floor, WiFi, single steps 0.3, 0.5, 0.8 m/s | MSP 1550, KOP 18, KOM 300 | 3 runs, 1.5 to 3 s | Peaks 0.68, 0.82, 0.89 m/s (overshoot), first pulse 1.0 to 1.2 s | `data/bench/floor_s030.txt`, `_s050`, `_s080` | UMB-40 |
| T-20261211-08 | 2026-12-11 14:27 | 2.0.16 or 2.0.17 | race or bench [UNKNOWN] | Floor, WiFi, owner present, one run with 3 steps 0.3, 0.5, 0.8 | MSP 1550, KOP 18, KOM 300 | about 6.6 s | Peaks 0.66, 0.54 plateau, 0.86; two speed-loss stalls after 4 s | `data/bench/floor_steps_1.txt` | UMB-40, UMB-43 |
| T-20261211-07 | 2026-12-11 13:56 | 2.0.16 (UMB-42 final, dirty build before `f031fc8`) | bench | Wheels up, `$BAT:7.95` | defaults | 5 s | 0.3 m/s: ESC sd 2.6 us, 0 jumps of 43 | `data/bench/drv_final.txt` | UMB-42 |
| T-20261211-06 | 2026-12-11 13:54 | UMB-42 dev build | bench | Wheels up | defaults | two runs | 0.3 and 0.5 m/s `$DRV` | `data/bench/drv_after3_*.txt` | UMB-42 |
| T-20261211-05 | 2026-12-11 13:48 | UMB-42 dev build | bench | Wheels up | defaults | three runs | 0.15, 0.3, 0.5 m/s `$DRV` | `data/bench/drv_after2_*.txt` | UMB-42 |
| T-20261211-04 | 2026-12-11 13:44 | UMB-42 dev build (2.0.16) | bench | Wheels up, `$BAT:7.95` | defaults | 6 s | `$DRV` 0.3 m/s after the fix | `data/bench/drv_after.txt` | UMB-42 |
| T-20261211-03 | 2026-12-11 13:41 | 2.0.15 (`cf78544`) | bench | Wheels up, `$BAT:7.95` | defaults | 6 s | `$DRV` 0.3 m/s before the fix: ESC sd 13.6 us, 32 of 55 jumps over 10 us | `data/bench/drv_before.txt` | UMB-42 |
| T-20261211-02 | 2026-12-11 13:01 | 2.0.15 (`cf78544`) | bench | Manual `$GET` over UART (helper not kept) | defaults, full `$CFG` | n/a | Defaults record (MSP 1550, KOP 18, KOM 300, LMS 80, BLV 6, SNS 6) | `data/bench/get_raw.txt`, `get_2015.txt` | [[robot/Physical tests]] 1 |
| T-20261211-01 | 2026-12-11, before 13:41, time not recorded | 2.0.15 (`cf78544`) | bench | Debug Probe UART, owner checked OLED and web UI | defaults | n/a | Startup lock, `$GET`, NVS persistence, OLED menu, ESP8266 WiFi UI pass; manual motor jerky | none saved | UMB-34, [[journal/2026-12-11]] Step 1 |
| T-20261210-03 | 2026-12-10 19:19 | a bench build, about 2.0.14 [UNKNOWN] | bench (columns swapped) | Wheels up, Debug Probe UART | not recorded | 3 s | `$DRV` 1.0 m/s, 44 rows | `data/bench/speed_verify_d1.csv` | [[robot/Physical tests]] 2.1 |
| T-20261210-02 | 2026-12-10 19:15 | about 2.0.14 [UNKNOWN] | bench | Wheels up | not recorded | 12 s | `$DRV` 0.6, 0.3, 0.2 m/s, limit cycle below ~0.19 m/s | `data/bench/speed_low_d1.csv` | [[robot/Physical tests]] 2.1 |
| T-20261210-01 | 2026-12-10 19:13 | about 2.0.14 [UNKNOWN] | bench | Wheels up | not recorded | about 22 s | `$DRV` steps 0.5, 1.0, 1.5, 2.0, 1.0, 0.5 m/s; open-loop part not saved | `data/bench/speed_steps_d1.csv` | [[robot/Physical tests]] 2.1 |

23 tests logged. Idle ToF stall data exist only for T-20261211-12 to -15 and T-20261212-01.

## How to add an entry

Rule: every hardware test gets an entry with FW version, commit and data file before any conclusion is drawn from it. A test with no saved data gets an entry too, with "not saved".

1. Take the next ID `T-YYYYMMDD-NN` for the day.
2. Update the row of that version in [[testing/Firmware versions]] (status, tests, problems). Read the FW from `$GET` (`FWV=`) or the boot line. For a dirty build write `*` and the base commit. Add a row to the version table above when a commit bumps `FW_VERSION`.
3. Save the raw capture under `data/bench/<date>-<name>/` with a README, and list it in `data/bench/README.md`.
4. Fill the row from the template [[templates/Test entry]]: date, FW (commit), build, setup (power source, battery voltage, who touched the car), settings changed vs defaults (from `$CFG`), duration, key numbers, data path, task or ADR.
5. If the test measures a rate (stalls, resets), add it to the table in [[testing/i2c1 stall rate]].

Related: [[Home]], [[testing/Firmware versions]], [[robot/Physical tests]], [[testing/i2c1 stall rate]], [[templates/Test entry]]
