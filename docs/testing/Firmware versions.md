---
tags: [testing, firmware]
created: 2026-12-13
---

# Firmware versions

Registry of every firmware version (`FW_VERSION` in `src/version.h`), with the highest test status it reached, the evidence and the known problems. Owner request (2026-12-13): know which version was the last stable one on which something worked. Evidence rows: [[testing/Test log]]; stall data: [[testing/i2c1 stall rate]]; measurements: [[robot/Physical tests]]; steps: [[journal/2026-12-11]].

## Status legend

| Status | Meaning |
|---|---|
| `built` | compiled only |
| `host-tested` | `make test-host` passes (host evidence says nothing about target behaviour) |
| `bench` | flashed, bench or wheels-up checks done |
| `soak` | long idle capture (15 min or more) on the flashed car |
| `floor` | floor runs |
| `track` | run on the race track |
| `stable` | owner-approved baseline. Set only by the owner |
| `broken` | a defect makes it unusable; the reason is in the row |
| `superseded` | replaced by a newer version that fixes a named problem |

Statuses are cumulative in the order built, host-tested, bench, soak, floor, track. The table shows the highest reached. `broken` and `superseded` are added on top, with a reason.

## Current

| Item | Value |
|---|---|
| On the car now | 2.0.27 (`7035b65`, bench build with UART0 mirror, `dev+dirty`) [VERIFIED: `$BOOT` and `$GET` 2026-12-14, T-20261214-01]. Rollback: `fw/2.0.19` |
| Last stable | 2.0.19 (`e1b8c36`), **STABLE, approved by the owner 2026-12-13**. Reason: the newest version with flashed evidence (bench, soak, floor) and no open regression; it fixes the watchdog resets of 2.0.18 (UMB-44). Open caveat: ToF bus stalls still occur (12 to 22 per hour on the bench, each recovered in about 1.8 s) |
| Newest built | 2.0.50 (`6848e8b`, `feature/zephyr-v4.4`, `FW_VERSION` in `src/version.h` at `667486d`) [VERIFIED: source]. Not flashed. Newest flashed: 2.0.27 (bench, 2026-12-14) |

## Versions, newest first

"Flashed" means a `FWV=` or boot line, or an owner statement, ties the version to a car. Dates are commit dates (CET). Branch is where the commit lives today.

| FW | Commit(s) | Date | Branch | What changed | Highest status | Tests | Known problems | Flashed |
|---|---|---|---|---|---|---|---|---|
| 2.0.50 | `6848e8b` | 2026-12-15 | `feature/zephyr-v4.4` (merged `667486d`) | fix: STOP during sensor recovery stays silent (UMB-71) | `built` | none on hardware |  | N |
| 2.0.49 | `e77c731` | 2026-12-15 | `fix/umb-71-quiet-repeat-stop` | fix: silent repeated STOP when the car is already idle (UMB-71) | `built` | none on hardware |  | N |
| 2.0.48 | `58986e7` | 2026-12-14 | `feature/zephyr-v4.4` (pushed) | fix: compile bridge-only rx reset state out of race builds | `built` | none on hardware |  | N |
| 2.0.47 | `d55246e` | 2026-12-14 | `feature/zephyr-v4.4` (pushed) | fix: reset wifi_cmd parser exactly at the resume boundary in the RX ring | `built` | none on hardware |  | N |
| 2.0.46 | `b8bd8c9` | 2026-12-14 | `feature/zephyr-v4.4` (pushed) | fix: NAK:mute when no UART log backend can be muted | `built` | none on hardware |  | N |
| 2.0.45 | `a0bf760` | 2026-12-14 | `feature/zephyr-v4.4` (pushed) | fix: flash tool refuses images exceeding the 5 min session at 115200 (--force overrides) | `built` | none on hardware |  | N |
| 2.0.44 | `478feb1` | 2026-12-14 | `feature/zephyr-v4.4` (pushed) | docs: explain why the bench firmware does not reset the ESP at boot | `built` | none on hardware |  | N |
| 2.0.43 | `7aeb342` | 2026-12-14 | `feature/zephyr-v4.4` (pushed) | test: real pin-state model for ESP sequences and flash-lock motion refusal | `built` | none on hardware |  | N |
| 2.0.42 | `2312daf` | 2026-12-14 | `feature/zephyr-v4.4` (pushed) | fix: flash tool waits 60 s for DONE, parses DONE warnings, main-level tests with fake serial/esptool | `built` | none on hardware |  | N |
| 2.0.41 | `ccd46db` | 2026-12-14 | `feature/zephyr-v4.4` (pushed) | fix: accept $ESPRST only while the car is idle | `built` | none on hardware |  | N |
| 2.0.40 | `05984a7` | 2026-12-14 | `feature/zephyr-v4.4` (pushed) | fix: robust UART0 console mute/unmute (saved log levels, NULL printk hook, backend table check) | `built` | none on hardware |  | N |
| 2.0.39 | `105dfb2` | 2026-12-14 | `feature/zephyr-v4.4` (pushed) | fix: swallow ESP boot banner until UART1 is quiet and reset wifi_cmd line parser on resume | `built` | none on hardware |  | N |
| 2.0.38 | `0d38300` | 2026-12-14 | `feature/zephyr-v4.4` (pushed) | fix: drain UART0 until quiet and reset console parser before motion unlock | `built` | none on hardware |  | N |
| 2.0.37 | `214d37d` | 2026-12-14 | `feature/zephyr-v4.4` (pushed) | fix: mute UART0 telemetry mirror under the console mutex during flash bridge | `built` | none on hardware |  | N |
| 2.0.36 | `7a6bbcd` | 2026-12-14 | `feature/zephyr-v4.4` (pushed) | fix: bridge TX pumped from thread, RX-only ISRs (no ISR-to-ISR tx_enable nesting) | `built` | none on hardware |  | N |
| 2.0.35 | `6579309` | 2026-12-14 | `feature/zephyr-v4.4` (pushed) | fix: raise ESP flash bridge idle timeout to 45 s (unmeasured, esptool erase is silent) | `built` | none on hardware | idle timeout 45 s is unmeasured (Open questions Q14) | N |
| 2.0.34 | `d069bcf` | 2026-12-14 | `feature/zephyr-v4.4` (pushed) | fix: restore original CRLF line endings in Makefile, dtsi and wifi_cmd.h | `built` | none on hardware |  | N |
| 2.0.33 | `9a286d3` | 2026-12-14 | `feature/zephyr-v4.4` (pushed) | docs: ESP flash via RP2350 backup path, pin table, UART0 commands | `built` | none on hardware |  | N |
| 2.0.32 | `f8b1a6d` | 2026-12-14 | `feature/zephyr-v4.4` (pushed) | feat: tools/esp_flash_via_rp.py and make esp-flash-rp | `built` | none on hardware |  | N |
| 2.0.31 | `f443701` | 2026-12-14 | `feature/zephyr-v4.4` (pushed) | feat: bench-only ESP flash bridge ($ESPFLASH/$ESPRST on UART0) with motion lockout | `built` | none on hardware | bench-only; race build has no `$ESPFLASH` | N |
| 2.0.30 | `4daf59f` | 2026-12-14 | `feature/zephyr-v4.4` (pushed) | feat: ESP RST/D3 open-drain pins on GP20/GP21, released at boot, reset/bootloader helpers | `built` | none on hardware |  | N |
| 2.0.29 | `babbd6c` | 2026-12-14 | `feature/zephyr-v4.4` (pushed) | chore: ignore test_esp_ctl binary | `built` | none on hardware |  | N |
| 2.0.28 | `9ef0eff` | 2026-12-14 | `feature/zephyr-v4.4` (pushed) | feat: pure ESP reset/bootloader sequencing and flash-bridge session logic | `built` | none on hardware |  | N |
| 2.0.27 | `3bea652` | 2026-12-13 | `feature/zephyr-v4.4` (pushed), `feat/umb-65-fw-channel` | stricter STABLE tag check, dirty-unknown guard, channel arg, no CH/DIRTY in `$CFG` (UMB-65 review) | `bench` (boot, NVS migration, `$SAVE`; no motion yet) | T-20261214-01 | needs `CONFIG_APP_WIFI_DEBUG_UART_MIRROR=y` for protocol on UART0 | Y (2026-12-14) |
| 2.0.26 | `bbf10ee` | 2026-12-13 | `feat/umb-65-fw-channel` | firmware channel flag dev/stable, dirty marker, `make build-stable` gate (UMB-65) | `built` (superseded by 2.0.27) | — | — | N |
| 2.0.25 | `d6f1af8` | 2026-12-13 | `feature/zephyr-v4.4` (pushed), `feat/umb-64-time-based-thresholds` | nominal-period EMA alpha, reject tick-like STK/STL, CRLF and comment cleanups | host-tested (`make test-host`, race and bench builds PASS, Step 20) | none on hardware | needs bench check of UMB-11 and the STK/STL migration (NVS v15) | N |
| 2.0.24 | `2e6ff5a` | 2026-12-13 | same | report `$RUN` stuck_time in ms | built | none | | N |
| 2.0.23 | `b0a6dab` | 2026-12-13 | same | filter and decay constants anchored at the 80 ms reference period | built | none | | N |
| 2.0.22 | `5684554` | 2026-12-13 | same | keep CRLF line endings in car.c, imu.c, tests.c | built | none | | N |
| 2.0.21 | `1482812` | 2026-12-13 | `fix/umb-11-reverse-steer` and the above | reverse steers toward the near wall, side latched, burst K-turn signs kept (UMB-11) | built | none | | N |
| 2.0.20 | `6295983` | 2026-12-11 | `feature/zephyr-v4.4` line | floor-tuned launch defaults MSP 1535, KOP 25, KOM 400 (UMB-40, [[decisions/ADR-003 Launch tuning defaults]]) | built | none (same values were tried on 2.0.19 via NVS in T-20261211-18) | never flashed as of 2026-12-13 | N |
| 2.0.19 | `e1b8c36` | 2026-12-11 | `fix/umb-44-i2c-wdt`, `chore/import-esp8266-bridge` | recover a stuck ToF I2C bus without starving the watchdog (UMB-44, [[decisions/ADR-004 Stuck ToF I2C bus recovery]]) | `soak` + `floor` (no track). **`stable`** (owner 2026-12-13) | T-20261211-15, -16, -17, -18, -19, T-20261212-01 | ToF bus stalls remain: 3 in 895 s (fresh), 11 in 1803 s (4 h uptime, battery at cutoff 6.00 V); recovery 1.74 to 1.88 s, 2 of 11 with rc=-16. 0.3 m/s launch peaks 0.46 (target 0.3). WiFi dropped twice on the floor | Y (on the car now) |
| 2.0.18 | `89babd5` | 2026-12-11 | `fix/umb-40-launch-windup` | cap launch windup at the first tacho pulse (UMB-40) | `soak`. `superseded` by 2.0.19: idle watchdog resets from bus stalls | T-20261211-10, -11, -12, (-14 on a dev build `89babd5*`) | 5 watchdog resets in 862 s at idle (UMB-44) | Y |
| 2.0.17 | `e493d2e` | 2026-12-11 | `fix/umb-43-manual-telemetry` | manual `$DRV` refresh keeps mode state, CSV telemetry flows (UMB-43) | floor [ASSUMED] (flashed version in T-20261211-08, -09 is "2.0.16 or 2.0.17") | T-20261211-08, -09 (ambiguous) | no separate evidence; launch overshoot 0.82 to 0.89 m/s | unknown |
| 2.0.16 | `f031fc8` | 2026-12-11 | `fix/umb-40-launch-windup`, `fix/umb-43-manual-telemetry` | speed PID measures pulse-interval speed (UMB-42) | bench (dirty build before the commit) | T-20261211-04 to -07 (dev builds); -08, -09 ambiguous | not tagged: the bench runs used a dirty build, not the commit | unknown for the commit |
| 2.0.15 | `cf78544` | 2026-12-11 | `chore/import-esp8266-bridge` line | refuse motion before control starts; STOP aborts ESC calibration | bench. `superseded` by 2.0.16 | T-20261211-01, -02, -03 | ESC speed jitter sd 13.6 us (32 of 55 jumps over 10 us), manual motor jerky (UMB-42) | Y |
| 2.0.14 | `3a55054` | 2026-12-10 | `chore/import-esp8266-bridge` line | `$CFG` reply and OLED settings menu built from the shared table | bench [UNKNOWN, owner says "about 2.0.14"] | T-20261210-01 to -03 | version not recorded in the files | unknown |
| 2.0.13 | `938b43f` | 2026-12-10 | same | setting limits and defaults expanded from `shared/settings_params.def` | built | none | | unknown |
| 2.0.12 | none of its own (value exists only in the merge result `b8003d1`) | 2026-12-10 | same | merge of review fixes | built | none | | unknown |
| 2.0.11 | `83c6cce` | 2026-12-10 | `fix/review-2026-12-10` | 2026-12-10 review fixes, debug tooling and bench findings | built | none | | unknown |
| 2.0.10 | `f484438`, `6ccb2b5` | 2026-12-10 | `feature/zephyr-v4.4` line | CI workflow fix; snapshot of work in progress | built | none | | unknown |
| 2.0.9 | `5f8e377` | 2026-09-07 | `review/2026-12-10-full`, older line | docs: accelerator policy merged into AGENTS.md (version only bumped) | built | none | | unknown |
| 2.0.8 | `d3d874d` | 2026-07-10 | older line | maneuvering mode parameters made boolean | built | none | | unknown |
| 2.0.7 | `ff39d3f` | 2026-07-06 | older line | settings and display parameters for maneuvering modes | built | none | | unknown |
| 2.0.6 | `e05947d` | 2026-07-06 | older line | SNS recover action | built | none | | unknown |
| 2.0.5 | `3530f48` | 2026-07-06 | older line | build label shown in the UI | built | none | | unknown |
| 2.0.4 | `dd4da97` | 2026-07-06 | older line | race and bench build configurations | built | none | | unknown |
| 2.0.3 | `f116be2` | 2026-07-02 | older line | pinout docs (version only bumped) | built | none | | unknown |
| 2.0.2 | `5e6b334` | 2026-07-02 | older line | GP18 piezo buzzer support | built | none | | unknown |
| 2.0.1 | `232e10a` | 2026-07-02 | older line | show firmware commit metadata | built | none | | unknown |
| 2.0.0 | `355e8a6` | 2026-06-03 | older line | boot splash screen with logo and version | built | none | | unknown |

2.0.0 to 2.0.9 predate this registry (July to September 2026): no test evidence exists in the vault, so they are `built`, flashed unknown. `origin/feature/zephyr-v4.4` was at `0da7505` (2.0.20-era) on 2026-12-13; on 2026-12-15 it points at `87ef82b` (`git rev-parse origin/feature/zephyr-v4.4`), so 2.0.21 to 2.0.48 are pushed. Dev builds with no version bump (UMB-42 and UMB-44 rounds, marked `*` in the Test log) are not rows; their evidence is attached to the base version.

Commit to version was read from `git log --all -p -- src/version.h`. The commit that bumps the version is the build that was flashed, except for dev builds.

## ESP8266 bridge

The bridge firmware (`esp8266/`) has its own version, `ESP_VERSION` in `esp8266/include/bridge_version.h` (UMB-68), independent of the car `FW_VERSION`. Label: `1.0.0 (abc1234) dev[+dirty|+nogit]`. It is bumped by the pre-commit hook on commits touching `esp8266/main`, `esp8266/include` (except `wifi_config*`), `esp8266/CMakeLists.txt` or `esp8266/sdkconfig.defaults`; `BUMP_ESP_VERSION=0` skips it. Read it on the device: WebSocket hello line `ESP=<label>`, `#ESPVER` query, web UI header `ESP <version>`, boot line `# ESP: <label>`.

Rule: one row per ESP build that is flashed. Update the row with every flash or test (same status legend as the car; host evidence only reaches `host-tested`). Dev (`+dirty`) builds are rows only if flashed.

| ESP | Commit | Date | Built from | Status | Flashed | Notes |
|---|---|---|---|---|---|---|
| 1.1.0 | `7e975ab` | 2026-12-15 | `umbreon_zephyr-mono` (detached `7e975ab`), same version string, adds restart-intent marker + `#OTASTATE` | `bench`: OTA rollback verified on hardware (T-20261215-03); upload, auth rejects verified on `2999bbe` (T-20261215-02). car bridge and `$STOP` re-assert during upload verified (T-20261215-04) | Y (2026-12-15, via FTDI, app at 0x10000) | `2999bbe` must not be used: rollback never fires (own restarts refunded). ESP_VERSION was not bumped for this fix |
| 1.1.0 | `2999bbe` | 2026-12-15 | `umbreon_zephyr-mono` (detached `2999bbe`), two-OTA table, label `1.1.0 (2999bbe) dev` | `bench`: boots from ota_0, AP up, page 200, WS hello and `#ESPVER` show version and heap (free ~46 KB, min 35.7 KB). after OTA_KEY set (T-20261215-02): OTA upload into ota_1 validated, bad/missing auth and reused nonce rejected; rollback and car bridge not yet tested | Y (2026-12-15, via FTDI `/dev/ttyUSB1`, full flash + one-time NVS erase 0x9000/0x4000) | first boot looped on `Init NVS error=4365` until the NVS region was erased (old 0x6000 NVS truncated by the new table); backup `umbreon_zephyr-mono/data/bench/2026-12-15-esp-ota-flash/esp_backup_1.0.0.bin` (not in git) |
| 1.0.0 | `981fdfb` | 2026-12-14 | `umbreon_zephyr-mono` worktree (has `wifi_config.h`), label `1.0.0 (981fdfb) dev` | `bench`: WS hello and `#ESPVER` show the label, web header badge present, AP up after a second reset (the esptool hard reset after write_flash did not bring the AP up) | Y (2026-12-14, via FTDI `/dev/ttyUSB1`) | car bridge verified 2026-12-14 19:20 (T-20261214-03): `$GET` over WS returns full `$CFG`; telemetry streams. The earlier lack of reply was the FTDI attached to the ESP UART |
| pre-1.0.0 (no version yet) | `dcad330` | 2026-12-14 | `dcad330`, label "pre-1.0.0" | `bench`: AP and new web page verified | Y (2026-12-14, via FTDI) | car bridge (UART link to the car) not yet verified |

## Local git tags

Annotated, local only, never pushed. A tag marks a version that was flashed and tested, on the commit whose build was flashed.

| Tag | Commit | Message |
|---|---|---|
| `fw/2.0.15` | `cf78544` | bench, superseded; T-20261211-01..03 |
| `fw/2.0.18` | `89babd5` | soak, superseded (idle watchdog resets); T-20261211-10..12 |
| `fw/2.0.19` | `e1b8c36` | soak+floor, STABLE (owner 2026-12-13); T-20261211-15..19, T-20261212-01 |

Not tagged, mapping unverified: 2.0.16 (bench runs used a dirty build before `f031fc8`), 2.0.17 (ambiguous in T-20261211-08, -09), 2.0.14 (owner estimate, no version string), 2.0.20 and 2.0.28 to 2.0.48 (never flashed); 2.0.27 is flashed but its tag is not made.

## Rules

1. A version gets a row when it is built for flashing (that is, when the hook bumps `FW_VERSION` on a code commit that will be flashed or merged).
2. Every flash and every test adds evidence: update the row (status, tests, problems, flashed) and add a row to [[testing/Test log]] ([[templates/Test entry]] has an FW status field).
3. `stable` is set only by the owner, in a journal step. Record who and when, then create or move the tag note here. The previous stable version stays as a fallback and keeps its tag.
4. Tags: `fw/<version>` is created only for flashed and tested versions, after the mapping is verified from a `FWV=` line.
5. Never raise a status from host-only evidence beyond `host-tested`. Dirty or dev builds do not raise the status of the base version above what its own commit was verified at.
6. Read the version on the car: `$GET` reply contains `FWV=<version> (<hash>)`; the OLED boot splash and menu show the build label (version and hash). A `DEV` or `nogit` label means the build had no git metadata and cannot be mapped.

## Build channel in the firmware (proposal implemented in 2.0.26/2.0.27, UMB-65)

- Status 2026-12-15: implemented. `make build-stable` / `make check-stable` (`tools/check_stable.sh`) gate the `stable` channel; the label is `FWV=<ver> (<hash>) <dev|stable>[+dirty]` in `$GET`, `$BOOT` and on the OLED; `$CFG` carries no separate `CH`/`DIRTY` keys (`docs/wifi-protocol.md`). The rest of this section is the original proposal.
- Already there: `FW_VERSION`, `FW_GIT_HASH` and `FW_BUILD_LABEL` in `$GET` and on the OLED.
- Add a build channel: a Kconfig/CMake option `APP_FW_CHANNEL` with values `dev` (default) and `stable`, passed by the build only when the working tree is clean and `HEAD` is exactly a `fw/<version>` tag that the owner marked stable (a make target such as `make build-stable` that checks `git describe --exact-match --tags` and a clean tree).
- Show it: `FWV=2.0.19 (e1b8c36) CH=stable` in `$GET`/`$CFG`, and a suffix on the OLED label (`2.0.19 s` or `2.0.20 dev`). Also add a `dirty` flag from `git status` so a modified tree is visible on the car.
- Keep the test status out of the binary (it changes after the build). The registry stays here; the firmware only says "built from a stable tag". The race build can refuse to arm with a `dev` channel only if the owner wants that rule (a separate decision).
- Log `CH=` in the boot line so soak captures prove which channel ran.

Related: [[Home]], [[testing/Test log]], [[robot/Physical tests]], [[testing/i2c1 stall rate]], [[templates/Test entry]]
