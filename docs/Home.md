---
tags: [moc]
created: 2026-12-11
---

# Umbreon: autonomous RoboRace car on RP2350 + Zephyr

Vault home page. Open the `docs/` folder in Obsidian as the vault (not the repo root).

**Goal:** a reliable, safe autonomous race car: RP2350 (Pico 2) firmware on Zephyr v4.4, six VL53L0X ToF sensors, IMU, tachometer, OLED menu, and an ESP8266 WiFi bridge with a web UI.
**Branch:** `docs/update-2026-12-15` (docs update, based on `87ef82b` of `feature/zephyr-v4.4`, the current integration branch). `main` is untouched; nothing is pushed unless the owner asks.
**Task board:** Paseo Tasks, project `UMB`.

## Map

- Step journal: [[journal/2026-12-11|2026-12-11]] (Steps 1 to 23), [[journal/2026-12-15|2026-12-15]] (Steps 24 to 30: ESP version, WiFi OTA, flash via RP)
- Decisions:
  - [[decisions/ADR-001 Documentation and working process]]
  - [[decisions/ADR-002 Safety policy]]
  - [[decisions/ADR-003 Launch tuning defaults]]
  - [[decisions/ADR-004 Stuck ToF I2C bus recovery]]
  - [[decisions/ADR-005 ToF degraded operation]]
  - [[decisions/ADR-006 ESP firmware update paths]]
- Open questions: [[Open questions]]
- Design: earlier designs in `superpowers/specs/`: [[superpowers/specs/2026-04-29-u8g2-zephyr-oled-design|OLED (u8g2)]], [[superpowers/specs/2026-05-27-wifi-status-dashboard-design|WiFi status dashboard]], [[superpowers/specs/2026-06-03-imu-calibration-menu-design|IMU calibration menu]]. New designs go to `design/`: [[design/2026-12-12 Design — Virtual robot testing]] (draft), [[design/2026-12-12 Design — ToF degraded modes and per-sensor restart]] (draft-v3), [[design/2026-12-13 Design — Maneuver tests and calibration]] (draft).
- Plans: earlier plans in `superpowers/plans/`: [[superpowers/plans/2026-05-27-wifi-status-dashboard|WiFi status dashboard]], [[superpowers/plans/2026-06-03-imu-calibration-menu|IMU calibration menu]]. New plans go to `plans/`.
- Research: — (`research/`)

## Domain documents (car)

- Hardware and wiring: [[hardware]]
- Control algorithm, speed PID, launch: [[control-algorithm]]
- Tuning guide: [[tuning-guide]]
- WiFi / UART protocol, settings table: [[wifi-protocol]]
- Physical test results and simulation parameters: [[robot/Physical tests]]
- Raw bench and floor data: `data/bench/` (outside the vault, plain path; file list in `data/bench/README.md`)
- Bench fault tests: [[bench-fault-tests]]
- ESP8266 bridge: update paths [[decisions/ADR-006 ESP firmware update paths]], backup flash through the RP2350 [[esp-flash-via-rp]]; OTA, build and protocol docs are in the repo folder `esp8266/docs/` (outside the vault, plain paths; start with `esp8266/docs/ota.md`)
- Firmware versions (status, last stable, tags): [[testing/Firmware versions]]
- Test log (every test with FW, build, setup, data): [[testing/Test log]]; ToF I2C1 stall trend: [[testing/i2c1 stall rate]]
- Zephyr porting notes: [[porting-notes]]
- Self-hosted CI: [[self-hosted-ci]]
- Backlog notes: [[TODO]]

Repo-level references outside the vault (plain paths, not wikilinks): `README.md`, `AGENTS.md` (accelerator policy + repo operations), `pinout.md`, `specs/` (accelerator living specs), `shared/settings_params.def` (single source for settings limits and defaults).

## Rules

- Every work step is an entry in `journal/YYYY-MM-DD.md` (template: [[templates/Journal]]).
- Every hardware test is a row in [[testing/Test log]] (template: [[templates/Test entry]]).
- Every decision that changes what is built is its own ADR in `decisions/`.
- Analysis of external projects and papers goes to `research/`.
- Links only as `[[wikilinks]]`, so the Obsidian graph and graphify work.
- Hardware claims say where they were verified: host tests, bench (wheels up), floor, or track.
