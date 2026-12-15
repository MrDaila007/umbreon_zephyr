# Umbreon Zephyr — Autonomous Roborace Firmware

Firmware for the Umbreon autonomous racing robot running on Zephyr RTOS.
Targets Zephyr v4.4 (recommended) for RP2350 (Raspberry Pi Pico 2 and Pico 2W).

## Operator warnings (read before touching the car)

- **Never leave the FTDI (USB-UART) attached to the ESP8266 when you test the car link.** It is wired to the same UART lines as the car: the car gets no replies and `$GET` over WiFi gets no reply. Attach it only to flash or recover the ESP, then unplug it (T-20261214-02, -03 in [docs/testing/Test log.md](docs/testing/Test%20log.md)).
- **ESP flash backups contain the WiFi password and the OTA key.** A dump made with `esptool read_flash` must never be committed or shared (it is not covered by any secret scan). The same goes for `esp8266/include/wifi_config.h` and any ESP image built from it.
- **The race build has no UART0 console.** `make build` / `make build-race` print nothing on GP16/GP17 and read no `$` command there (`race.conf`). Use `make build-bench` for logs, UART0 commands, `$FI`, `$ESPFLASH` and `$ESPRST`. Over WiFi the car works the same in every build.
- A bench build only echoes protocol replies to UART0 if `CONFIG_APP_WIFI_DEBUG_UART_MIRROR=y` (default off).
- The car PC link can fail for non-car reasons: the PC's USB WiFi adapter (RTL8822BU) hung and needed a replug, and the PC auto-switches to another WiFi while the ESP reboots (T-20261214-03, T-20261215-01, -02). Check these before debugging firmware.

## Hardware

| Component | Interface | Pins |
|-----------|-----------|------|
| 6x VL53L0X ToF | I2C1 100kHz | SDA=GP2, SCL=GP3, XSHUT=GP6-9,14,15 |
| MPU-6050 IMU | I2C0 400kHz | SDA=GP0, SCL=GP1 |
| ESP8266 WiFi | UART1 115200 | TX=GP4, RX=GP5 |
| Debug console / commands (bench builds only; none in the race build) | UART0 115200 | TX=GP16, RX=GP17 |
| ESP8266 `RST` / `D3` (optional backup flash path, not soldered yet) | GPIO open-drain | GP20 -> `RST`, GP21 -> `D3` |
| Servo (steering) | PWM slice 5A | GP10 |
| ESC (motor) | PWM slice 5B | GP11 |
| Tachometer | GPIO IRQ RISING | GP13 |
| Piezo buzzer | GPIO square wave | GP18 |
| Battery | ADC ch0 | GP26 (18k/10k divider) |
| OLED SSD1306 128x64 | I2C0 400kHz | SDA=GP0, SCL=GP1, addr=0x3C |
| Menu encoder | GPIO active low | CLK=GP22, DT=GP12, button=GP19 |

### Sensor Layout

```text
             REAR

      [0 HR]           [5 HL]
      Hard-Right       Hard-Left

          [1 FR]   [4 FL]
          Front-R  Front-L

          [2 R]    [3 L]
          Right    Left

            FRONT
```

## Getting Started (from scratch)

### One-command setup

The `setup_zephyr.sh` script installs everything needed on a fresh Linux machine:

```bash
git clone <repo-url> && cd umbreon_zephyr
./setup_zephyr.sh
```

This will:
1. Install system packages (cmake, ninja, dtc, ccache, etc.)
2. Download and install [Zephyr SDK 1.0](https://github.com/zephyrproject-rtos/sdk-ng) with ARM toolchain
3. Initialize Zephyr v4.4 workspace at `~/zephyrproject-v4.4`
4. Create Python venv and install all dependencies
5. Clone u8g2 C sources into `modules/u8g2`

Run `./setup_zephyr.sh --help` for all options.

### Manual setup (step by step)

<details>
<summary>Click to expand</summary>

#### 1. System packages (Ubuntu/Debian)

```bash
sudo apt-get update
sudo apt-get install -y git cmake ninja-build python3 python3-pip \
    python3-venv wget device-tree-compiler ccache dfu-util
```

#### 2. Zephyr SDK

```bash
wget https://github.com/zephyrproject-rtos/sdk-ng/releases/download/v1.0.0/zephyr-sdk-1.0.0_linux-x86_64_minimal.tar.xz
tar xf zephyr-sdk-1.0.0_linux-x86_64_minimal.tar.xz -C ~/
cd ~/zephyr-sdk-1.0.0
./setup.sh -t arm-zephyr-eabi -c
```

#### 3. Zephyr workspace

```bash
pip3 install --user west
west init -m https://github.com/zephyrproject-rtos/zephyr --mr v4.4.0 ~/zephyrproject-v4.4
cd ~/zephyrproject-v4.4
west update --narrow -o=--depth=1
```

#### 4. u8g2 sources

```bash
git init modules/u8g2
git -C modules/u8g2 remote add origin https://github.com/olikraus/u8g2.git
git -C modules/u8g2 fetch --depth 1 origin cbceaa1cab22ad63e41c2df684e173cd5433766e
git -C modules/u8g2 checkout --detach FETCH_HEAD
```

#### 5. Python venv

```bash
python3 -m venv ~/zephyrproject-v4.4/.venv
source ~/zephyrproject-v4.4/.venv/bin/activate
pip install west
pip install -r ~/zephyrproject-v4.4/zephyr/scripts/requirements.txt
```

</details>

<details>
<summary>Legacy: Zephyr v4.1 (requires RP2350 flash patches)</summary>

The RP2350 flash driver is broken in v4.1. The setup script handles this automatically:

```bash
./setup_zephyr.sh --version v4.1.0 ~/zephyrproject-v4.1
```

Or apply patches manually to an existing v4.1 workspace:

```bash
./setup_zephyr.sh --patch-only ~/zephyrproject-v4.1
```

</details>

### Build

```bash
make build                  # Pico 2 race build → ./build (same as build-race; no UART0 console)
make build-pico2w           # Pico 2W race build → ./build-pico2w
make build-bench            # bench build: UART0 console, logs, $ commands, $ESPFLASH → ./build-bench
make build-bench-pico2w     # same for Pico 2W
make build-usb              # USB CDC-ACM console instead (Pico 2)
make build-usb-pico2w       # USB CDC-ACM console (Pico 2W)
make build-hil              # no sensors (HIL)
```

`make build-bench` is the build to flash for any work that needs UART0
(Debug Probe or USB-TTL). Flash a non-default build directory with
`make flash-probe BUILD_DIR=build-bench`.

#### Stable channel

Every build carries a channel: `dev` (default) or `stable`, shown as
`2.0.25 (d6f1af8) dev`, `2.0.19 (e1b8c36) stable` or `... dev+dirty` in the
boot line, `$BOOT`, `$GET` (`FWV`) and the OLED Info screen.

```bash
make build-stable           # Pico 2 race build, channel stable -> ./build
make build-stable-pico2w    # Pico 2W variant -> ./build-pico2w
make check-stable           # only run the gate
```

`build-stable` fails unless the working tree is clean and HEAD is exactly the
commit of an annotated tag `fw/<FW_VERSION>` whose message contains `STABLE`
(`tools/check_stable.sh`). Mark a verified commit with:

```bash
git tag -a fw/<ver> <commit> -m "FW <ver>: STABLE <notes>"
git tag -l fw/<ver> -n1
```

Pico 2W uses the same car pins and the ESP8266 on UART1. GP23, GP24, GP25 and GP29 stay with the onboard CYW43439, and that radio is left disabled. The Pico 2W user LED does not blink. Flash the 2W image with `make flash-pico2w`.

Or manually:

```bash
cd ~/zephyrproject-v4.4 && source .venv/bin/activate
west build -b rpi_pico2/rp2350a/m33 -d /path/to/umbreon_zephyr/build --pristine always /path/to/umbreon_zephyr
west build -b rpi_pico2/rp2350a/m33/w -d /path/to/umbreon_zephyr/build-pico2w --pristine always /path/to/umbreon_zephyr
```

### Flash

1. Hold **BOOTSEL** button on Pico 2
2. Connect USB cable (Pico appears as mass storage `RP2350`)
3. Run:

```bash
make flash
```

Or manually: `cp build/zephyr/zephyr.uf2 /media/$USER/RP2350/`

### ESP8266 bridge: first flash, OTA and backup path

The bridge firmware lives in `esp8266/` (build and details: [esp8266/README.md](esp8266/README.md), [esp8266/docs/ota.md](esp8266/docs/ota.md)). Three ways to update it, in order of preference ([ADR-006](docs/decisions/ADR-006%20ESP%20firmware%20update%20paths.md)):

1. **WiFi OTA** (normal). Join the `Umbreon` AP, then:

   ```bash
   cd esp8266 && make IDF_PATH=<esp8266-rtos-sdk>     # build build/umbreon_esp_web.bin
   UMBREON_OTA_KEY=<key> make ota                     # or: make ota OTA_KEY_FILE=<key file>
   ```

   The key is `OTA_KEY` in the git-ignored `esp8266/include/wifi_config.h` (set it to a long random value; without it OTA answers 403). Keep the same value in a key file readable only by you (the tool warns on group/world-readable files) or in `UMBREON_OTA_KEY`. Never print, commit or share the key. Watch the update and the rollback state by sending `#OTASTATE` over WebSocket (`ws://192.168.4.1:81/`): the reply shows `slot`, `state` (1 pending, 0 valid) and `attempts`. A new image that does not validate within 3 boots is rolled back by the bridge.
2. **Flash through the car's RP2350** (backup, optional): `make esp-flash-rp` with a bench build on the car. Needs two wires (GP20 -> `RST`, GP21 -> `D3`) that are **not soldered yet**; **never run on hardware**. See [docs/esp-flash-via-rp.md](docs/esp-flash-via-rp.md).
3. **FTDI on the ESP** (recovery and the first flash). Unplug it afterwards (see the warnings above).

**First flash of the two-OTA layout** (once per ESP, done with the FTDI): back up the flash first (the backup holds secrets, see above), run a full `make flash PORT=<ftdi port>` in `esp8266/` (bootloader, partition table, otadata, app), then erase the NVS region once:

```bash
esptool.py -p <ftdi port> erase_region 0x9000 0x4000
```

Without the erase the ESP boot-loops on `Init NVS error=4365` because the new table shrinks NVS (verified on hardware, T-20261215-01). Saved WiFi override settings are lost by the erase. If a local `esp8266/sdkconfig` exists from the old single-app build, move it to the Trash so `sdkconfig.defaults` applies.

### HIL bring-up (bare controller, no sensors)

Use this profile when the board is connected only to debugger/console wires.

#### Wiring

- ST-Link V2 `SWDIO` -> Pico 2 `SWDIO`
- ST-Link V2 `SWCLK` -> Pico 2 `SWCLK`
- ST-Link V2 `GND` -> Pico 2 `GND`
- Optional USB-TTL for UART0 logs:
  - USB-TTL `RX` -> Pico 2 `GP16` (UART0 TX)
  - USB-TTL `TX` -> Pico 2 `GP17` (UART0 RX)
  - USB-TTL `GND` -> Pico 2 `GND`

#### Build/flash/monitor

```bash
make build-hil                 # disables IMU + VL53 nodes
make flash-stlink              # via OpenOCD + ST-Link
make monitor-uart0             # default /dev/ttyUSB0 @115200
```

If your serial adapter uses a different port:

```bash
make monitor-uart0 UART0_PORT=/dev/ttyUSB1
```

If OpenOCD target/interface paths differ on your host:

```bash
make flash-stlink OPENOCD_IFACE=interface/stlink.cfg OPENOCD_TARGET=target/rp2350.cfg
```

### HIL transport without WiFi

For HIL where RP2350 has no WiFi module:

- `sim` is the data source / behavior model
- `dashboard` is only visualization + command UI
- `tools/hil_bridge.py` provides a unified TCP endpoint for dashboard

Modes:

- `real`: dashboard -> TCP -> bridge -> UART (`RP2350`)
- `sim`: dashboard -> TCP -> bridge -> `sim.py --bridge`
- `dual`: both endpoints in one process:
  - real endpoint (default `127.0.0.1:8023`)
  - sim endpoint  (default `127.0.0.1:8123`)

Quick start:

```bash
make hil-deps
make hil-real   HIL_SERIAL_PORT=/dev/ttyUSB0
make hil-sim
make hil-dual   HIL_SERIAL_PORT=/dev/ttyUSB0
```

Dashboard endpoint selection:

- connect dashboard to `127.0.0.1:8023` for real stream
- connect dashboard to `127.0.0.1:8123` for sim stream (or use second dashboard instance)

### HIL health tests on real hardware

`tools/hil_runner.py` drives the firmware command UART and fails with non-zero
exit if it sees reboot/fault markers, timestamp rollback, too many telemetry
gaps, low battery, or impossible tachometer speed spikes.

Safe smoke test (no motor):

```bash
make hil-smoke PROBE_UART=/dev/ttyACM0
```

Five-minute RUN endurance test:

```bash
make hil-endurance PROBE_UART=/dev/ttyACM0 HIL_DURATION=300
```

Bench motor test (wheels must be lifted):

```bash
make hil-motor PROBE_UART=/dev/ttyACM0
```

Logs are written to `/tmp` by default:

- `/tmp/umbreon_hil_smoke.log`, `/tmp/umbreon_hil_smoke.json`
- `/tmp/umbreon_hil_endurance.log`, `/tmp/umbreon_hil_endurance.json`
- `/tmp/umbreon_hil_motor.log`, `/tmp/umbreon_hil_motor.json`

Useful overrides:

```bash
make hil-endurance HIL_LOG_DIR=./hil-logs HIL_TGF=500 HIL_DURATION=600
```

### Monitor serial console

```bash
make monitor                # picocom on /dev/ttyACM0 @ 115200
```

### Run tests

```bash
make test                   # all tests (host + ztest)
make test-host              # host unit tests only (no hardware)
make test-ztest             # Zephyr ztest on native_sim
```

### Check display UI

On boot, the OLED shows a splash screen (team logo, firmware version, status) for
2.5 seconds (`CONFIG_APP_BOOTSCREEN`, `CONFIG_APP_BOOTSCREEN_DURATION_MS`), then the
dashboard. Disable with `CONFIG_APP_BOOTSCREEN=n` in `prj.conf`.

Firmware version shown on the boot splash and Info screen comes from
`src/version.h`. The built firmware appends the current Git commit, for example
`2.0.1 (e4c0dab)`, so the car's menu shows exactly which commit is running.
An asterisk after the hash, for example `2.0.1 (e4c0dab*)`, means the firmware
was built from a dirty worktree.

Install the repository hook once to bump the patch version automatically before
each commit:

```bash
make install-hooks
```

Manual version controls are still available:

```bash
make version-patch            # 2.0.0 -> 2.0.1
make version-minor            # 2.0.1 -> 2.1.0
make version-major            # 2.1.0 -> 3.0.0
make version-bump VERSION=2.2.0
make version-show
```

Renders the 128×64 dashboard at 4× scale using the project's own BDF fonts
and checks every pixel for zone overlaps. The source-screen pass also compiles
the real `src/screens/*.c` files against a small host stub harness, then checks
the actual `screen_*_draw()` output for blank frames, out-of-bounds draw calls,
and overlaps.

Saves `tools/sim_dashboard.png` for the legacy dashboard scenarios and
`tools/sim_screens.png` for the source-screen render grid.

```bash
make check-ui               # requires: pip install pillow
make check-ui-dashboard     # legacy dashboard scenarios only
make check-ui-screens       # real src/screens/*.c draw functions
```

Intentional overlaps (tick marks crossing the IMU baseline) are whitelisted and
shown in yellow. Real overlaps are red and block CI.

### Makefile targets reference

| Target | Description |
|--------|-------------|
| `make setup` | Run `setup_zephyr.sh` (full environment setup) |
| `make install-hooks` | Enable the pre-commit firmware version bump hook |
| `make build` / `make build-race` | Race build (no UART0 console), channel `dev` |
| `make build-bench` | Bench build (UART0 console, logs, `$` commands, `$ESPFLASH`, `$ESPRST`) |
| `make build-stable` | Race build, channel `stable` (clean tree at `fw/<ver>` STABLE tag only); `build-stable-pico2w` for Pico 2W, `check-stable` runs only the gate |
| `make build-pico2w`, `build-bench-pico2w`, `build-usb-pico2w`, `build-hil-pico2w` | Pico 2W variants |
| `make build-usb` | Build firmware (USB console) |
| `make build-hil` | Build for bare HIL (IMU/VL53 disabled) |
| `make version-patch` | Bump firmware patch version in `src/version.h` |
| `make version-minor` | Bump firmware minor version in `src/version.h` |
| `make version-major` | Bump firmware major version in `src/version.h` |
| `make version-bump VERSION=x.y.z` | Set an explicit firmware version |
| `make version-show` | Print the current firmware version |
| `make flash` | Copy UF2 to Pico 2 in BOOTSEL mode |
| `make flash-pico2w` | Copy UF2 of the Pico 2W build in BOOTSEL mode |
| `make flash-probe` | Flash ELF via CMSIS-DAP Debug Probe/OpenOCD (`BUILD_DIR=` selects the build) |
| `make flash-stlink` | Flash ELF via ST-Link/OpenOCD |
| `make monitor-probe` | Console on the Debug Probe UART (`PROBE_UART`, default `/dev/ttyACM0`) |
| `make monitor` | Serial console (picocom) |
| `make monitor-uart0` | UART0 logs via USB-TTL (default `/dev/ttyUSB0`) |
| `make test` | Run all tests |
| `make test-host` | Host unit tests (gcc, no Zephyr) |
| `make test-ztest` | Zephyr ztest (native_sim) |
| `make clean` | Remove build artifacts |
| `make esp-flash-rp` | Flash the ESP8266 through the RP2350 (backup path, two extra wires + bench build, never run on hardware): [docs/esp-flash-via-rp.md](docs/esp-flash-via-rp.md) |
| `make ota` (in `esp8266/`) | WiFi OTA upload of the ESP bridge image; key from `UMBREON_OTA_KEY` or `OTA_KEY_FILE=`: [esp8266/docs/ota.md](esp8266/docs/ota.md) |
| `make hil-deps` | Install Python deps for HIL bridge (`pyserial`) |
| `make hil-real` | Run bridge: dashboard <-> UART (RP2350) |
| `make hil-sim` | Run sim + bridge endpoint for dashboard |
| `make hil-dual` | Run real + sim endpoints in one bridge process |
| `make hil-smoke` | Safe real-hardware command/telemetry smoke test |
| `make hil-endurance` | RUN endurance test with reboot/fault detection |
| `make hil-motor` | Bench motor HIL test (requires lifted wheels) |
| `make check-ui` | Run both display UI checkers; saves `tools/sim_dashboard.png` and `tools/sim_screens.png` |

## Architecture

### Threads

| Thread | Priority | Stack | Period | Purpose |
|--------|----------|-------|--------|---------|
| control | 2 | 4096B | 40ms | Sensors, PID, steering, detection |
| display | 3 | 4096B | 120ms | SSD1306 screen rendering (dashboard, menu, settings, info, WiFi) |
| wifi_cmd | 5 | 2048B | event | UART command parsing, WiFi status polling |
| battery | 10 | 1024B | 50ms default | Battery ADC monitoring |
| main | — | 4096B | — | Init, then sleeps forever |
| Tachometer ISR | ISR | — | edge | Pulse counting |

### Source Files

| File | Purpose |
|------|---------|
| `main.c` | Subsystem initialization, reset-cause report |
| `failsafe.c/h` | Fatal-error handler (ESC/servo neutral, fault record, reboot), control-thread-only watchdog, reset cause |
| `blackbox.c/h` | Reset-surviving per-tick ring + fault record, `$BBOX` dump |
| `car.c/h` | PWM servo/ESC control, PID speed controller |
| `sensors.c/h` | 6x VL53L0X polling via Zephyr sensor API |
| `imu.c/h` | MPU-6050 gyro Z, calibration, heading integration |
| `tachometer.c/h` | GPIO ISR, speed calculation |
| `control.c/h` | Main control loop: wall-follow, stuck detection |
| `wifi_cmd.c/h` | UART1 command protocol (ESP8266 WiFi bridge), WiFi status state |
| `wifi_cipher.h` | Shared XOR+hex cipher for Pico↔ESP credential exchange |
| `settings.c/h` | NVS storage and live copy of the configurable parameters (`shared/settings_params.def`) |
| `battery.c/h` | ADC monitoring, low-voltage cutoff |
| `tests.c/h` | 8 diagnostic test routines |
| `track_learn.c/h` | Track profile recording and race replay |
| `display.c/h` | Display thread, screen state machine (dashboard / menu) |
| `display_hal.c/h` | u8g2 HAL — Zephyr I2C0 to SSD1306 |
| `screens/screen_boot.c` | Boot splash: logo (XBM), firmware version, status line |
| `assets/umbreon_logo.c` | Monochrome logo bitmap for boot screen |
| `screens/screen_dashboard.c` | Main dashboard: battery, sensor bars, IMU scale, WiFi strip |
| `screens/screen_info.c` | Info screen: firmware version, sensor status |
| `screens/screen_wifi.c` | WiFi status screen: mode, SSID, IP, RSSI, connection status |

## WiFi Protocol

All commands are ASCII over UART1 (ESP8266 bridge, GP4/GP5), prefixed with `$`, terminated with `\n`.

The internal Pico↔ESP bridge protocol (`#WIFISTATUS` polling, `$WIFICFG` credential
provisioning, XOR+hex cipher) is documented in
[docs/wifi-protocol.md](docs/wifi-protocol.md#internal-bridge-protocol-pico--esp).

### Control

| Command | Response | Description |
|---------|----------|-------------|
| `$PING` | `$PONG` | Connection check |
| `$START` | `$ACK` + `$STS:RUN` | Start autonomous driving (5s countdown) |
| `$STOP` | `$ACK` + `$STS:STOP` | Stop all motors |
| `$STATUS` | `$STS:RUN/STOP` | Current state |

### Settings

| Command | Description |
|---------|-------------|
| `$GET` | Retrieve all parameters (`$CFG:...`) |
| `$SET:KEY=VAL,...` | Set parameters (e.g. `$SET:MNP=60,XNP=120`) |
| `$SAVE` | Persist to NVS flash |
| `$LOAD` | Load from NVS |
| `$RST` | Reset to compile-time defaults |

### Manual Drive

| Command | Description |
|---------|-------------|
| `$DRVEN` | Enable manual drive mode |
| `$DRV:steer,speed` | Steering (-1000..+1000) and speed (m/s) |
| `$DRVOFF` | Disable manual drive, stop motors |
| `$SRV:angle` | Direct servo angle (0-180 degrees) |
| `$ESC:us` | Direct ESC pulse width (1000-2000 us) |

### Diagnostics

| Command | Description |
|---------|-------------|
| `$BAT` | Battery voltage |
| `$BEEP` / `$BEEP:freq,ms` | Piezo buzzer test on GP18 |
| `$TEST:name` | Run test (lidar, servo, taho, esc, speed, autotune, **pidtune**, reactive, cal) |
| `$DIAG` | Overall system diagnostics |
| `$SNS` | Raw sensor readings |
| `$IMU` | IMU state (yaw rate, heading) |
| `$PID` | PID parameters and current speed |
| `$SYS` | System info (uptime, settings) |
| `$LOG:ON/OFF` | Toggle debug log forwarding (`$L:...` prefix) |
| `$HELP` | List all available commands |
| `$WIFICFG:ACK` / `$WIFICFG:NAK` | ESP acknowledges credential update (internal) |

### Track Learning

| Command | Description |
|---------|-------------|
| `$TRK:START` | Start recording track profile |
| `$TRK:STOP` | Stop recording |
| `$TRK:RACE` | Race mode using recorded profile |
| `$TRK:STATUS` | Recording status |
| `$TRK:CLEAR` | Clear recorded track |

### Telemetry

CSV stream at ~25 Hz:
```
#ms,s0,s1,s2,s3,s4,s5,steer,speed,target,yaw,heading
```

## Configuration Parameters ($GET/$SET)

Every settable key (range, default, unit, OLED label, web tooltip) is defined
once in **`shared/settings_params.def`**. The car firmware expands it for
validation, defaults, the `$CFG` reply and the OLED menu;
`python3 tools/gen_settings.py` regenerates the ESP8266 web UI table and the
key table in **[docs/wifi-protocol.md](docs/wifi-protocol.md#configuration-parameters)**,
which is the reference list. Host tests fail if the generated copies are stale.

## TODO

See [docs/TODO.md](docs/TODO.md) for the full backlog.
