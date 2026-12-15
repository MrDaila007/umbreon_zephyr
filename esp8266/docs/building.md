# Building

## Prerequisites

### ESP8266 RTOS SDK

Clone and set up the SDK:

```bash
git clone --recursive https://github.com/espressif/ESP8266_RTOS_SDK.git ~/ESP8266_RTOS_SDK
cd ~/ESP8266_RTOS_SDK
pip install -r requirements.txt
export IDF_PATH=~/ESP8266_RTOS_SDK
```

### Xtensa Toolchain

The SDK install script handles this:

```bash
cd ~/ESP8266_RTOS_SDK
./install.sh
source export.sh
```

On Ubuntu 24.04+, if `./install.sh` fails with **`/usr/bin/env: 'python': No such file or directory`**, install a `python` shim: **`sudo apt install python-is-python3`**, or run `./install.sh` with an activated Python venv (venv’s `bin/python` satisfies scripts that call `python`).

If **`git describe --tags` / exit 128 / "No names found"** after a **shallow** clone (`--depth 1`), run **`git fetch --unshallow`** and **`git fetch --tags`**, then `./install.sh` again — or clone the SDK **without** `--depth 1`.

If **`pip install --user virtualenv` / "Can not perform a '--user' install"** while a **venv is active**: run **`pip install virtualenv`** inside that venv before `./install.sh`, or **`deactivate`** and install **`python3-virtualenv`** (`apt`) for system Python, then run `./install.sh` without the SDK venv activated.

The toolchain is installed at `~/.espressif/tools/xtensa-lx106-elf/`.

## WiFi Configuration

Before building, create your WiFi config file:

```bash
cp include/wifi_config_example.h include/wifi_config.h
```

Edit `include/wifi_config.h` with your credentials:

```c
#define CFG_WIFI_MODE   CFG_MODE_STA

#define STA1_SSID       "YourNetwork"
#define STA1_PASS       "YourPassword"

#define STA2_SSID       "BackupNetwork"
#define STA2_PASS       "BackupPassword"

#define AP_SSID         "UmbreonCar"
#define AP_PASS         "your_ap_password"  // min 8 chars for WPA2
```

> **Note**: `wifi_config.h` is git-ignored. Never commit credentials.

`wifi_config.h` also holds the OTA key (`#define OTA_KEY "..."`). Without a
real value OTA answers `403` (see [ota.md](ota.md#threat-model)). Set it to a
long random value, keep the same value in a key file readable only by you or
in `UMBREON_OTA_KEY`, and do not read, paste or share either file.

## Build Commands

All commands use the `Makefile` wrapper around `idf.py`:

| Command | Action |
|---------|--------|
| `make all` | Build firmware |
| `make flash` | Flash to `/dev/ttyUSB0` |
| `make monitor` | Serial monitor @ 74880 baud |
| `make menuconfig` | Interactive SDK configuration |
| `make clean` | Full clean (removes build/) |
| `make test` | Run host-side unit tests |

### Build

```bash
make all
```

Output binary is in `build/umbreon_esp_web.bin`.

### Flash

Connect the Wemos D1 Mini via USB and run:

```bash
make flash
```

Default serial port is `/dev/ttyUSB0`. To use a different port:

```bash
idf.py -p /dev/ttyACM0 flash
```

### Switching to the two-OTA partition table / WiFi updates

The first flash with the two-OTA table must be a full serial flash (`make flash`
writes bootloader, partition table, otadata and app), followed once by
`esptool.py erase_region 0x9000 0x4000`: the old NVS no longer fits and the
SDK boot-loops on it (see [ota.md](ota.md)). If a local `sdkconfig`
exists from the older single-app build, move it to the Trash so
`sdkconfig.defaults` is applied again. Later updates: `make ota`. Details in
[ota.md](ota.md).

### Update over WiFi (after the first flash)

Join the `Umbreon` AP, then:

```bash
cd esp8266
UMBREON_OTA_KEY=<key> make ota           # or: make ota OTA_KEY_FILE=<path to key file>
# optional: OTA_HOST=192.168.4.1 OTA_IMAGE=build/umbreon_esp_web.bin
```

Watch the update and the rollback state over WebSocket with `#OTASTATE`
(see [ota.md](ota.md#watching-the-update-otastate)). Do not leave the FTDI
(USB-UART) attached to the ESP when you want to test the car link: it drives
the same UART0 lines and the car gets no replies.

### Monitor

```bash
make monitor
```

Exit with `Ctrl+]`.

### Combined Flash + Monitor

```bash
idf.py flash monitor
```

## Bridge version (UMB-68)

`ESP_VERSION` (`include/bridge_version.h`) is bumped by the repository
pre-commit hook (`.githooks/pre-commit`, enable with
`git config core.hooksPath .githooks`) when a commit stages changes in
`esp8266/main/`, `esp8266/include/` (except `wifi_config*`),
`esp8266/CMakeLists.txt` or `esp8266/sdkconfig.defaults`. Docs and test-only
commits do not bump it. `BUMP_ESP_VERSION=0 git commit ...` skips only the
ESP bump; `BUMP_FW_VERSION=0` skips both the car and the ESP bump.

The git hash, dirty flag (`git status --porcelain` on `esp8266/`) and channel
are generated at CMake configure time into `build/generated/bridge_version_git.h`
(template `include/bridge_version_git.h.in`); the configure step prints
`ESP bridge version: <hash> <channel>`. The channel is `dev` by default; pass
`-DESP_CHANNEL=stable` only for a clean tree (the configure step refuses
otherwise). The hash is read when CMake runs, so re-run `idf.py reconfigure`
after committing to refresh it.

Every ESP image that gets flashed needs a row in
`docs/testing/Firmware versions.md` (section "ESP8266 bridge").

## SDK Configuration

Key settings in `sdkconfig.defaults`:

| Setting | Value | Reason |
|---------|-------|--------|
| CPU frequency | 160 MHz | Maximum for ESP8266 |
| lwIP max sockets | 10 | 2 listeners + 4 WS + HTTP client + headroom |
| mbedTLS SHA-1 | Enabled | Required for WebSocket handshake |
| Log level | ERROR | UART0 is the car link; logs must not reach the car |
| Flash size | 2 MB | Wemos D1 Mini default |
| Flash mode | DIO | Compatible with most boards |
| Partition table | Two OTA slots | WiFi update (`make ota`), see [ota.md](ota.md); needs a one-time NVS erase on the first flash |
| UART console | UART0 (GPIO1/3) | `ESP_LOG` output |

To customize:

```bash
make menuconfig
```

## Build System Internals

The project uses the ESP-IDF CMake build system:

- **Top-level** `CMakeLists.txt`: Includes IDF project macro
- **main/** `CMakeLists.txt`: Registers the application component
  - Sources: 8 `.c` files + 1 `.cpp` file
  - Requires: `freertos`, `lwip`, `mbedtls`, `esp8266`, `nvs_flash`, `log`, `tcpip_adapter`, `pthread`
  - Include dirs: `main/` and `include/`

## Troubleshooting

### "wifi_config.h not found"

Copy the example: `cp include/wifi_config_example.h include/wifi_config.h`

### Flash fails with permission error

Add your user to the dialout group:

```bash
sudo usermod -aG dialout $USER
# Log out and back in
```

### Build fails with IDF_PATH

Make sure the SDK environment is sourced:

```bash
export IDF_PATH=~/ESP8266_RTOS_SDK
source $IDF_PATH/export.sh
```

## CI

Workflow [`.github/workflows/esp8266.yml`](../../.github/workflows/esp8266.yml) (корень репозитория) запускается на GitHub-hosted раннерах `ubuntu-24.04` (коммит `567999b`): job `test-host` выполняет `make test`, job `build` собирает прошивку с чистым ESP8266 RTOS SDK и загружает `firmware-bin`. Прежний self-hosted вариант ниже сохранён как справка для локального раннера.

На self-hosted машине должны быть установлены **ESP8266 RTOS SDK** и **Xtensa toolchain** по разделу [Prerequisites](#prerequisites) выше: каталог `~/ESP8266_RTOS_SDK`, `./install.sh` из SDK, чтобы `Makefile` находил `idf.py` и `~/.espressif/tools/xtensa-lx106-elf/...`. Job `test-host` (`make test`) нужен только `cmake` и компилятор хоста; job `build` вызывает `make all`.

Пошаговая настройка общего раннера (Proxmox, Zephyr + ESP8266, два репозитория): в соседнем проекте **umbreon_zephyr** файл `docs/self-hosted-ci.md`, раздел **§3.6 ESP8266 RTOS SDK** и подраздел **«Один раннер на Zephyr и ESP8266»**.

В CI перед `source export.sh` задайте **`export IDF_PATH="$HOME/ESP8266_RTOS_SDK"`** и не включайте **`set -u`** в том же шаге до `source`, иначе Bash может выдать `IDF_PATH: unbound variable` (см. `.github/workflows/esp8266.yml`).

Если **`export.sh`** падает после **`pkg_resources`** / **`check_python_dependencies`**, при этом **`pip list`** уже показывает **setuptools**, откатите версию: скрипты ESP8266 RTOS SDK ожидают старый **`import pkg_resources`**; **setuptools 82** в сочетании с Python 3.12 часто даёт ту же ошибку даже при установленном пакете. На раннере:

```bash
eval "$(python3 ~/ESP8266_RTOS_SDK/tools/idf_tools.py export)"
python3 -m pip install -U 'pip' 'setuptools>=69,<82'
source ~/ESP8266_RTOS_SDK/export.sh
```

В CI см. **Build firmware** в `.github/workflows/esp8266.yml`.
