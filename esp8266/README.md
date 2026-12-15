# umbreon_esp_web

ESP8266 RTOS WiFi-to-Serial bridge for the Roborace autonomous car platform.

Bridges a Raspberry Pi Pico (UART) to network clients via HTTP and WebSocket, providing a real-time web dashboard for monitoring telemetry and controlling the car.

## Features

- **WiFi**: STA with dual-network priority fallback, automatic AP mode
- **HTTP server** (port 80): Serves embedded single-page web dashboard (~53 KB)
- **WebSocket server** (port 81): Up to 4 concurrent clients, RFC 6455 compliant
- **UART bridge**: Bidirectional line-based protocol at 115200 baud
- **Status LED**: 4-state blink pattern reflecting WiFi/client/data activity
- **Web UI**: Real-time sensor display, track map, manual drive, PID tuning, calibration, debug console

## Hardware

- **Board**: Wemos D1 Mini (ESP8266, 160 MHz)
- **UART0**: Connected to Pico (GP4/GP5) at 115200 baud, 8N1
- **GPIO2**: Status LED (active LOW)

## Quick Start

### Prerequisites

- [ESP8266 RTOS SDK](https://github.com/espressif/ESP8266_RTOS_SDK) (v3.x)
- Xtensa LX106 toolchain
- Python 3 + pip (for `idf.py`)

### Configure WiFi

```bash
cp include/wifi_config_example.h include/wifi_config.h
# Edit wifi_config.h with your SSID/password
```

### Build & Flash

```bash
make all        # Build firmware
make flash      # Flash to /dev/ttyUSB0
make monitor    # Serial monitor @ 74880 baud
```

### WiFi firmware update (OTA)

Two OTA slots (2 x 0xF0000). The first flash with this layout is a full serial
flash (`make flash`) plus a one-time `esptool.py erase_region 0x9000 0x4000`
(old NVS no longer fits, see docs/ota.md); after that `UMBREON_OTA_KEY=<key> make ota` uploads
`build/umbreon_esp_web.bin` to `http://192.168.4.1/ota`. Uploads need the
`OTA_KEY` from `include/wifi_config.h` (HMAC-SHA256 over a single-use nonce and the image digest);
without a configured key OTA is disabled. A new image must pass a self-check
within 3 boots or the bridge rolls back to the previous slot, but only if that
slot still matches its stored SHA-256 (otherwise it stays put). Anyone on the AP
can reach the endpoint, the key is what protects it; a key holder can still
flash an older image (no downgrade protection). Full procedure, threat model and recovery: [docs/ota.md](docs/ota.md).

- Key: `OTA_KEY` in the git-ignored `include/wifi_config.h`; the same value in `UMBREON_OTA_KEY` or `make ota OTA_KEY_FILE=<file>`. Never read, commit or share either.
- Watch the state: send `#OTASTATE` over WebSocket (port 81); the answer shows slot, pending/valid and boot attempts ([docs/ota.md](docs/ota.md#watching-the-update-otastate)).
- **ESP flash backups (`esptool.py read_flash`) contain the WiFi password and the OTA key: never commit or share them.**
- **Never leave the FTDI attached when testing the car link**: it shares the ESP UART0 with the car and the car stops answering. Attach it only to flash or recover.
- Recovery order: WiFi OTA, then the optional flash through the car's RP2350 (`make esp-flash-rp` in the car repo, [../docs/esp-flash-via-rp.md](../docs/esp-flash-via-rp.md)), then the FTDI.

### Run Tests

```bash
make test       # Host-side unit tests (no hardware needed)
```

### CI

GitHub Actions on GitHub-hosted `ubuntu-24.04` runners: [`.github/workflows/esp8266.yml`](../.github/workflows/esp8266.yml) (host tests and firmware build); see [docs/building.md](docs/building.md#ci).

## Project Structure

```
include/            Shared headers (config, state, LED logic)
main/               Application source (UART, WiFi, HTTP, WS, LED, Web UI)
test/               Host-side unit tests (Unity framework)
docs/               Documentation
  architecture.md   System architecture and task graph
  building.md       Build system and toolchain setup
  configuration.md  All configuration options
  protocols.md      Bridge behaviour: UART, HTTP, WebSocket (car commands: ../docs/wifi-protocol.md)
  web-ui.md         Web dashboard features
  testing.md        Test strategy and running tests
  hardware.md       Hardware connections and pinout
  api-reference.md  Module-by-module API reference
  archive/          Code audit report
```

## Architecture Overview

```
              UART0 (Pico)
                  |
            [ uart_task ]  (pri 10)
                  |
           g_line_queue_ws
                  |
            [ ws_server ]   [ http_server ]   [ led_task ]
              port 81          port 80          GPIO2
             4 clients        stateless         status LED
                  |
     g_cmd_queue + g_stop_pending ($STOP bypasses the queue)
                  |
            [ uart_task ] --> UART TX
```

## Documentation

Full documentation is in the [docs/](docs/) directory (OTA: [ota.md](docs/ota.md)). Start with [architecture.md](docs/architecture.md) for system design, or [building.md](docs/building.md) for setup instructions.

## License

Private project.
