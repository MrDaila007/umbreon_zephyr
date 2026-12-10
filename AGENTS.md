# Repository Guidelines

## Project Structure & Module Organization

This repository contains ESP8266 RTOS firmware for the Roborace Umbreon WiFi bridge. Application code lives in `main/`, with module pairs such as `ws_server.c/.h`, `uart_driver.c/.h`, and `wifi_manager.c/.h`. Shared configuration and state headers are in `include/`. Host-side unit tests are in `test/`, with Unity vendored under `test/unity/` and ESP-IDF mocks under `test/mocks/`. Project documentation is in `docs/`; start with `docs/architecture.md`, `docs/building.md`, and `docs/testing.md` when changing behavior.

## Build, Test, and Development Commands

- `make all`: builds firmware through `python3 $(IDF_PATH)/tools/idf.py build`.
- `make flash PORT=/dev/ttyUSB0`: flashes the board; override `PORT` as needed.
- `make monitor PORT=/dev/ttyUSB0`: opens the ESP-IDF serial monitor.
- `make flash-monitor`: flashes and then monitors.
- `make menuconfig`: opens ESP-IDF configuration.
- `make size`: reports firmware size.
- `make clean`: runs `idf.py fullclean`.
- `make test`: configures, builds, and runs host-side Unity tests in `test/build`.
- `make test-clean`: removes generated test build output.

## Coding Style & Naming Conventions

The firmware is primarily C with one embedded web UI translation unit in `main/web_ui.cpp`. Follow the existing C style: 4-space indentation, braces on the same line for functions and control blocks, `snake_case` for functions and variables, `UPPER_CASE` for macros, and `g_` prefixes for shared globals declared in `shared_state.h`. Keep module APIs in headers and implementation details `static` where possible. Host tests compile with `-Wall -Wextra -Werror`, so avoid warnings rather than suppressing them.

## Testing Guidelines

Use Unity for host-side tests. Add new tests as `test/test_<feature>.c`, register them in `test/run_all_tests.c`, and update `test/CMakeLists.txt` if the new file or source-under-test is not already included. Prefer pure functions or `#ifdef UNIT_TEST` seams for logic that can run without ESP8266 hardware. Run `make test` before submitting code changes; run hardware checks with flash and monitor when touching UART, WiFi, HTTP, WebSocket, or LED task behavior.

## Commit & Pull Request Guidelines

Recent commits use Conventional Commit prefixes such as `feat:`, `fix:`, `refactor:`, and `chore:`. Keep commit subjects imperative and specific, for example `feat: add WebSocket frame timeout test`. Pull requests should describe the behavior change, list tests run, link relevant issues, and include screenshots or short recordings for web UI changes. Note any required hardware validation and the board/port used.

## Security & Configuration Tips

Do not commit real WiFi credentials. Create local credentials with `cp include/wifi_config_example.h include/wifi_config.h` and keep the generated file private. Avoid logging secrets over UART, WebSocket, or the browser console.
