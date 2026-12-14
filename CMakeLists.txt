cmake_minimum_required(VERSION 3.20.0)

set(RACE_BUILD ON CACHE BOOL "Race/track build: no UART0 console, logs, or bench debug thread")
if(RACE_BUILD)
  list(APPEND EXTRA_CONF_FILE ${CMAKE_CURRENT_SOURCE_DIR}/race.conf)
endif()

set(USB_CONSOLE OFF CACHE BOOL "Use USB CDC-ACM for debug console instead of UART0")
if(USB_CONSOLE)
  list(APPEND EXTRA_CONF_FILE ${CMAKE_CURRENT_SOURCE_DIR}/usb_console.conf)
  list(APPEND EXTRA_DTC_OVERLAY_FILE ${CMAKE_CURRENT_SOURCE_DIR}/boards/usb_console.overlay)
endif()

set(HIL_NO_SENSORS OFF CACHE BOOL "Disable IMU/VL53 nodes for bare-controller HIL")
if(HIL_NO_SENSORS)
  list(APPEND EXTRA_DTC_OVERLAY_FILE ${CMAKE_CURRENT_SOURCE_DIR}/boards/hil_no_sensors.overlay)
endif()

# Register out-of-tree modules
list(APPEND ZEPHYR_EXTRA_MODULES
  ${CMAKE_CURRENT_SOURCE_DIR}/modules/vl53l0x_enhanced
  ${CMAKE_CURRENT_SOURCE_DIR}/modules/u8g2_zephyr
)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})

project(umbreon_zephyr)

find_package(Git QUIET)
set(FW_GIT_HASH "unknown")
set(FW_COMMIT_SUBJECT "unknown")
set(FW_DIRTY 0)
if(NOT Git_FOUND)
  set(FW_DIRTY unknown)
endif()
if(Git_FOUND)
  execute_process(
    COMMAND ${GIT_EXECUTABLE} rev-parse --short=7 HEAD
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    OUTPUT_VARIABLE FW_GIT_HASH
    OUTPUT_STRIP_TRAILING_WHITESPACE
    ERROR_QUIET
  )
  execute_process(
    COMMAND ${GIT_EXECUTABLE} log -1 --pretty=%s
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    OUTPUT_VARIABLE FW_COMMIT_SUBJECT
    OUTPUT_STRIP_TRAILING_WHITESPACE
    ERROR_QUIET
  )
  # Dirty = any tracked change (staged or not) or untracked non-ignored file.
  execute_process(
    COMMAND ${GIT_EXECUTABLE} status --porcelain
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    OUTPUT_VARIABLE FW_GIT_STATUS
    RESULT_VARIABLE FW_GIT_STATUS_RC
    ERROR_QUIET
  )
  if(NOT FW_GIT_STATUS_RC EQUAL 0)
    set(FW_DIRTY unknown)
  elseif(NOT "${FW_GIT_STATUS}" STREQUAL "")
    set(FW_DIRTY 1)
  endif()
endif()

# Firmware channel: dev (default) or stable. `make build-stable` passes
# stable only after tools/check_stable.sh; refuse a dirty tree here too.
set(FW_CHANNEL "dev" CACHE STRING "Firmware channel: dev or stable")
if(NOT FW_CHANNEL STREQUAL "dev" AND NOT FW_CHANNEL STREQUAL "stable")
  message(FATAL_ERROR "FW_CHANNEL must be dev or stable (got '${FW_CHANNEL}')")
endif()
if(FW_CHANNEL STREQUAL "stable" AND NOT FW_DIRTY STREQUAL "0")
  message(FATAL_ERROR "FW_CHANNEL=stable requires a verified clean working tree (dirty=${FW_DIRTY})")
endif()
if(FW_CHANNEL STREQUAL "stable" AND (NOT FW_GIT_HASH MATCHES "^[0-9a-f]+$"))
  message(FATAL_ERROR "FW_CHANNEL=stable requires a known git commit")
endif()
set(FW_CHANNEL_LABEL "${FW_CHANNEL}")
if(FW_DIRTY STREQUAL "unknown")
  string(APPEND FW_CHANNEL_LABEL "+nogit")
elseif(FW_DIRTY)
  string(APPEND FW_CHANNEL_LABEL "+dirty")
endif()

if(RACE_BUILD)
  set(FW_BUILD_LABEL "RACE")
else()
  set(FW_BUILD_LABEL "BENCH")
endif()

string(REPLACE "\\" "\\\\" FW_COMMIT_SUBJECT "${FW_COMMIT_SUBJECT}")
string(REPLACE "\"" "\\\"" FW_COMMIT_SUBJECT "${FW_COMMIT_SUBJECT}")
configure_file(
  ${CMAKE_CURRENT_SOURCE_DIR}/src/version_git.h.in
  ${CMAKE_CURRENT_BINARY_DIR}/generated/version_git.h
  @ONLY
)

target_include_directories(app PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/src/assets
  ${CMAKE_CURRENT_BINARY_DIR}/generated
)

target_sources(app PRIVATE
    src/main.c
    src/car.c
    src/tachometer.c
    src/sensors.c
    src/i2c_bus_recover.c
    src/imu.c
    src/wifi_cmd.c
    src/esp_ctl.c
    src/esp_ctl_logic.c
    src/line_rx.c
    src/cmd_parse.c
    src/tx_ring.c
    src/debug_trace.c
    src/failsafe.c
    src/blackbox.c
    src/wifi_status.c
    src/control.c
    src/settings.c
    src/settings_validation.c
    src/battery.c
    src/buzzer.c
    src/tests.c
    src/test_guard.c
    src/async_cmd.c
    src/encoder.c
    src/display.c
    src/settings_menu.c
    src/display_hal.c
    src/assets/umbreon_logo.c
    src/screens/screen_boot.c
    src/screens/screen_dashboard.c
    src/screens/screen_menu.c
    src/screens/screen_settings.c
    src/screens/screen_edit.c
    src/screens/screen_tests.c
    src/screens/screen_actions.c
    src/screens/screen_confirm.c
    src/screens/screen_info.c
    src/screens/screen_wifi.c
    src/screens/screen_calibrating.c
    src/qrcodegen.c
)

# Bench-only $FI commands (race.conf: CONFIG_APP_FAULT_INJECTION=n).
target_sources_ifdef(CONFIG_APP_FAULT_INJECTION app PRIVATE src/fault_inject.c)

# Bench-only ESP8266 flash bridge ($ESPFLASH/$ESPRST over UART0). Never in race.
target_sources_ifdef(CONFIG_APP_ESP_FLASH_BRIDGE app PRIVATE src/esp_flash_bridge.c src/bridge_ring.c)
