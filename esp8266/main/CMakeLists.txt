# Build identity (UMB-68), same design as the car's root CMakeLists.txt:
# git short hash, dirty flag and channel are written to
# build/generated/bridge_version_git.h at configure time.
find_package(Git QUIET)
set(ESP_GIT_HASH "nogit")
set(ESP_DIRTY unknown)
if(GIT_FOUND)
  execute_process(
    COMMAND ${GIT_EXECUTABLE} rev-parse --short=7 HEAD
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    OUTPUT_VARIABLE _esp_hash
    RESULT_VARIABLE _esp_hash_rc
    OUTPUT_STRIP_TRAILING_WHITESPACE
    ERROR_QUIET
  )
  # Dirty = tracked change or untracked non-ignored file under esp8266/ only
  # (car-only changes do not make the bridge image dirty). wifi_config.h is
  # gitignored.
  execute_process(
    COMMAND ${GIT_EXECUTABLE} status --porcelain -- .
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/..
    OUTPUT_VARIABLE _esp_status
    RESULT_VARIABLE _esp_status_rc
    ERROR_QUIET
  )
  if(_esp_hash_rc EQUAL 0 AND _esp_hash MATCHES "^[0-9a-f]+$")
    set(ESP_GIT_HASH "${_esp_hash}")
  endif()
  if(_esp_status_rc EQUAL 0)
    if("${_esp_status}" STREQUAL "")
      set(ESP_DIRTY 0)
    else()
      set(ESP_DIRTY 1)
    endif()
  endif()
endif()

set(ESP_CHANNEL "dev" CACHE STRING "Bridge channel: dev or stable")
if(NOT ESP_CHANNEL STREQUAL "dev" AND NOT ESP_CHANNEL STREQUAL "stable")
  message(FATAL_ERROR "ESP_CHANNEL must be dev or stable (got '${ESP_CHANNEL}')")
endif()
if(ESP_CHANNEL STREQUAL "stable" AND NOT ESP_DIRTY STREQUAL "0")
  message(FATAL_ERROR "ESP_CHANNEL=stable requires a verified clean esp8266/ tree (dirty=${ESP_DIRTY})")
endif()
if(ESP_CHANNEL STREQUAL "stable" AND ESP_GIT_HASH STREQUAL "nogit")
  message(FATAL_ERROR "ESP_CHANNEL=stable requires a known git commit")
endif()
set(ESP_CHANNEL_LABEL "${ESP_CHANNEL}")
if(ESP_DIRTY STREQUAL "unknown")
  string(APPEND ESP_CHANNEL_LABEL "+nogit")
elseif(ESP_DIRTY)
  string(APPEND ESP_CHANNEL_LABEL "+dirty")
endif()

configure_file(
  ${CMAKE_CURRENT_SOURCE_DIR}/../include/bridge_version_git.h.in
  ${CMAKE_CURRENT_BINARY_DIR}/generated/bridge_version_git.h
  @ONLY
)

idf_component_register(
    SRCS
        "main.c"
        "wifi_manager.c"
        "uart_driver.c"
        "http_server.c"
        "ws_server.c"
        "ws_handshake.c"
        "bridge_cmd.c"
        "led_task.c"
        "web_ui.cpp"
    INCLUDE_DIRS
        "."
        "../include"
    REQUIRES
        freertos
        lwip
        mbedtls
        esp8266
        nvs_flash
        log
        tcpip_adapter
        pthread
)
target_include_directories(${COMPONENT_LIB} PRIVATE
    ${CMAKE_CURRENT_BINARY_DIR}/generated)
message(STATUS "ESP bridge version: ${ESP_GIT_HASH} ${ESP_CHANNEL_LABEL}")
