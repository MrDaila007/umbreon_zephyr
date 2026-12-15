# Build identity (UMB-68): hash, dirty flag and channel are regenerated on
# every build by cmake/gen_bridge_version.cmake (target bridge_version), so the
# label is never stale. Output: build/generated/bridge_version_git.h.
set(ESP_CHANNEL "dev" CACHE STRING "Bridge channel: dev or stable")
if(NOT ESP_CHANNEL STREQUAL "dev" AND NOT ESP_CHANNEL STREQUAL "stable")
  message(FATAL_ERROR "ESP_CHANNEL must be dev or stable (got '${ESP_CHANNEL}')")
endif()
if(NOT CMAKE_BUILD_EARLY_EXPANSION) # not in the requirements-scan script pass
set(ESP_VERSION_HEADER ${CMAKE_CURRENT_BINARY_DIR}/generated/bridge_version_git.h)
# Seed the header at configure time so IDF component scanning finds it.
execute_process(COMMAND ${CMAKE_COMMAND}
  -DTEMPLATE=${CMAKE_CURRENT_SOURCE_DIR}/../include/bridge_version_git.h.in
  -DOUT=${ESP_VERSION_HEADER} -DREPO_DIR=${CMAKE_CURRENT_SOURCE_DIR}/..
  -DESP_CHANNEL=${ESP_CHANNEL}
  -P ${CMAKE_CURRENT_SOURCE_DIR}/../cmake/gen_bridge_version.cmake
  RESULT_VARIABLE _esp_ver_rc)
if(NOT _esp_ver_rc EQUAL 0)
  message(FATAL_ERROR "bridge version generation failed")
endif()
add_custom_target(bridge_version ALL
  COMMAND ${CMAKE_COMMAND}
    -DTEMPLATE=${CMAKE_CURRENT_SOURCE_DIR}/../include/bridge_version_git.h.in
    -DOUT=${ESP_VERSION_HEADER} -DREPO_DIR=${CMAKE_CURRENT_SOURCE_DIR}/..
    -DESP_CHANNEL=${ESP_CHANNEL}
    -P ${CMAKE_CURRENT_SOURCE_DIR}/../cmake/gen_bridge_version.cmake
  BYPRODUCTS ${ESP_VERSION_HEADER}
  COMMENT "Generating bridge_version_git.h"
  VERBATIM)
endif()

idf_component_register(
    SRCS
        "main.c"
        "wifi_manager.c"
        "uart_driver.c"
        "http_server.c"
        "ws_server.c"
        "ws_handshake.c"
        "bridge_cmd.c"
        "status_format.c"
        "led_task.c"
        "ota_logic.c"
        "ota_key.c"
        "ota_boot.c"
        "ota_update.c"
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
        app_update
        spi_flash
)
if(NOT CMAKE_BUILD_EARLY_EXPANSION)
  target_include_directories(${COMPONENT_LIB} PRIVATE
      ${CMAKE_CURRENT_BINARY_DIR}/generated)
  add_dependencies(${COMPONENT_LIB} bridge_version)
endif()
