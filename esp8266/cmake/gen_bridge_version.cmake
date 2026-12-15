# Writes build/generated/bridge_version_git.h on EVERY build (UMB-68), so the
# hash, dirty flag and channel never go stale after a commit or an edit.
# Run as: cmake -DTEMPLATE=.. -DOUT=.. -DREPO_DIR=.. -DESP_CHANNEL=dev|stable -P this (REPO_DIR = esp8266/)
# configure_file only rewrites OUT when the content changes, so an unchanged
# identity does not rebuild anything.
find_package(Git QUIET)
set(ESP_GIT_HASH "nogit")
set(ESP_DIRTY unknown)
if(GIT_FOUND)
  execute_process(
    COMMAND ${GIT_EXECUTABLE} rev-parse --short=7 HEAD
    WORKING_DIRECTORY ${REPO_DIR}
    OUTPUT_VARIABLE _esp_hash
    RESULT_VARIABLE _esp_hash_rc
    OUTPUT_STRIP_TRAILING_WHITESPACE
    ERROR_QUIET
  )
  # Dirty = tracked change or untracked non-ignored file under esp8266/ only
  # (car-only changes do not make the bridge image dirty).
  execute_process(
    COMMAND ${GIT_EXECUTABLE} status --porcelain -- .
    WORKING_DIRECTORY ${REPO_DIR}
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

configure_file(${TEMPLATE} ${OUT} @ONLY)
message(STATUS "ESP bridge version: ${ESP_GIT_HASH} ${ESP_CHANNEL_LABEL}")
