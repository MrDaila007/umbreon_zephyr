#pragma once

/* ESP8266 bridge firmware version (UMB-68). Mirrors the car's src/version.h:
 * ESP_VERSION is bumped by the pre-commit hook (.githooks/pre-commit) when a
 * commit touches the bridge code; git hash, dirty flag and channel come from
 * build/generated/bridge_version_git.h written by main/CMakeLists.txt.
 * Host tests define the ESP_* macros themselves before including this file. */

#ifndef ESP_GIT_HASH
#if defined(__has_include)
#if __has_include("bridge_version_git.h")
#include "bridge_version_git.h"
#endif
#endif
#endif

#ifndef ESP_GIT_HASH
#define ESP_GIT_HASH "nogit"
#define ESP_CHANNEL "dev"
#define ESP_DIRTY "unknown"
#define ESP_CHANNEL_LABEL "dev+nogit"
#endif

#define ESP_VERSION "1.0.0"
/* "1.0.0 (abc1234)" and the full form "1.0.0 (abc1234) dev+dirty". */
#define ESP_VERSION_HASH ESP_VERSION " (" ESP_GIT_HASH ")"
#define ESP_VERSION_LABEL ESP_VERSION_HASH " " ESP_CHANNEL_LABEL
