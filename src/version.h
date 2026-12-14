#pragma once

#if __has_include(<version_git.h>)
#include <version_git.h>
#else
#define FW_GIT_HASH "nogit"
#define FW_COMMIT_SUBJECT "unknown"
#define FW_BUILD_LABEL "DEV"
#define FW_CHANNEL "dev"
#define FW_DIRTY "0"
#define FW_CHANNEL_LABEL "dev"
#endif

#define FW_VERSION "2.0.31"
/* "2.0.25 (d6f1af8)" and the full form "2.0.25 (d6f1af8) dev+dirty". */
#define FW_VERSION_HASH FW_VERSION " (" FW_GIT_HASH ")"
#define FW_VERSION_FULL FW_VERSION_HASH " " FW_CHANNEL_LABEL
