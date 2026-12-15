#pragma once

/* The configured OTA key (never log or send it). Use ota_key_usable() from
 * ota_logic.h to decide whether /ota may be enabled. */
const char *ota_key(void);
