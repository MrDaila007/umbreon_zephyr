#pragma once

#include <stdbool.h>
#include "esp_err.h"
#include "esp_partition.h"

/* Boot-time OTA bookkeeping (state machine in ota_logic.c). See docs/ota.md. */

/* Call first in app_main. Initialises NVS, loads the OTA record, counts the
 * boot of a pending image, and on too many failed boots switches the boot
 * partition back to the previous slot and reboots (does not return then). */
void ota_boot_init(void);

/* True when the running image is a freshly OTA-written one not yet validated. */
bool ota_boot_is_pending(void);

/* Record that `target` was just written and is to be booted: PENDING, 0 boots. */
esp_err_t ota_boot_set_pending(const esp_partition_t *target);

/* Start the self-validation task when the running image is pending (no-op
 * otherwise). Marks the image valid once WiFi is up and the HTTP server has
 * been listening for OTA_VALIDATE_SOAK_MS; reboots after OTA_VALIDATE_TIMEOUT_MS. */
void ota_validate_start(void);
