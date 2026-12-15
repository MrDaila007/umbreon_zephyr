#pragma once

#include <stdbool.h>
#include <stddef.h>
#include "esp_err.h"
#include "esp_partition.h"
#include "ota_logic.h"

/* Boot-time OTA bookkeeping (state machine in ota_logic.c). See docs/ota.md. */

/* Call first in app_main. Initialises NVS, loads the OTA record, counts the
 * boot of a pending image, and on too many failed boots switches the boot
 * partition back to the previous slot and reboots (does not return then). */
void ota_boot_init(void);

/* False when the persisted OTA state is unreadable (NVS init failed, record of
 * the wrong size or with garbage fields). Fail closed: nothing is marked valid,
 * no rollback is attempted and uploads are refused (503) until the state is
 * repaired (see docs/ota.md). */
bool ota_boot_state_ok(void);

/* True when the running image is a freshly OTA-written one not yet validated. */
bool ota_boot_is_pending(void);

/* Record that `target` was just written (image_len bytes, SHA-256 image_sha)
 * and is to be booted: PENDING, 0 boots. When the image validates, this length
 * and digest become the last-known-good record (the only slot a rollback may
 * boot, and only while it still hashes to that digest). */
esp_err_t ota_boot_set_pending(const esp_partition_t *target, uint32_t image_len,
                               const uint8_t image_sha[32]);

/* Before an upload may touch flash: make sure the last-known-good record
 * describes the running (validated) image, hashing it when the record is
 * missing or stale (e.g. after a serial flash). Takes ~1-2 s the first time. */
esp_err_t ota_boot_ensure_lkg(void);

/* Make a slot unbootable (erase its first sector): used on every failed or
 * aborted upload so partial/unauthenticated bytes with a valid magic byte
 * stay out of reach. */
void ota_boot_invalidate_slot(const esp_partition_t *slot);

/* NULL normally. When a rollback was due but could not be done, a one-line
 * "# OTA: ..." text giving the actual cause: "previous slot not verified" (no
 * lkg record or its digest does not match) or "boot switch failed"
 * (esp_ota_set_boot_partition returned an error). The pending image keeps
 * running; app_main prints the line on the UART banner. */
const char *ota_boot_rollback_note(void);

/* Start the self-validation task when the running image is pending (no-op
 * otherwise). Marks the image valid once WiFi is up and the HTTP server has
 * been listening for OTA_VALIDATE_SOAK_MS; reboots after OTA_VALIDATE_TIMEOUT_MS. */
void ota_validate_start(void);

/* One-time measurement aid: announce (WS only, never the car UART) the minimum free stack ever
 * seen by `task` (NULL = the calling task), in bytes (this port counts stack in
 * bytes). Called after an upload and after validation to size the stacks. */
void ota_announce_stack(const char *name, void *task_handle);

/* Leave the restart-intent marker (RTC no-init RAM) and restart. EVERY
 * esp_restart() in this firmware goes through here: the ESP8266 reports a
 * software restart as an external reset, so the marker is the only way the next
 * boot can tell it from a power event. Does not return. */
void ota_restart(ota_intent_kind_t kind) __attribute__((noreturn));

/* One-line boot diagnostic "# OTA: boot rst=<n> intent=<0|1> state=<s>
 * attempts=<n> slot=0x<offset>" (also the #OTASTATE reply). */
void ota_boot_diag(char *buf, size_t cap);
