#include "ota_boot.h"
#include "ota_logic.h"
#include "app_config.h"
#include "shared_state.h"
#include "http_server.h"
#include "wifi_manager.h"
#include "ws_server.h"

#include "esp_log.h"
#include "esp_attr.h"
#include "esp_system.h"
#include "esp_ota_ops.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "mbedtls/sha256.h"
#include "esp_spi_flash.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static const char *TAG = "ota_boot";

#define NVS_NS  "ota"
#define NVS_KEY "rec"

/* Written by the app_main / validation / HTTP tasks, read by others. */
static volatile bool s_pending = false;
static const char *volatile s_rollback_note = NULL;
static volatile bool s_state_bad = false;
static volatile bool s_counter_persisted = true; /* boot-time attempt write succeeded */
static volatile uint8_t s_attempts_at_boot = 0; /* record's counter before this boot */
static volatile bool s_heal = false; /* unreadable record: validation soak decides */
static ota_boot_rec_t s_pending_rec; /* valid while s_pending */

typedef enum { REC_NONE, REC_OK, REC_BAD } rec_load_t;

/* REC_NONE: nothing stored yet (normal VALID state). REC_BAD: anything else
 * that is not a sane record (NVS error, wrong size, garbage fields): the
 * caller must NOT treat that as VALID. */
static rec_load_t load_record(ota_boot_rec_t *rec)
{
    *rec = ota_boot_valid();
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NS, NVS_READONLY, &h);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        return REC_NONE; /* namespace never created */
    }
    if (err != ESP_OK) {
        return REC_BAD;
    }
    uint8_t blob[sizeof(ota_boot_rec_t) + 16]; /* room to notice a longer (other layout) blob */
    size_t n = sizeof(blob);
    err = nvs_get_blob(h, NVS_KEY, blob, &n);
    nvs_close(h);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        return REC_NONE;
    }
    if (err == ESP_ERR_NVS_INVALID_LENGTH) {
        return REC_BAD; /* longer than the buffer: another layout, discard */
    }
    if (err != ESP_OK || ota_rec_parse(blob, n, rec) != OTA_REC_PARSE_OK) {
        *rec = ota_boot_valid();
        return REC_BAD;
    }
    return REC_OK;
}

static esp_err_t store_record(const ota_boot_rec_t *rec)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NS, NVS_READWRITE, &h);
    if (err != ESP_OK) {
        return err;
    }
    err = nvs_set_blob(h, NVS_KEY, rec, sizeof(*rec));
    if (err == ESP_OK) {
        err = nvs_commit(h);
    }
    nvs_close(h);
    return err;
}

#define NVS_KEY_LKG "lkg"
#define HASH_CHUNK  1024

static bool load_lkg(ota_lkg_rec_t *l)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) != ESP_OK) {
        return false;
    }
    uint8_t blob[sizeof(ota_lkg_rec_t) + 16];
    size_t n = sizeof(blob);
    esp_err_t err = nvs_get_blob(h, NVS_KEY_LKG, blob, &n);
    nvs_close(h);
    /* a wrong-size / wrong-version / empty record is dropped: it never matches,
     * so rollback is refused and ensure_lkg() recomputes and overwrites it */
    return err == ESP_OK && ota_lkg_parse(blob, n, l) == OTA_REC_PARSE_OK;
}

static void drop_lkg(void)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) == ESP_OK) {
        nvs_erase_key(h, NVS_KEY_LKG);
        nvs_commit(h);
        nvs_close(h);
    }
}

static esp_err_t store_lkg(const ota_lkg_rec_t *l)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NS, NVS_READWRITE, &h);
    if (err != ESP_OK) {
        return err;
    }
    err = nvs_set_blob(h, NVS_KEY_LKG, l, sizeof(*l));
    if (err == ESP_OK) {
        err = nvs_commit(h);
    }
    nvs_close(h);
    return err;
}

/* SHA-256 of the first `len` bytes of a slot. */
static bool hash_slot(const esp_partition_t *p, uint32_t len, uint8_t out[OTA_SHA256_LEN])
{
    if (p == NULL || len == 0 || len > p->size) {
        return false;
    }
    uint8_t *buf = malloc(HASH_CHUNK);
    if (buf == NULL) {
        return false;
    }
    mbedtls_sha256_context ctx;
    mbedtls_sha256_init(&ctx);
    mbedtls_sha256_starts_ret(&ctx, 0);
    bool ok = true;
    for (uint32_t off = 0; off < len && ok; off += HASH_CHUNK) {
        uint32_t n = len - off < HASH_CHUNK ? len - off : HASH_CHUNK;
        ok = esp_partition_read(p, off, buf, n) == ESP_OK &&
             mbedtls_sha256_update_ret(&ctx, buf, n) == 0;
        if ((off & 0x7FFF) == 0x7000) {
            vTaskDelay(1); /* let the idle task / watchdog run during a long hash */
        }
    }
    if (ok) {
        ok = mbedtls_sha256_finish_ret(&ctx, out) == 0;
    }
    mbedtls_sha256_free(&ctx);
    free(buf);
    return ok;
}

static bool slot_proven_good(const esp_partition_t *slot)
{
    ota_lkg_rec_t l;
    uint8_t d[OTA_SHA256_LEN];
    if (slot == NULL || !load_lkg(&l) || l.offset != slot->address ||
        !hash_slot(slot, l.length, d)) {
        return false;
    }
    return ota_lkg_matches(&l, true, slot->address, d);
}

esp_err_t ota_boot_ensure_lkg(void)
{
    const esp_partition_t *run = esp_ota_get_running_partition();
    if (run == NULL) {
        return ESP_FAIL;
    }
    if (slot_proven_good(run)) {
        return ESP_OK;
    }
    /* No (or stale) record: the running image is validated (uploads are
     * refused while pending), so describe it by hashing the whole slot. */
    ota_lkg_rec_t l;
    memset(&l, 0, sizeof(l));
    l.version = OTA_REC_VERSION;
    l.offset = run->address;
    l.length = run->size;
    if (!hash_slot(run, l.length, l.sha)) {
        return ESP_FAIL;
    }
    return store_lkg(&l);
}

void ota_boot_invalidate_slot(const esp_partition_t *slot)
{
    if (slot != NULL) {
        esp_partition_erase_range(slot, 0, SPI_FLASH_SEC_SIZE);
    }
}

const char *ota_boot_rollback_note(void)
{
    return s_rollback_note;
}

static volatile ota_rst_kind_t s_rst_kind = OTA_RST_OTHER;

/* Survives a software restart, never loaded or zeroed by startup code. */
static RTC_NOINIT_ATTR ota_intent_t s_intent;

static int s_diag_rst = 0;
static int s_diag_intent = 0;
static uint8_t s_diag_state = 0;
static uint8_t s_diag_attempts = 0;
static uint32_t s_diag_slot = 0;

void ota_restart(ota_intent_kind_t kind)
{
    ota_intent_make(&s_intent, kind);
    esp_restart();
}

void ota_boot_diag(char *buf, size_t cap)
{
    snprintf(buf, cap, "# OTA: boot rst=%d intent=%d state=%u attempts=%u slot=0x%x%s",
             s_diag_rst, s_diag_intent, (unsigned)s_diag_state, (unsigned)s_diag_attempts,
             (unsigned)s_diag_slot, s_state_bad ? " bad" : "");
}

static ota_reset_reason_t map_reset_reason(esp_reset_reason_t r)
{
    switch (r) {
    case ESP_RST_POWERON:   return OTA_RR_POWERON;
    case ESP_RST_EXT:       return OTA_RR_EXT;
    case ESP_RST_SW:        return OTA_RR_SW;
    case ESP_RST_PANIC:     return OTA_RR_PANIC;
    case ESP_RST_INT_WDT:   return OTA_RR_INT_WDT;
    case ESP_RST_TASK_WDT:  return OTA_RR_TASK_WDT;
    case ESP_RST_WDT:       return OTA_RR_WDT;
    case ESP_RST_DEEPSLEEP: return OTA_RR_DEEPSLEEP;
    case ESP_RST_BROWNOUT:  return OTA_RR_BROWNOUT;
    case ESP_RST_UNKNOWN:   return OTA_RR_UNKNOWN;
    default:                return OTA_RR_OTHER;
    }
}

void ota_boot_init(void)
{
    /* Read and clear the restart-intent marker first, on every path. */
    bool intent = ota_intent_valid(&s_intent);
    memset(&s_intent, 0, sizeof(s_intent)); /* one-shot: a later power cycle must not see it */
    s_diag_rst = (int)esp_reset_reason();
    s_diag_intent = intent ? 1 : 0;

    /* wifi_manager also calls nvs_flash_init(); a second call is a no-op.
     * Fail-closed choice: this module never erases NVS. Any error here (e.g.
     * ESP_ERR_NVS_NO_FREE_PAGES, ESP_ERR_NVS_NEW_VERSION_FOUND) leaves the OTA
     * state unknown: no rollback, nothing marked valid, uploads refused with
     * 503. (wifi_manager_init keeps its own pre-existing erase-on-no-free-pages
     * handling because WiFi needs NVS; that wipes the OTA record, which only
     * costs the rollback target, never safety.) */
    esp_err_t ret = nvs_flash_init();
    if (ret != ESP_OK) {
        s_state_bad = true;
        ESP_LOGE(TAG, "nvs init failed (%d): OTA state unknown, OTA disabled", ret);
        return;
    }

    const esp_partition_t *running = esp_ota_get_running_partition();
    if (running == NULL) {
        s_state_bad = true;
        return;
    }
    s_diag_slot = running->address;
    const esp_partition_t *other = esp_ota_get_next_update_partition(running);

    ota_boot_rec_t in, out;
    if (load_record(&in) == REC_BAD) {
        /* Unreadable / other-layout / corrupt record: never read as VALID and
         * never a rollback. Uploads stay refused (503) until the running image
         * passes the normal validation soak, which then overwrites the record
         * with VALID (self-heal, see validate_task). */
        s_state_bad = true;
        s_heal = true;
        ESP_LOGE(TAG, "OTA record unreadable: discarding it, self-heal after validation");
        return;
    }
    /* Every boot of a pending image is counted here. A power-type reset
     * (power-on, reset pin, brownout) is refunded by validate_task once the boot
     * has stayed up OTA_POWER_REFUND_MS, so battery power cycles do not burn
     * attempts but a fast crash/brownout loop still rolls back. */
    s_attempts_at_boot = in.attempts;
    s_rst_kind = ota_classify_boot(intent, map_reset_reason(esp_reset_reason()));
    ota_boot_action_t act = ota_boot_decide(&in, running->address, OTA_MAX_BOOT_ATTEMPTS, &out);
    s_diag_state = out.state;
    s_diag_attempts = out.attempts;
    if (act == OTA_BOOT_ROLLBACK) {
        /* Switch the boot slot FIRST and leave the record alone: a reset
         * between the two then still means PENDING-for-the-bad-slot, which the
         * boot of the other slot reads as stale (VALID). Never boot a slot that
         * is not proven to hold the last-known-good image. */
        bool proven = other != NULL && slot_proven_good(other);
        bool switched = proven && esp_ota_set_boot_partition(other) == ESP_OK;
        ota_rollback_result_t res =
            ota_rollback_plan(&in, proven, switched, OTA_MAX_BOOT_ATTEMPTS, &out);
        if (res == OTA_ROLLBACK_RESTART) {
            ota_restart(OTA_INTENT_ROLLBACK);
        }
        s_rollback_note = (res == OTA_ROLLBACK_SWITCH_FAILED_STAY)
            ? "# OTA: rollback failed, boot switch error; staying on this image"
            : "# OTA: rollback refused, previous slot not verified; staying on this image";
        ESP_LOGE(TAG, "%s", s_rollback_note);
        act = OTA_BOOT_RUN_PENDING;
    }

    bool changed = in.state != out.state || in.attempts != out.attempts ||
                   in.target_offset != out.target_offset;
    if (changed && store_record(&out) != ESP_OK) {
        /* The attempt counter will not persist: a later restart would loop
         * forever without ever reaching the rollback (see validate_task). */
        s_counter_persisted = false;
        ESP_LOGE(TAG, "cannot store OTA record");
    }
    s_pending = (act == OTA_BOOT_RUN_PENDING);
    if (s_pending) {
        s_pending_rec = out;
    }
}

bool ota_boot_state_ok(void)
{
    return !s_state_bad;
}

bool ota_boot_is_pending(void)
{
    return s_pending;
}

esp_err_t ota_boot_set_pending(const esp_partition_t *target, uint32_t image_len,
                               const uint8_t image_sha[32])
{
    ota_boot_rec_t rec = ota_boot_pending(target->address, image_len, image_sha);
    return store_record(&rec);
}

void ota_announce_stack(const char *name, void *task_handle)
{
    char line[WS_ANN_MAX];
    int n = snprintf(line, sizeof(line), "# OTA: stack %s min free %u bytes", name,
                     (unsigned)uxTaskGetStackHighWaterMark((TaskHandle_t)task_handle));
    if (n > 0 && (size_t)n < sizeof(line)) {
        ws_announce(line); /* WS only: never write measurement lines to the car's UART */
    }
}

/* Persist VALID. Normal case: VALID first, then the lkg record. Power loss in
 * between leaves lkg describing the previous slot, which is harmless: the record
 * says VALID so no rollback is ever attempted, and the next upload's
 * ota_boot_ensure_lkg() sees lkg.offset != running slot and re-describes the
 * running image. The reverse order could leave PENDING + lkg for the running
 * slot, i.e. a rollback to an unrecorded slot that would be refused.
 * Self-heal case: the old lkg record is dropped (ensure_lkg recomputes it). */
static bool commit_valid(void)
{
    ota_boot_rec_t ok = ota_boot_valid();
    if (store_record(&ok) != ESP_OK) {
        return false;
    }
    if (s_heal) {
        drop_lkg();
        s_heal = false;
        s_state_bad = false;
    } else {
        s_pending = false;
        ota_lkg_rec_t lkg = ota_lkg_from_pending(&s_pending_rec);
        if (store_lkg(&lkg) != ESP_OK) {
            ESP_LOGE(TAG, "cannot store lkg (regenerated at next upload)");
        }
    }
    return true;
}

static void validate_task(void *arg)
{
    (void)arg;
    ota_validate_state_t st = { 0 };
    unsigned fails = 0;
    bool log_now;
    bool refunded = false;
    for (;;) {
        uint32_t now = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
        if (s_pending && !refunded && ota_refund_due(s_rst_kind, now, OTA_POWER_REFUND_MS) &&
            ota_refund_permitted(s_rollback_note != NULL, s_attempts_at_boot, OTA_MAX_BOOT_ATTEMPTS)) {
            /* a power-type boot that stayed up long enough: give its attempt back */
            ota_boot_rec_t back = ota_boot_refund(&s_pending_rec);
            if (store_record(&back) == ESP_OK) {
                s_pending_rec = back;
            }
            refunded = true;
        }
        ota_validate_result_t r = ota_validate_poll(&st, wifi_manager_is_up(),
            http_server_is_listening(), now, OTA_VALIDATE_SOAK_MS, OTA_VALIDATE_TIMEOUT_MS);
        if (s_heal) {
            ota_heal_action_t h = ota_heal_next(r);
            if (h == OTA_HEAL_COMMIT_VALID) {
                if (commit_valid()) {
                    ws_announce("# OTA: state repaired");
                    vTaskDelete(NULL);
                    return;
                }
                if (ota_retry_failed(&fails, OTA_VALIDATE_STORE_RETRIES, &log_now)) {
                    ESP_LOGE(TAG, "self-heal: cannot write the OTA record, giving up");
                    vTaskDelete(NULL);
                    return;
                }
                if (log_now) ESP_LOGE(TAG, "self-heal: cannot write the OTA record, retrying");
            }
            if (h == OTA_HEAL_GIVE_UP) {
                ESP_LOGE(TAG, "self-heal: validation did not pass, OTA stays disabled");
                vTaskDelete(NULL);
                return;
            }
        } else if (r == OTA_VALIDATE_OK) {
            if (commit_valid()) {
                ws_announce("# OTA: image validated");
                ota_announce_stack("ota_val", NULL);
                ota_announce_stack("http", http_server_task_handle());
                vTaskDelete(NULL);
                return;
            }
            /* bounded: after OTA_VALIDATE_STORE_RETRIES failures restart, so this boot
             * is counted and rollback stays possible (instead of retrying forever
             * with uploads stuck at 409) */
            bool exhausted = ota_retry_failed(&fails, OTA_VALIDATE_STORE_RETRIES, &log_now);
            if (log_now) ESP_LOGE(TAG, "cannot mark image valid (%u)", fails);
            if (exhausted) {
                if (ota_exhaust_action(s_counter_persisted, s_heal) == OTA_EXHAUST_RESTART) {
                    ota_restart(OTA_INTENT_STORE_EXHAUSTED);
                }
                /* the boot-time counter write failed: restarting would loop
                 * forever with no rollback, so stay up and stop retrying */
                ESP_LOGE(TAG, "OTA record not writable at boot or now: staying on this image");
                vTaskDelete(NULL);
                return;
            }
        } else if (r == OTA_VALIDATE_TIMEOUT) {
            ota_restart(OTA_INTENT_VALIDATE_TIMEOUT); /* counts as a failed boot of the pending image */
        }
        vTaskDelay(pdMS_TO_TICKS(OTA_VALIDATE_POLL_MS));
    }
}

void ota_validate_start(void)
{
    if (s_pending || s_heal) {
        xTaskCreate(validate_task, "ota_val", STACK_OTA_VALIDATE, NULL, PRI_LED, NULL);
    }
}
