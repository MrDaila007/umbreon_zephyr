#include "ota_boot.h"
#include "ota_logic.h"
#include "app_config.h"
#include "shared_state.h"
#include "http_server.h"

#include "esp_log.h"
#include "esp_system.h"
#include "esp_ota_ops.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "mbedtls/sha256.h"
#include "esp_spi_flash.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include <stdlib.h>
#include <string.h>

static const char *TAG = "ota_boot";

#define NVS_NS  "ota"
#define NVS_KEY "rec"

static bool s_pending = false;
static bool s_rollback_refused = false;
static ota_boot_rec_t s_pending_rec; /* valid while s_pending */

static bool load_record(ota_boot_rec_t *rec)
{
    *rec = ota_boot_valid();
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) != ESP_OK) {
        return false; /* never written: normal VALID state */
    }
    ota_boot_rec_t tmp;
    size_t n = sizeof(tmp);
    if (nvs_get_blob(h, NVS_KEY, &tmp, &n) == ESP_OK && n == sizeof(tmp)) {
        *rec = tmp;
    }
    nvs_close(h);
    return true;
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
    size_t n = sizeof(*l);
    bool ok = nvs_get_blob(h, NVS_KEY_LKG, l, &n) == ESP_OK && n == sizeof(*l);
    nvs_close(h);
    return ok;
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

bool ota_boot_rollback_refused(void)
{
    return s_rollback_refused;
}

void ota_boot_init(void)
{
    /* wifi_manager also calls nvs_flash_init(); a second call is a no-op */
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "nvs init failed: %d", ret);
        return;
    }

    const esp_partition_t *running = esp_ota_get_running_partition();
    if (running == NULL) {
        return;
    }
    const esp_partition_t *other = esp_ota_get_next_update_partition(running);

    ota_boot_rec_t in, out;
    load_record(&in);
    ota_boot_action_t act = ota_boot_decide(&in, running->address, true,
                                            OTA_MAX_BOOT_ATTEMPTS, &out);
    if (act == OTA_BOOT_ROLLBACK && !slot_proven_good(other)) {
        /* Never boot a slot that is not proven to hold the last-known-good
         * image: bricking is worse than running a pending image. */
        act = ota_boot_decide(&in, running->address, false, OTA_MAX_BOOT_ATTEMPTS, &out);
        s_rollback_refused = true;
        ESP_LOGE(TAG, "rollback refused: previous slot not verified");
    }

    bool changed = in.state != out.state || in.attempts != out.attempts ||
                   in.target_offset != out.target_offset;
    if (changed && store_record(&out) != ESP_OK) {
        ESP_LOGE(TAG, "cannot store OTA record");
    }

    if (act == OTA_BOOT_ROLLBACK) {
        /* the record is already VALID, so a failed switch cannot loop */
        if (esp_ota_set_boot_partition(other) == ESP_OK) {
            esp_restart();
        }
        ESP_LOGE(TAG, "rollback: cannot select previous slot");
        return;
    }
    s_pending = (act == OTA_BOOT_RUN_PENDING);
    if (s_pending) {
        s_pending_rec = out;
    }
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

static void validate_task(void *arg)
{
    (void)arg;
    ota_validate_state_t st = { 0 };
    for (;;) {
        uint32_t now = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
        ota_validate_result_t r = ota_validate_poll(&st, g_wifi_ready,
            http_server_is_listening(), now, OTA_VALIDATE_SOAK_MS, OTA_VALIDATE_TIMEOUT_MS);
        if (r == OTA_VALIDATE_OK) {
            ota_boot_rec_t ok = ota_boot_valid();
            ota_lkg_rec_t lkg = ota_lkg_from_pending(&s_pending_rec);
            /* the validated image becomes the last-known-good record first */
            if (store_lkg(&lkg) == ESP_OK && store_record(&ok) == ESP_OK) {
                s_pending = false;
                vTaskDelete(NULL);
                return;
            }
            ESP_LOGE(TAG, "cannot mark image valid");
        } else if (r == OTA_VALIDATE_TIMEOUT) {
            esp_restart(); /* counts as a failed boot of the pending image */
        }
        vTaskDelay(pdMS_TO_TICKS(OTA_VALIDATE_POLL_MS));
    }
}

void ota_validate_start(void)
{
    if (s_pending) {
        xTaskCreate(validate_task, "ota_val", STACK_OTA_VALIDATE, NULL, PRI_LED, NULL);
    }
}
