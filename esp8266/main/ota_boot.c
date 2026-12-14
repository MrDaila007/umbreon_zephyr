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
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "ota_boot";

#define NVS_NS  "ota"
#define NVS_KEY "rec"

static bool s_pending = false;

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

static bool slot_bootable(const esp_partition_t *p)
{
    uint8_t b = 0;
    return p != NULL && esp_partition_read(p, 0, &b, 1) == ESP_OK && ota_first_byte_ok(b);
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
    ota_boot_action_t act = ota_boot_decide(&in, running->address, slot_bootable(other),
                                            OTA_MAX_BOOT_ATTEMPTS, &out);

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
}

bool ota_boot_is_pending(void)
{
    return s_pending;
}

esp_err_t ota_boot_set_pending(const esp_partition_t *target)
{
    ota_boot_rec_t rec = ota_boot_pending(target->address, 0, NULL);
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
            if (store_record(&ok) == ESP_OK) {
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
