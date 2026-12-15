#include "uart_driver.h"
#include "shared_state.h"
#include "app_config.h"
#include "wifi_manager.h"
#include "wifi_cipher.h"
#include "bridge_cmd.h"
#include "ota_logic.h"
#include "status_format.h"

#include "driver/uart.h"
#include "esp_vfs_dev.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

#include <string.h>
#include <stdint.h>

static const char *TAG = "uart";

/* Internal UART event queue created by uart_driver_install() */
static QueueHandle_t s_uart_event_queue;

/* Line accumulation buffer (UART → network) */
static char     s_uart_line[UART_LINE_SIZE];
static uint16_t s_uart_pos = 0;

/* ── Internal helpers ─────────────────────────────────────────────────────── */

/* Forward a complete line to both broadcast queues */
static void dispatch_line(const char *line, uint16_t len)
{
    uart_line_t msg;
    if (len >= UART_LINE_SIZE) len = UART_LINE_SIZE - 1;
    memcpy(msg.data, line, len);
    msg.data[len] = '\0';
    msg.len = len;

    xQueueSend(g_line_queue_ws, &msg, 0);
}

/* Handle one complete UART line (without trailing \r\n) */
static void handle_line(const char *line, uint16_t len)
{
    /* Update last-RX timestamp for LED state machine */
    g_last_uart_rx_ms = xTaskGetTickCount() * portTICK_PERIOD_MS;

    /* Intercept #WIFISTATUS — reply to Pico, do NOT forward to clients */
    if (len == 11 && memcmp(line, "#WIFISTATUS", 11) == 0) {
        /* static: 2 KB UART task stack; only this task uses it */
        static char status[WIFI_STATUS_MAX];
        wifi_manager_get_status(status, sizeof(status));
        uart_send_str(status);
        return;
    }

    /* Intercept $WIFICFG:<hex> — decrypt credentials, apply, ACK to Pico */
    if (len > 9 && memcmp(line, "$WIFICFG:", 9) == 0) {
        const char *hex = line + 9;
        /* max payload: 32 (ssid) + 1 (tab) + 63 (pass) = 96 bytes */
        uint8_t enc[96], plain[97];
        int n = cfg_from_hex(hex, enc, sizeof(enc));
        if (n > 0) {
            cfg_xor(enc, plain, (size_t)n);
            plain[n] = '\0';
            char *tab = memchr(plain, '\t', (size_t)n);
            if (tab) {
                *tab = '\0';
                wifi_manager_set_credentials((char *)plain, tab + 1);
                /* ACK is sent before restart — restart_task delays 300ms */
                uart_send_str("$WIFICFG:ACK\r\n");
            } else {
                uart_send_str("$WIFICFG:NAK\r\n");
            }
        } else {
            uart_send_str("$WIFICFG:NAK\r\n");
        }
        return;
    }

    dispatch_line(line, len);
}

/* Drain the command queue and write pending commands to UART.
 * Some commands are intercepted and handled by the bridge itself. */
static void send_pending_stop(void)
{
    bool stop;

    taskENTER_CRITICAL();
    stop = g_stop_pending;
    g_stop_pending = false;
    taskEXIT_CRITICAL();
    if (stop) {
        uart_write_bytes(UART_NUM, BRIDGE_STOP_LINE, sizeof(BRIDGE_STOP_LINE) - 1);
    }
}

static void drain_cmd_queue(void)
{
    static cmd_t cmd;               /* UART task only */
    static char line[CMD_SIZE + 2]; /* "<cmd>\r\n" */
    static ota_stop_timer_t ota_stop;

    if (g_ota_active) {
        /* Firmware upload in progress: nothing but $STOP reaches the car. Drop
         * everything queued and re-assert $STOP about once a second. */
        xQueueReset(g_cmd_queue);
        uint32_t now = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
        if (ota_stop_due(&ota_stop, now, OTA_STOP_REASSERT_MS)) {
            g_stop_pending = true;
        }
        send_pending_stop();
        return;
    }
    ota_stop.armed = false;

    send_pending_stop();
    while (xQueueReceive(g_cmd_queue, &cmd, 0) == pdTRUE) {
        if (g_ota_active) {
            continue; /* an upload started while this loop ran: drop */
        }
        send_pending_stop(); /* a STOP that arrived meanwhile goes first */
        /* Intercept $RSSI — respond with WiFi signal strength */
        if (cmd.len == 5 && memcmp(cmd.data, "$RSSI", 5) == 0) {
            int rssi = wifi_manager_get_rssi();
            char resp[32];
            int rlen = snprintf(resp, sizeof(resp), "$RSSI:%d", rssi);
            dispatch_line(resp, (uint16_t)rlen);
            continue;
        }
        /* One write per command: nothing can land between the command and
         * its CRLF. Malformed commands (embedded line breaks) are dropped. */
        uint16_t n = bridge_cmd_frame(cmd.data, cmd.len, line, sizeof(line));
        if (n > 0) {
            uart_write_bytes(UART_NUM, line, n);
        }
    }
}

/* ── UART task ────────────────────────────────────────────────────────────── */

static void uart_task(void *arg)
{
    (void)arg;
    uart_event_t event;

    for (;;) {
        /* Wait for UART event, but wake up every 50ms to drain cmd queue
         * even if the car is silent (no telemetry). */
        if (xQueueReceive(s_uart_event_queue, &event,
                          pdMS_TO_TICKS(50)) != pdTRUE) {
            drain_cmd_queue();
            continue;
        }

        switch (event.type) {
        case UART_DATA: {
            /* Read available bytes from the internal ring buffer */
            uint8_t buf[128];
            int bytes = event.size;
            while (bytes > 0) {
                int chunk = (bytes < (int)sizeof(buf)) ? bytes : (int)sizeof(buf);
                int n = uart_read_bytes(UART_NUM, buf, chunk, 0);
                if (n <= 0) break;
                bytes -= n;

                for (int i = 0; i < n; i++) {
                    char c = (char)buf[i];
                    if (c == '\n') {
                        if (s_uart_pos > 0) {
                            s_uart_line[s_uart_pos] = '\0';
                            handle_line(s_uart_line, s_uart_pos);
                            s_uart_pos = 0;
                        }
                    } else if (c != '\r' && s_uart_pos < UART_LINE_SIZE - 1) {
                        s_uart_line[s_uart_pos++] = c;
                    }
                }
            }
            /* After draining RX, flush pending TX commands */
            drain_cmd_queue();
            break;
        }

        case UART_FIFO_OVF:
        case UART_BUFFER_FULL:
            ESP_LOGW(TAG, "UART overflow — flushing");
            uart_flush_input(UART_NUM);
            xQueueReset(s_uart_event_queue);
            s_uart_pos = 0;
            dispatch_line("# DATA_LOSS", 11);
            break;

        case UART_FRAME_ERR:
        case UART_PARITY_ERR:
            ESP_LOGW(TAG, "UART error type=%d", event.type);
            break;

        default:
            break;
        }
    }
}

/* ── Public API ───────────────────────────────────────────────────────────── */

void uart_driver_init(void)
{
    uart_config_t cfg = {
        .baud_rate  = UART_BAUD,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
    };
    ESP_ERROR_CHECK(uart_param_config(UART_NUM, &cfg));

    /* Install driver with internal ring buffer (2 × UART_RING_SIZE)
     * and an event queue of depth 16. TX buffer disabled (0). */
    ESP_ERROR_CHECK(uart_driver_install(UART_NUM,
                                        UART_RING_SIZE * 2,  /* RX buf */
                                        0,                   /* TX buf (0 = synchronous) */
                                        16,                  /* event queue depth */
                                        &s_uart_event_queue,
                                        0));

    /* Tell VFS to use our driver for UART0 console output.
     * Without this, ESP_LOG conflicts with uart_driver_install. */
    esp_vfs_dev_uart_use_driver(UART_NUM);

    xTaskCreate(uart_task, "uart", STACK_UART, NULL, PRI_UART, NULL);
    ESP_LOGI(TAG, "UART0 @ %d baud, task started", UART_BAUD);
}

void uart_send_str(const char *s)
{
    uart_write_bytes(UART_NUM, s, strlen(s));
}
