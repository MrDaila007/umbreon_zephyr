#pragma once

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include <stdint.h>
#include <stdbool.h>
#include "app_config.h"

/* ── Inter-task message types ──────────────────────────────────────────────── */

/* A complete text line from UART, ready to broadcast to network clients */
typedef struct {
    char     data[UART_LINE_SIZE];
    uint16_t len;
} uart_line_t;

/* A command line from a network client, to be forwarded to UART */
typedef struct {
    char     data[CMD_SIZE];
    uint16_t len;
} cmd_t;

/* ── LED state ─────────────────────────────────────────────────────────────── */
typedef enum {
    LED_STATE_CONNECTING = 0,   /* rapid flash — connecting to WiFi   */
    LED_STATE_READY,            /* slow blink  — no clients           */
    LED_STATE_CLIENT_IDLE,      /* fast blink  — client, no car data  */
    LED_STATE_CLIENT_DATA,      /* solid ON    — car data flowing      */
} led_state_t;

/* ── Global handles (defined in main.c) ────────────────────────────────────── */

/* Broadcast queue: uart_driver → ws_server */
extern QueueHandle_t g_line_queue_ws;   /* uart_line_t, depth Q_LINE_DEPTH */

/* Command queue: WS server → uart_driver */
extern QueueHandle_t g_cmd_queue;       /* cmd_t, depth Q_CMD_DEPTH */

/* WebSocket client registry mutex */
extern SemaphoreHandle_t g_ws_clients_mutex;

/*
 * Volatile globals below are accessed by multiple FreeRTOS tasks without mutex.
 * Safe on ESP8266 (single-core Xtensa LX106): word-sized stores are atomic,
 * no read-modify-write sequences.
 *
 * If porting to multi-core (ESP32, RP2350): add mutex or stdatomic.
 */
extern volatile led_state_t g_led_state;
extern volatile uint32_t    g_last_uart_rx_ms;  /* xTaskGetTickCount()*portTICK_PERIOD_MS */

/* Client presence flag (volatile — written by ws_server, read by led_task) */
extern volatile bool g_ws_has_client;

/* $STOP from a WS client: set by ws_server, taken by uart_driver before any
 * queued command (never dropped by a full g_cmd_queue). */
extern volatile bool g_stop_pending;

/* Diagnostics: commands dropped on a full g_cmd_queue / WS frames dropped on
 * a full client socket buffer. */
extern volatile uint32_t g_cmd_drops;
extern volatile uint32_t g_ws_frame_drops;

/* WiFi mode flag (set once by wifi_manager, read for #WIFISTATUS) */
extern volatile bool g_wifi_is_sta;

/* OTA upload in progress (set by the HTTP task, read by the WS task): WS
 * telemetry fan-out is paused and client commands other than $STOP are
 * dropped so the car cannot be driven while the image is written. */
extern volatile bool g_ota_active;

/* WiFi (STA or AP fallback) is up: set once by app_main after wifi_manager_init,
 * read by the OTA self-validation task. */
extern volatile bool g_wifi_ready;
