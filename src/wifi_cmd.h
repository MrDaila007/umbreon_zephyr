#pragma once

#include <stdbool.h>
#include <stdint.h>

/* ─── UART command protocol ──────────────────────────────────────────────── */

void wifi_cmd_init(void);

/* Send a string over UART1. UART0 mirroring is build-time optional. */
void wifi_cmd_send(const char *str);

/* Printf-style send over UART1. UART0 mirroring is build-time optional. */
void wifi_cmd_printf(const char *fmt, ...);

/* Messages dropped whole because TX ring + overflow had no room (wraps). */
uint32_t wifi_cmd_tx_drops(void);

/* Log a message via WiFi with $L: prefix (thread-safe).
 * Use for debug output that should be visible over WiFi.
 * Respects log_enabled flag ($LOG:ON / $LOG:OFF). */
void wifi_log(const char *fmt, ...);

/* Check if WiFi logging is enabled */
bool wifi_log_enabled(void);

/* One caller-owned snapshot per render; strings never alias mutable storage. */
struct wifi_status {
	bool ready;
	bool is_ap;
	int rssi;
	char ssid[64];
	char ip[20];
	char ap_pass[64];
};
void wifi_status_get_copy(struct wifi_status *out);

/* Single UART receive thread publishes decoded ESP status lines. */
void wifi_status_update(const char *line);

#ifdef CONFIG_APP_ESP_FLASH_BRIDGE
/* Bench ESP flash bridge (src/esp_flash_bridge.c). Callable from the UART0
 * debug thread only, as a pair, with the bridge owning UART1 in between:
 *   suspend: wifi_cmd_send() becomes a no-op, UART1 IRQs are disabled and
 *            queued TX bytes are discarded; the RX ring is left untouched.
 *   resume:  restores the UART1 callback and RX interrupt. */
void wifi_cmd_uart1_suspend(void);
void wifi_cmd_uart1_resume(void);
/* Write str straight to UART0 (not to the ESP); thread context. */
void wifi_cmd_console_send(const char *str);
#endif
