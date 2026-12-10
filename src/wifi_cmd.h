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
