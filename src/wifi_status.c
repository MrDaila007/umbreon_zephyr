#include "wifi_cmd.h"
#include "wifi_cipher.h"
#include <zephyr/kernel.h>
#include <stdlib.h>
#include <errno.h>
#include <limits.h>
#include <string.h>

static struct wifi_status ws;
static K_MUTEX_DEFINE(ws_mutex);

void wifi_status_update(const char *line)
{
	if (!line || strncmp(line, "# ", 2) != 0)
		return;
	struct wifi_status next;
	wifi_status_get_copy(&next);
	/* line format: "# Key:  value" (from wifi_manager_get_status on ESP) */
	const char *rest = line + 2; /* skip leading "# " */
	if (strncmp(rest, "Mode:", 5) == 0) {
		const char *val = rest + 5;
		while (*val == ' ')
			val++;
		next.is_ap = (strncmp(val, "AP", 2) == 0);
	} else if (strncmp(rest, "RSSI:", 5) == 0) {
		const char *val = rest + 5;
		while (*val == ' ')
			val++;
		char *end;
		errno = 0;
		long rssi = strtol(val, &end, 10);
		if (errno || end == val || *end || rssi < INT_MIN || rssi > INT_MAX)
			return;
		next.rssi = (int)rssi;
	} else if (strncmp(rest, "Status:", 7) == 0) {
		const char *val = rest + 7;
		while (*val == ' ')
			val++;
		next.ready = (strncmp(val, "ready", 5) == 0);
	} else if (strncmp(rest, "SSID:", 5) == 0) {
		const char *val = rest + 5;
		while (*val == ' ')
			val++;
		uint8_t raw[32];
		int n = cfg_from_hex(val, raw, sizeof(raw));
		if (n > 0) {
			cfg_xor(raw, (uint8_t *)next.ssid, n);
			next.ssid[n] = '\0';
		}
	} else if (strncmp(rest, "IP:", 3) == 0) {
		const char *val = rest + 3;
		while (*val == ' ')
			val++;
		strncpy(next.ip, val, sizeof(next.ip) - 1);
		next.ip[sizeof(next.ip) - 1] = '\0';
	} else if (strncmp(rest, "AP Pass:", 8) == 0) {
		const char *val = rest + 8;
		while (*val == ' ')
			val++;
		uint8_t raw[63];
		int n = cfg_from_hex(val, raw, sizeof(raw));
		if (n > 0) {
			cfg_xor(raw, (uint8_t *)next.ap_pass, n);
			next.ap_pass[n] = '\0';
		}
	}
	k_mutex_lock(&ws_mutex, K_FOREVER);
	ws = next;
	k_mutex_unlock(&ws_mutex);
}

void wifi_status_get_copy(struct wifi_status *out)
{
	if (!out)
		return;
	k_mutex_lock(&ws_mutex, K_FOREVER);
	*out = ws;
	k_mutex_unlock(&ws_mutex);
}
