#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* #WIFISTATUS / boot status block formatting (pure, host-tested, UMB-68). */

#define ESP_LABEL_MAX        48   /* longest accepted bridge version label */
#define STATUS_SSID_HEX_MAX  64   /* 32-byte SSID, hex */
#define STATUS_PASS_HEX_MAX  128  /* 64-byte AP password, hex */
#define STATUS_IP_MAX        15
/* Worst case (AP mode): fixed text of all lines + variable fields + NUL.
 * "# Mode: AP\r\n"12 "# ESP: "7+label+2 "# SSID: "8+hex+2 "# AP Pass: "11+hex+2
 * "# IP: "6+ip+2 "# Status: ready\r\n"17 + NUL. */
#define WIFI_STATUS_MAX \
    (12 + 7 + ESP_LABEL_MAX + 2 + 8 + STATUS_SSID_HEX_MAX + 2 + 11 + \
     STATUS_PASS_HEX_MAX + 2 + 6 + STATUS_IP_MAX + 2 + 17 + 1)

/* Format the status block. pass_hex is used only when ap is true; rssi only
 * when ap is false. Returns the length written (<buflen), or -1 when the full
 * block did not fit; in that case buf holds the essential lines only
 * ("# Mode:" and "# Status: ready", when they fit) so the car still sees the
 * bridge as ready. */
int status_format(char *buf, size_t buflen, bool ap, const char *label,
                  const char *ssid_hex, const char *pass_hex, const char *ip,
                  int rssi);

/* Heap suffix appended to the ESP label in the WS hello line and the #ESPVER
 * reply: " heap=<free>/<min-ever-free>" (bytes). Older readers that treat the
 * rest of the line as the label only see extra text after the version.
 * Worst case: " heap=" 6 + 10 digits + "/" + 10 digits + NUL. */
#define HEAP_SUFFIX_MAX 28

/* Returns the length written, or -1 (buf set to "" when buflen > 0) when it
 * does not fit. */
int heap_suffix_format(char *buf, size_t buflen, uint32_t free_heap, uint32_t min_heap);
