#include "status_format.h"

#include <stdio.h>

int status_format(char *buf, size_t buflen, bool ap, const char *label,
                  const char *ssid_hex, const char *pass_hex, const char *ip,
                  int rssi)
{
    int n;
    if (ap) {
        n = snprintf(buf, buflen,
                     "# Mode: AP\r\n# ESP: %s\r\n# SSID: %s\r\n"
                     "# AP Pass: %s\r\n# IP: %s\r\n# Status: ready\r\n",
                     label, ssid_hex, pass_hex, ip);
    } else {
        n = snprintf(buf, buflen,
                     "# Mode: STA\r\n# ESP: %s\r\n# SSID: %s\r\n"
                     "# IP: %s\r\n# RSSI: %d\r\n# Status: ready\r\n",
                     label, ssid_hex, ip, rssi);
    }
    if (n >= 0 && (size_t)n < buflen) {
        return n;
    }
    n = snprintf(buf, buflen, "# Mode: %s\r\n# Status: ready\r\n", ap ? "AP" : "STA");
    if (n < 0 || (size_t)n >= buflen) {
        if (buflen) buf[0] = '\0';
    }
    return -1;
}
