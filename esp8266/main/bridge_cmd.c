#include "bridge_cmd.h"

#include <string.h>

static uint16_t trim_line_end(const char *data, uint16_t len)
{
    while (len > 0 && (data[len - 1] == '\r' || data[len - 1] == '\n')) {
        len--;
    }
    return len;
}

bool bridge_cmd_is_stop(const char *data, uint16_t len)
{
    len = trim_line_end(data, len);
    return len == 5 && memcmp(data, "$STOP", 5) == 0;
}

bool bridge_cmd_is_espver(const char *data, uint16_t len)
{
    len = trim_line_end(data, len);
    return len == 7 && memcmp(data, "#ESPVER", 7) == 0;
}

bool bridge_cmd_is_otastate(const char *data, uint16_t len)
{
    len = trim_line_end(data, len);
    return len == 9 && memcmp(data, "#OTASTATE", 9) == 0;
}

uint16_t bridge_cmd_frame(const char *cmd, uint16_t len, char *out, uint16_t cap)
{
    len = trim_line_end(cmd, len);
    if (len == 0 || (uint32_t)len + 2U > cap) {
        return 0;
    }
    for (uint16_t i = 0; i < len; i++) {
        if (cmd[i] == '\r' || cmd[i] == '\n' || cmd[i] == '\0') {
            return 0;
        }
    }
    memcpy(out, cmd, len);
    out[len] = '\r';
    out[len + 1] = '\n';
    return (uint16_t)(len + 2);
}
