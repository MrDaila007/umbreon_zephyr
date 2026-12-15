/* The OTA authentication key lives in include/wifi_config.h (git-ignored,
 * edited by the owner). This is the only translation unit that sees it. */
#include "ota_key.h"

#if __has_include("wifi_config.h")
#  include "wifi_config.h"
#else
#  include "wifi_config_example.h"
#endif

#ifndef OTA_KEY
#  define OTA_KEY ""   /* older wifi_config.h without a key: /ota stays disabled */
#endif

const char *ota_key(void)
{
    return OTA_KEY;
}
