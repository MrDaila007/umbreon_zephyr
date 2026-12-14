#pragma once

#include <stdbool.h>

/* Create and start the HTTP server task (port 80, PRI_HTTP, STACK_HTTP).
 * Serves PAGE_HTML (from web_ui.h) for any GET request. */
void http_server_start(void);

/* True once the listening socket is bound (used by OTA self-validation). */
bool http_server_is_listening(void);

/* Also accepts "POST /ota" (firmware upload, see ota_update.h / docs/ota.md). */
