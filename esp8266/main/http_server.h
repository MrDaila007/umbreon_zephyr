#pragma once

#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

/* Create and start the HTTP server task (port 80, PRI_HTTP, STACK_HTTP).
 * Serves PAGE_HTML (from web_ui.h) for any GET request. */
void http_server_start(void);

/* True once the listening socket is bound (used by OTA self-validation). */
bool http_server_is_listening(void);

/* Also accepts "POST /ota" (firmware upload, see ota_update.h / docs/ota.md). */

/* Handle of the HTTP task (NULL before http_server_start), for stack measurements. */
TaskHandle_t http_server_task_handle(void);
