#pragma once

#include <stdint.h>

/* Create and start the WebSocket server task (port 81, PRI_WS, STACK_WS).
 * Supports up to WS_MAX_CLIENTS simultaneous connections. */
void ws_server_start(void);

/* Broadcast a text message to all connected WebSocket clients.
 * Call only from the WS task (it may close dead client fds and its sends must
 * not interleave with the WS task's own); other tasks use ws_announce(). */
void ws_broadcast(const char *text, uint16_t len);

/* Create the announce queue; call once from app_main before other tasks start. */
void ws_announce_init(void);

/* Queue a short "# ..." status line (truncated to WS_ANN_MAX-1 bytes) for the
 * WS task to broadcast. Safe from any task, never blocks; the line is dropped
 * when the queue is full or not yet created. */
#define WS_ANN_MAX 96
void ws_announce(const char *text);
