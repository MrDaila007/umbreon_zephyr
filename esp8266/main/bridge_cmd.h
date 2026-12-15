#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "app_config.h"

/* Command path WS client -> car UART (pure helpers, host-tested).
 *
 * $STOP never goes through the bounded command queue: the WS task sets a
 * sticky flag and the UART task sends BRIDGE_STOP_LINE before anything
 * else, so a full queue cannot drop it. The leading CRLF ends any partial
 * line the car is assembling (an empty line is ignored by the car). */
#define BRIDGE_STOP_LINE "\r\n$STOP\r\n"

/* True for exactly "$STOP", optionally followed by CR/LF. */
bool bridge_cmd_is_stop(const char *data, uint16_t len);

/* True for exactly "#ESPVER" (optional CR/LF): a query the bridge answers
 * itself with "#ESPVER:<label>"; it is never forwarded to the car. */
bool bridge_cmd_is_espver(const char *data, uint16_t len);

/* Copy one client command to out as "<cmd>\r\n" for a single UART write.
 * Trailing CR/LF from the client is dropped. Returns the framed length, or
 * 0 when the command is empty, contains CR/LF/NUL inside (would become
 * several car lines) or does not fit in cap. */
uint16_t bridge_cmd_frame(const char *cmd, uint16_t len, char *out, uint16_t cap);

/* True for exactly "#OTASTATE" (optional CR/LF): answered by the bridge with
 * the one-line OTA boot diagnostic; never forwarded to the car. */
bool bridge_cmd_is_otastate(const char *data, uint16_t len);
