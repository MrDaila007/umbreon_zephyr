#pragma once

#include <stddef.h>
#include <stdint.h>
#include "ota_logic.h"

/* Handle a parsed "POST /ota" on an accepted client socket (called from the
 * HTTP task). `prefix`/`prefix_len` are the body bytes already read together
 * with the headers. Always answers the client and closes nothing itself: the
 * caller closes `fd`. On success the response is sent first and the chip
 * reboots (does not return). */
void ota_handle_upload(int fd, const ota_request_t *rq, const uint8_t *prefix,
                       size_t prefix_len);

/* GET /ota/nonce: issue the single outstanding upload nonce (16 random bytes,
 * hex, valid 30 s, replaces any earlier one) or answer 403/503 when OTA is
 * disabled or its state is unreadable. HTTP task only. */
void ota_handle_nonce(int fd);
