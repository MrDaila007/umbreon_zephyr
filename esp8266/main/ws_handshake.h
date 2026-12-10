#pragma once

#include <stdint.h>

/* Perform RFC 6455 WebSocket upgrade on an already-accepted TCP socket.
 *
 * Reads HTTP request headers, extracts Sec-WebSocket-Key, computes the
 * accept hash (SHA-1 + Base64 via mbedTLS), and sends the 101 response.
 *
 * Returns 0 on success, -1 on error (malformed request, wrong headers,
 * timeout, or send failure).  The caller must close(fd) on failure.
 */
int ws_do_handshake(int fd);

/* Send a WebSocket text frame (opcode 0x1, FIN=1, no masking) as one
 * send(). On a non-blocking socket a full send buffer drops the frame
 * (returns 1) instead of killing the client; a partial send is completed
 * with a short blocking send so the stream stays framed.
 * Returns 0 sent, 1 dropped (would block), -1 error (caller closes fd). */
int ws_send_text(int fd, const char *text, uint16_t len);

/* Build a complete unmasked text frame into out. Returns the frame length
 * or -1 if it does not fit in cap. */
int ws_build_text_frame(uint8_t *out, int cap, const char *text, uint16_t len);

typedef enum {
    WS_SEND_OK,      /* whole frame sent */
    WS_SEND_SKIPPED, /* nothing sent, socket buffer full: drop the frame */
    WS_SEND_PARTIAL, /* part sent: the rest must follow or the stream breaks */
    WS_SEND_FAILED,  /* connection error */
} ws_send_result_t;

/* Classify the result of one send(fd, frame, total): sent = return value,
 * err = errno when sent < 0. */
ws_send_result_t ws_classify_send(int sent, int err, int total);

/* Receive one WebSocket frame.
 * On text frame:  copies unmasked payload to out_buf, sets *out_len, returns 0.
 * On close frame: sends close response, returns -1.
 * On error:       returns -1.
 * Frames larger than out_size are truncated and a CLOSE 1009 is sent. */
int ws_recv_frame(int fd, char *out_buf, uint16_t out_size, uint16_t *out_len);
