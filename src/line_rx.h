/*
 * line_rx.h — byte-at-a-time ASCII command line assembler (UMB-9)
 *
 * Pure and allocation-free: the caller owns the buffer and the state, and
 * feeds bytes from one thread only. A line ends at '\n' or '\r' ("\r\n"
 * yields one line; empty lines are ignored). A line that does not fit in
 * cap - 1 bytes, or that contains a NUL byte, is discarded whole through its
 * terminator and reported once; it is never returned truncated.
 *
 * Garbage resync: a line holding a non-printable byte (anything outside
 * 0x20..0x7E except '\t' — e.g. ESP8266 boot output at the wrong baud) is
 * garbage and is dropped silently as LINE_RX_INVALID. While the current line
 * is garbage or overflowing, a '$' starts a new line, so "noise$STOP\n"
 * still yields "$STOP". A '$' inside a clean printable line (an ESP log such
 * as "got $START") is ordinary text and never splits the line.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum line_rx_result {
	LINE_RX_PENDING = 0, /* byte consumed, no line completed */
	LINE_RX_LINE,        /* buf holds a NUL-terminated line of len bytes */
	LINE_RX_OVERFLOW,    /* an over-long or overrun line ended: discarded */
	LINE_RX_INVALID,     /* a line with an embedded NUL ended: discarded */
};

struct line_rx {
	char *buf;    /* caller-owned, cap bytes */
	size_t cap;   /* max line length is cap - 1 */
	size_t len;   /* bytes assembled; the line length after LINE_RX_LINE */
	uint8_t drop; /* LINE_RX_OVERFLOW/INVALID while discarding, else 0 */
	bool dirty;   /* current line holds a non-printable byte (garbage) */
	bool done;    /* last result was LINE_RX_LINE: restart on next byte */
};

void line_rx_init(struct line_rx *rx, char *buf, size_t cap);

/* Consume one byte. After LINE_RX_LINE, buf stays valid until the next call. */
enum line_rx_result line_rx_feed(struct line_rx *rx, uint8_t c);

/* Bytes were lost upstream through the end of the current line (the
 * producer already skipped its terminator): drop the partial line and
 * report LINE_RX_OVERFLOW. The next byte starts a new line. */
enum line_rx_result line_rx_overrun(struct line_rx *rx);
