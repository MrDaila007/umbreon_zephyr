/* line_rx.c — see line_rx.h. No kernel, I/O or allocation (host-testable). */
#include "line_rx.h"

void line_rx_init(struct line_rx *rx, char *buf, size_t cap)
{
	rx->buf = buf;
	rx->cap = cap;
	rx->len = 0;
	rx->drop = 0;
	rx->dirty = false;
	rx->done = false;
	if (cap > 0) {
		buf[0] = '\0';
	}
}

static bool is_noise(uint8_t c)
{
	return (c < 0x20 && c != '\t') || c > 0x7E;
}

static enum line_rx_result end_line(struct line_rx *rx)
{
	if (rx->dirty && !rx->drop) {
		rx->drop = LINE_RX_INVALID;
	}
	rx->dirty = false;
	if (rx->drop) {
		enum line_rx_result r = (enum line_rx_result)rx->drop;

		rx->drop = 0;
		rx->len = 0;
		return r;
	}
	if (rx->len == 0) {
		return LINE_RX_PENDING; /* empty line, or the '\n' of "\r\n" */
	}
	rx->buf[rx->len] = '\0';
	rx->done = true;
	return LINE_RX_LINE;
}

enum line_rx_result line_rx_feed(struct line_rx *rx, uint8_t c)
{
	if (rx->done) {
		rx->done = false;
		rx->len = 0;
	}
	if (c == '\n' || c == '\r') {
		return end_line(rx);
	}

	enum line_rx_result r = LINE_RX_PENDING;

	if (c == '$' && (rx->drop || rx->dirty)) {
		/* Resync: the garbage/overflowed prefix is discarded and '$' starts
		 * a fresh line. Only an overflow is reported (once); noise is silent. */
		if (rx->drop == LINE_RX_OVERFLOW) {
			r = LINE_RX_OVERFLOW;
		}
		rx->drop = 0;
		rx->dirty = false;
		rx->len = 0;
	}
	if (rx->drop) {
		return LINE_RX_PENDING;
	}
	if (c == '\0') {
		rx->drop = LINE_RX_INVALID;
	} else if (rx->cap == 0 || rx->len >= rx->cap - 1) {
		rx->drop = LINE_RX_OVERFLOW;
	} else {
		if (is_noise(c)) {
			rx->dirty = true;
		}
		rx->buf[rx->len++] = (char)c;
	}
	return r;
}

enum line_rx_result line_rx_overrun(struct line_rx *rx)
{
	rx->len = 0;
	rx->drop = 0;
	rx->dirty = false;
	rx->done = false;
	return LINE_RX_OVERFLOW;
}
