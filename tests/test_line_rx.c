/* Production src/line_rx.c: pure line assembler (UMB-9). */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "../src/line_rx.c"

#define CAP 512
static char buf[CAP];
static struct line_rx rx;
static char lines[16][CAP];
static int nlines, overflows, invalids;

static void reset(void)
{
	line_rx_init(&rx, buf, sizeof(buf));
	nlines = overflows = invalids = 0;
}
static void note(enum line_rx_result r)
{
	if (r == LINE_RX_LINE) {
		assert(strlen(rx.buf) == rx.len);
		assert(nlines < 16);
		strcpy(lines[nlines++], rx.buf);
	} else if (r == LINE_RX_OVERFLOW) {
		overflows++;
	} else if (r == LINE_RX_INVALID) {
		invalids++;
	}
}
static void feed(const char *s, size_t n)
{
	for (size_t i = 0; i < n; i++)
		note(line_rx_feed(&rx, (uint8_t)s[i]));
}
static void feeds(const char *s)
{
	feed(s, strlen(s));
}
static void fill(char *dst, char c, size_t n)
{
	memset(dst, c, n);
	dst[n] = '\0';
}

int main(void)
{
	static char big[2048];

	/* (A) 514-byte $SET line then $PING: one overflow, only $PING emitted. */
	reset();
	strcpy(big, "$SET:");
	fill(big + 5, 'F', 514 - 5 - 9); /* 514 bytes incl. \n */
	strcat(big, ",KP=4999\n$PING\n");
	assert(strlen(big) == 514 + 6);
	feeds(big);
	assert(overflows == 1 && nlines == 1 && !strcmp(lines[0], "$PING"));

	/* (B) 600 bytes without \n, $STOP, $PING: an overflowed (garbage) line
	 * resyncs at '$', so $STOP is not lost. */
	reset();
	fill(big, 'x', 600);
	strcat(big, "$STOP\n$PING\n");
	feeds(big);
	assert(overflows == 1 && nlines == 2 && !strcmp(lines[0], "$STOP") &&
	       !strcmp(lines[1], "$PING"));

	/* ESP boot noise (non-printable, < cap, no \n) then $STOP: resync at '$'. */
	reset();
	{
		static const char noise[] = "\x8f\xf3\x01r\xa9\x1b\xfe ets Jan\x7f\x92";
		feed(noise, sizeof(noise) - 1);
	}
	feeds("$STOP\n");
	assert(overflows == 0 && invalids == 0 && nlines == 1 && !strcmp(lines[0], "$STOP"));

	/* NUL garbage then $STOP: resync too (silently). */
	reset();
	feed("ab\0cd", 5);
	feeds("$STOP\n");
	assert(nlines == 1 && !strcmp(lines[0], "$STOP") && invalids == 0);

	/* Printable text that merely contains '$' is NOT split: an ESP log line such
	 * as "got $START" must never turn into a command. */
	reset();
	feeds("got $START from client\n");
	assert(nlines == 1 && !strcmp(lines[0], "got $START from client"));

	/* Noise flag is per line: a clean line after a noisy one keeps its '$'. */
	reset();
	feeds("\x90\x91\n");
	feeds("note $x\n");
	assert(nlines == 1 && !strcmp(lines[0], "note $x"));

	/* Overflowing line terminated, then $STOP: $STOP emitted. */
	reset();
	fill(big, 'y', 700);
	strcat(big, "\n$STOP\n");
	feeds(big);
	assert(overflows == 1 && nlines == 1 && !strcmp(lines[0], "$STOP"));

	/* Exact limit: len == cap-1 (511) accepted, len == cap (512) discarded. */
	reset();
	fill(big, 'a', CAP - 1);
	strcat(big, "\n");
	feeds(big);
	assert(nlines == 1 && strlen(lines[0]) == CAP - 1 && overflows == 0);
	reset();
	fill(big, 'b', CAP);
	strcat(big, "\n");
	feeds(big);
	assert(nlines == 0 && overflows == 1);
	/* Over-long line ended by \r\n: one overflow, the \n is an empty line. */
	reset();
	fill(big, 'c', CAP + 5);
	strcat(big, "\r\n$PING\r\n");
	feeds(big);
	assert(overflows == 1 && nlines == 1 && !strcmp(lines[0], "$PING"));

	/* CRLF, lone CR, empty lines, back-to-back lines in one feed. */
	reset();
	feeds("$STOP\r\n\r\n\n$PING\r$GET\n");
	assert(nlines == 3 && !strcmp(lines[0], "$STOP") && !strcmp(lines[1], "$PING") &&
	       !strcmp(lines[2], "$GET"));
	assert(overflows == 0 && invalids == 0);

	/* Split across many single-byte feeds; the buffer stays valid until the next byte. */
	reset();
	const char *msg = "$SET:KP=1\n$PING\n";
	for (const char *p = msg; *p; p++) {
		enum line_rx_result r = line_rx_feed(&rx, (uint8_t)*p);
		note(r);
		if (r == LINE_RX_LINE && nlines == 1)
			assert(!strcmp(rx.buf, "$SET:KP=1") && rx.len == 9);
	}
	assert(nlines == 2 && !strcmp(lines[1], "$PING"));

	/* Embedded NUL: whole line invalid, next line fine. A NUL before '$' is
	 * garbage that resyncs at '$' (silently), so "\0$PING" yields $PING. */
	reset();
	feed("$ST\0OP\n\0$PING\n$PING\n", 20);
	assert(invalids == 1 && nlines == 2 && !strcmp(lines[0], "$PING") &&
	       !strcmp(lines[1], "$PING"));
	/* NUL after the line already overflowed reports overflow, once. */
	reset();
	fill(big, 'd', CAP + 1);
	feeds(big);
	feed("\0\n", 2);
	assert(overflows == 1 && invalids == 0);

	/* Upstream overrun drops the partial line; the next byte starts fresh. */
	reset();
	feeds("$SET:KP=");
	note(line_rx_overrun(&rx));
	feeds("$STOP\n");
	assert(overflows == 1 && nlines == 1 && !strcmp(lines[0], "$STOP"));
	reset();
	fill(big, 'e', CAP + 3); /* overrun while already discarding: still once */
	feeds(big);
	note(line_rx_overrun(&rx));
	feeds("$PING\n");
	assert(overflows == 1 && nlines == 1 && !strcmp(lines[0], "$PING"));

	/* Degenerate capacity: every non-empty line overflows. */
	char one[1];
	line_rx_init(&rx, one, sizeof(one));
	nlines = overflows = 0;
	feeds("x\n\n");
	assert(overflows == 1 && nlines == 0);

	puts("PASS production line_rx: overflow A/B, exact limit 511/512, CRLF/CR/empty, "
	     "back-to-back, split feeds, NUL, upstream overrun");
	return 0;
}
