#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* ─── Byte ring view for the UART TX path (one slot reserved) ────────────── */
/* Pure helpers: the caller snapshots head/tail, holds the producer lock, and
 * publishes the new head afterwards. The consumer (ISR) only advances tail. */
struct tx_ring {
	uint8_t *buf;
	uint16_t size;
	uint16_t head;
	uint16_t tail;
};

/* Free bytes in the ring. */
size_t tx_ring_free(const struct tx_ring *r);

/* Copy len bytes only if they all fit; otherwise leave the ring unchanged. */
bool tx_ring_put(struct tx_ring *r, const uint8_t *data, size_t len);

/* All-or-nothing enqueue across main ring and overflow ring.
 * While overflow holds data, new bytes go to overflow only (FIFO order).
 * Otherwise the main ring is filled first and the remainder spills over.
 * Returns false and leaves both heads unchanged when the message does not
 * fit completely. */
bool tx_ring_enqueue_all(struct tx_ring *ring, struct tx_ring *ovf,
			 const uint8_t *data, size_t len);
