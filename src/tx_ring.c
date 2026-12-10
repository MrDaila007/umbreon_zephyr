/*
 * tx_ring.c — all-or-nothing enqueue for the WiFi UART TX rings
 *
 * Context: producer threads under wifi_cmd.c tx_mutex. No locking, no I/O.
 */

#include "tx_ring.h"

#include <string.h>

size_t tx_ring_free(const struct tx_ring *r)
{
	uint16_t h = r->head;
	uint16_t t = r->tail;

	return (t > h) ? (size_t)(t - h - 1) : (size_t)(r->size - h + t - 1);
}

bool tx_ring_put(struct tx_ring *r, const uint8_t *data, size_t len)
{
	if (len > tx_ring_free(r)) {
		return false;
	}

	size_t room = (size_t)(r->size - r->head);
	size_t first = len < room ? len : room;

	memcpy(&r->buf[r->head], data, first);
	memcpy(r->buf, data + first, len - first);
	r->head = (uint16_t)((r->head + len) % r->size);
	return true;
}

bool tx_ring_enqueue_all(struct tx_ring *ring, struct tx_ring *ovf,
			 const uint8_t *data, size_t len)
{
	if (ovf->head != ovf->tail) {
		return tx_ring_put(ovf, data, len);
	}

	size_t ring_free = tx_ring_free(ring);

	if (len > ring_free + tx_ring_free(ovf)) {
		return false;
	}

	size_t first = len < ring_free ? len : ring_free;

	(void)tx_ring_put(ring, data, first);
	(void)tx_ring_put(ovf, data + first, len - first);
	return true;
}
