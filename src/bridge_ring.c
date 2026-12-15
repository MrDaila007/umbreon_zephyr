/* bridge_ring.c — see bridge_ring.h. Pure C. */
#include "bridge_ring.h"

void bridge_ring_init(struct bridge_ring *r, uint8_t *buf, uint16_t size)
{
	r->buf = buf;
	r->size = size;
	r->head = 0;
	r->tail = 0;
	r->drops = 0;
}

bool bridge_ring_put(struct bridge_ring *r, uint8_t c)
{
	uint16_t next = (uint16_t)((r->head + 1) & (r->size - 1));

	if (next == r->tail) {
		r->drops++;
		return false;
	}
	r->buf[r->head] = c;
	BRIDGE_RING_BARRIER(); /* publish data before head */
	r->head = next;
	return true;
}

bool bridge_ring_empty(const struct bridge_ring *r)
{
	return r->head == r->tail;
}

uint16_t bridge_ring_used(const struct bridge_ring *r)
{
	return (uint16_t)((r->head - r->tail) & (r->size - 1));
}

const uint8_t *bridge_ring_peek(const struct bridge_ring *r, uint16_t *len)
{
	uint16_t t = r->tail;
	uint16_t h = r->head;

	*len = (h >= t) ? (uint16_t)(h - t) : (uint16_t)(r->size - t);
	return &r->buf[t];
}

void bridge_ring_pop(struct bridge_ring *r, uint16_t n)
{
	r->tail = (uint16_t)((r->tail + n) & (r->size - 1));
}
