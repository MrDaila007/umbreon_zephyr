/*
 * bridge_ring.h — single-producer/single-consumer byte ring (pure, no Zephyr)
 *
 * Used by the bench ESP flash bridge: the producer is a UART RX ISR, the
 * consumer is the bridge thread. head is written only by the producer, tail
 * only by the consumer; both are volatile 16-bit values and the data byte is
 * stored before head is published (compiler barrier supplied by the caller's
 * build via BRIDGE_RING_BARRIER, a no-op on the host). One slot stays unused:
 * a ring of `size` bytes holds size - 1.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifndef BRIDGE_RING_BARRIER
#define BRIDGE_RING_BARRIER() __asm__ volatile("" ::: "memory")
#endif

struct bridge_ring {
	uint8_t *buf;
	uint16_t size; /* power of two */
	volatile uint16_t head;
	volatile uint16_t tail;
	volatile uint32_t drops; /* bytes dropped because the ring was full */
};

void bridge_ring_init(struct bridge_ring *r, uint8_t *buf, uint16_t size);
/* Producer: false (and drops++) when full. */
bool bridge_ring_put(struct bridge_ring *r, uint8_t c);
bool bridge_ring_empty(const struct bridge_ring *r);
uint16_t bridge_ring_used(const struct bridge_ring *r);
/* Consumer: longest contiguous readable run (0 when empty); never wraps. */
const uint8_t *bridge_ring_peek(const struct bridge_ring *r, uint16_t *len);
/* Consumer: release n bytes returned by bridge_ring_peek(). */
void bridge_ring_pop(struct bridge_ring *r, uint16_t n);
