/* Production src/bridge_ring.c: SPSC byte ring of the ESP flash bridge. */
#include <stdio.h>
#include <string.h>
#include "../src/bridge_ring.c"

static int failures;
#define CHECK(name, cond)                                                            \
	do {                                                                         \
		if (!(cond)) {                                                       \
			failures++;                                                  \
			printf("  FAIL  %s (line %d)\n", name, __LINE__);            \
		}                                                                    \
	} while (0)

#define SZ 8
static uint8_t store[SZ];
static struct bridge_ring r;

static void test_basic_and_full(void)
{
	uint16_t len;

	bridge_ring_init(&r, store, SZ);
	CHECK("empty", bridge_ring_empty(&r) && bridge_ring_used(&r) == 0);
	CHECK("peek empty", bridge_ring_peek(&r, &len) != NULL && len == 0);
	for (int i = 0; i < SZ - 1; i++) {
		CHECK("put", bridge_ring_put(&r, (uint8_t)(10 + i)));
	}
	CHECK("holds size-1", bridge_ring_used(&r) == SZ - 1);
	CHECK("full put drops", !bridge_ring_put(&r, 99));
	CHECK("drop counted", r.drops == 1);
	CHECK("full keeps data", bridge_ring_used(&r) == SZ - 1);
	const uint8_t *p = bridge_ring_peek(&r, &len);
	CHECK("peek whole", len == SZ - 1 && p[0] == 10 && p[SZ - 2] == 10 + SZ - 2);
	bridge_ring_pop(&r, len);
	CHECK("drained", bridge_ring_empty(&r));
	CHECK("put after drain", bridge_ring_put(&r, 1));
}

static void test_wrap(void)
{
	uint16_t len;

	bridge_ring_init(&r, store, SZ);
	/* Move head/tail to slot 6 so the next bytes wrap. */
	for (int i = 0; i < 6; i++) {
		bridge_ring_put(&r, 0);
	}
	bridge_ring_pop(&r, 6);
	for (int i = 0; i < 5; i++) {
		CHECK("put wrap", bridge_ring_put(&r, (uint8_t)(100 + i)));
	}
	CHECK("used across wrap", bridge_ring_used(&r) == 5);
	const uint8_t *p = bridge_ring_peek(&r, &len);
	CHECK("first run stops at end", len == 2 && p[0] == 100 && p[1] == 101);
	bridge_ring_pop(&r, 2);
	p = bridge_ring_peek(&r, &len);
	CHECK("second run from start", len == 3 && p[0] == 102 && p[2] == 104);
	bridge_ring_pop(&r, 3);
	CHECK("empty after wrap", bridge_ring_empty(&r) && r.drops == 0);
}

static void test_partial_pop_order(void)
{
	uint16_t len;

	bridge_ring_init(&r, store, SZ);
	for (int round = 0; round < 40; round++) { /* many wraps, FIFO order */
		bridge_ring_put(&r, (uint8_t)round);
		bridge_ring_put(&r, (uint8_t)(round + 100));
		const uint8_t *p = bridge_ring_peek(&r, &len);
		CHECK("order a", len >= 1 && p[0] == (uint8_t)round);
		bridge_ring_pop(&r, 1);
		p = bridge_ring_peek(&r, &len);
		CHECK("order b", len >= 1 && p[0] == (uint8_t)(round + 100));
		bridge_ring_pop(&r, 1);
	}
	CHECK("no drops", r.drops == 0 && bridge_ring_empty(&r));
}

int main(void)
{
	test_basic_and_full();
	test_wrap();
	test_partial_pop_order();
	if (failures) {
		printf("test_bridge_ring: %d FAILED\n", failures);
		return 1;
	}
	printf("test_bridge_ring: all passed\n");
	return 0;
}
