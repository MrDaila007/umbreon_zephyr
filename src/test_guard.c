/*
 * test_guard.c — $TEST cancellation token and guarded actuator path (UMB-1)
 *
 * Contexts: test_guard_begin()/test_guard_cancel() run with control's
 * start_state_mutex held (any thread); writes, sleeps and end run on the
 * wifi_async test thread. guard_mutex serializes "check token + write" with
 * cancel; it is held only around one car_write_*() call, never across a
 * sleep. Flags are atomics so the read-only predicates need no lock.
 */

#include "test_guard.h"
#include "car.h"

#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>

static K_MUTEX_DEFINE(guard_mutex);
static K_SEM_DEFINE(cancel_sem, 0, 1);
static atomic_t epoch;     /* advanced by every cancel */
static atomic_t active;    /* the test thread owns the token */
static atomic_t cancelled; /* a stop source hit the running test */
static atomic_t committed; /* test passed its commit point (test_guard_commit) */
static const char *cancel_src; /* guard_mutex; string literal */

uint32_t test_guard_epoch(void)
{
	return (uint32_t)atomic_get(&epoch);
}

bool test_guard_begin(uint32_t queued_epoch)
{
	k_mutex_lock(&guard_mutex, K_FOREVER);
	bool ok = !atomic_get(&active) && (uint32_t)atomic_get(&epoch) == queued_epoch;
	if (ok) {
		atomic_set(&cancelled, 0);
		atomic_set(&committed, 0);
		cancel_src = NULL;
		k_sem_reset(&cancel_sem);
		atomic_set(&active, 1);
	}
	k_mutex_unlock(&guard_mutex);
	return ok;
}

void test_guard_cancel(const char *src)
{
	k_mutex_lock(&guard_mutex, K_FOREVER);
	atomic_inc(&epoch);
	if (atomic_get(&active) && !atomic_get(&cancelled)) {
		cancel_src = src;
		atomic_set(&cancelled, 1);
		k_sem_give(&cancel_sem); /* wake test_sleep_ms() now */
	}
	k_mutex_unlock(&guard_mutex);
}

const char *test_guard_end(void)
{
	k_mutex_lock(&guard_mutex, K_FOREVER);
	/* A cancel after the commit point still neutralized the car, but the
	 * test finished: it is not reported as cancelled. */
	const char *src = atomic_get(&cancelled) && !atomic_get(&committed) ? cancel_src : NULL;
	atomic_set(&active, 0);
	atomic_set(&cancelled, 0);
	atomic_set(&committed, 0);
	k_mutex_unlock(&guard_mutex);
	return src;
}

bool test_guard_commit(void)
{
	k_mutex_lock(&guard_mutex, K_FOREVER);
	bool ok = test_guard_running();
	if (ok) {
		atomic_set(&committed, 1);
	}
	k_mutex_unlock(&guard_mutex);
	return ok;
}

bool test_guard_active(void)
{
	return atomic_get(&active) != 0;
}

bool test_guard_running(void)
{
	return atomic_get(&active) != 0 && atomic_get(&cancelled) == 0;
}

bool test_sleep_ms(int32_t ms)
{
	if (!test_guard_running()) {
		return false;
	}
	(void)k_sem_take(&cancel_sem, K_MSEC(ms));
	return test_guard_running();
}

/* The write happens under guard_mutex only while the token is valid, so it
 * either completes before a concurrent cancel or is refused after it. */
#define GUARDED(call)                                                                              \
	do {                                                                                       \
		k_mutex_lock(&guard_mutex, K_FOREVER);                                             \
		bool ok_ = test_guard_running();                                                   \
		if (ok_) {                                                                         \
			call;                                                                      \
		}                                                                                  \
		k_mutex_unlock(&guard_mutex);                                                      \
		return ok_;                                                                        \
	} while (0)

bool test_write_esc_us(int us)
{
	GUARDED(car_write_esc_us(us));
}

bool test_write_steer(int value)
{
	GUARDED(car_write_steer(value));
}

bool test_write_speed(int value)
{
	GUARDED(car_write_speed(value));
}

bool test_write_speed_ms(float value)
{
	GUARDED(car_write_speed_ms(value));
}

bool test_pid_control(void)
{
	GUARDED(car_pid_control());
}
