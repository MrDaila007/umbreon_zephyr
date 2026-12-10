#pragma once

#include <stdbool.h>
#include <stdint.h>

/* ─── Diagnostic tests (9 WiFi-accessible tests) ─────────────────────────── */

/* Exact match against the test table (the only names ever queued). */
bool tests_name_valid(const char *name);

/* wifi_async thread. epoch: test_guard_epoch() recorded when queued. Starts
 * only via control_try_begin_test() (idle, no cutoff, no stop since queued),
 * else replies $NAK:busy. Any stop source cancels the test (test_guard.h). */
void tests_run_by_name(const char *name, uint32_t epoch);

/* True while a $TEST runs on the wifi_async thread (any thread may read). */
bool tests_is_active(void);
