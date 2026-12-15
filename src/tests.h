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

/* First-boot ESC calibration (main thread, before control_init(), ~7 s).
 * Runs under the test_guard token: any stop source writes neutral at once,
 * no write follows it, CAL=1 is neither applied nor saved and
 * $T:CAL,phase=aborted is sent. Normal end sends $TDONE:cal. */
void tests_run_boot_calibration(void);
