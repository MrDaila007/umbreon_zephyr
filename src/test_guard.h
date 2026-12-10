#pragma once

#include <stdbool.h>
#include <stdint.h>

/* ─── $TEST cancellation token + guarded actuator path (UMB-1) ────────────── */
/*
 * Tests run on the wifi_async thread and must obey every stop source.
 *
 * - Every neutralization in control.c (control_cmd_stop for all sources,
 *   battery cutoff, ToF recovery start, manual-drive timeout, $DRVOFF, ...)
 *   calls test_guard_cancel() under control's start_state_mutex BEFORE it
 *   writes neutral. Lock order: start_state_mutex -> guard mutex -> car layer.
 * - Test actuator writes take only the guard mutex and are refused once the
 *   running test is cancelled, so no test write can land after
 *   test_guard_cancel() has returned. The guard mutex is never held across
 *   a sleep.
 * - test_sleep_ms() wakes immediately on cancel.
 * - The epoch advances on every cancel (also with no test running): a test
 *   queued before a stop cannot start after it.
 */

/* Current epoch; record it when a test is queued. */
uint32_t test_guard_epoch(void);

/* Claim the token for a new test. Fails while a test is active or when the
 * epoch changed since it was recorded. Called by control_try_begin_test()
 * with start_state_mutex held. */
bool test_guard_begin(uint32_t epoch);

/* Any thread; src is a string literal naming the stop source. The first
 * cancel of a running test wins the src. */
void test_guard_cancel(const char *src);

/* Test thread: release the token. Returns the cancel source, or NULL when
 * the test was not cancelled. */
const char *test_guard_end(void);

/* Test thread: atomic commit point for an irreversible step (e.g. persisting
 * CAL=1). False if a stop already cancelled the test (do nothing). True marks
 * the test committed: a later cancel still writes neutral and refuses further
 * writes, but the test finishes and test_guard_end() does not report it as
 * cancelled. guard_mutex is not held afterwards, so a following flash save
 * cannot stall a stop source. */
bool test_guard_commit(void);
/* After a post-commit cancel test_guard_running() is false while active stays
 * set during the save, the same as the existing cancelled state. */

/* A test owns the token (it may be unwinding after a cancel). */
bool test_guard_active(void);
/* A test owns the token and was not cancelled: blocks motion-mode entry. */
bool test_guard_running(void);

/* Test thread: sleep up to ms; false (immediately) once cancelled. */
bool test_sleep_ms(int32_t ms);

/* Test thread actuator writes; false (and no write) once cancelled. */
bool test_write_esc_us(int us);
bool test_write_steer(int value);
bool test_write_speed(int value);
bool test_write_speed_ms(float value);
bool test_pid_control(void);
