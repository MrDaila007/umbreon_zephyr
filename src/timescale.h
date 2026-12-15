/*
 * timescale.h - control-period independent time quantities (UMB-64).
 *
 * The control period LMS is a setting (default 40 ms; the filter/decay constants are anchored at 80 ms). Everything that used
 * to be counted in control ticks is now defined in milliseconds (or as a
 * per-reference-period factor at TS_REF_LOOP_MS) and converted here with the
 * actual period, so changing LMS does not change wall-clock behaviour.
 * Pure functions, no Zephyr dependency: host-testable.
 */
#pragma once

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

/* Control period (the car's validated LMS) at which the per-tick constants were tuned. */
#define TS_REF_LOOP_MS 80
#define TS_MIN_LOOP_MS 10
#define TS_MAX_LOOP_MS 1000

/* Period guarded against 0/garbage so no caller can divide by zero. */
static inline int ts_safe_loop_ms(int loop_ms)
{
	if (loop_ms < TS_MIN_LOOP_MS) {
		return TS_MIN_LOOP_MS;
	}
	return loop_ms > TS_MAX_LOOP_MS ? TS_MAX_LOOP_MS : loop_ms;
}

/* ceil(ms / loop_ms); ms <= 0 gives 0 ticks. */
static inline int ts_ms_to_ticks(int ms, int loop_ms)
{
	if (ms <= 0) {
		return 0;
	}
	int lms = ts_safe_loop_ms(loop_ms);

	return (int)(((int64_t)ms + lms - 1) / lms);
}

/* "count of ticks strictly exceeds the threshold given in ms" (the same
 * `count > threshold` comparison the tick-counted code used). */
static inline bool ts_ticks_exceed_ms(int ticks, int thresh_ms, int loop_ms)
{
	return ticks > ts_ms_to_ticks(thresh_ms, loop_ms);
}

/* Per-tick factor with the same decay per second as `factor_at_ref` has at
 * TS_REF_LOOP_MS. */
static inline float ts_decay_per_tick(float factor_at_ref, int loop_ms)
{
	return powf(factor_at_ref, (float)ts_safe_loop_ms(loop_ms) / TS_REF_LOOP_MS);
}

/* Multiplier for a quantity accumulated once per tick, so that it grows at
 * the rate it had at TS_REF_LOOP_MS. */
static inline float ts_accum_scale(int loop_ms)
{
	return (float)ts_safe_loop_ms(loop_ms) / TS_REF_LOOP_MS;
}

/* EMA alpha for a filter stepped once per control tick of loop_ms, matching
 * `alpha_at_ref` per TS_REF_LOOP_MS: 1 - (1-a)^(loop_ms/ref). Uses the
 * nominal period (not a jittery measured dt) and is exactly alpha_at_ref at
 * the reference period. Always within (0, 1]. */
static inline float ts_ema_alpha(float alpha_at_ref, int loop_ms)
{
	int lms = ts_safe_loop_ms(loop_ms);

	if (lms == TS_REF_LOOP_MS) {
		return alpha_at_ref;
	}
	return 1.0f - powf(1.0f - alpha_at_ref, (float)lms / TS_REF_LOOP_MS);
}

/* One-time NVS migration: a threshold stored in ticks (schema < 15) becomes
 * ms = ticks * stored LMS, clamped to [0, hi_ms]. */
static inline int ts_migrate_ticks_to_ms(int ticks, int stored_loop_ms, int hi_ms)
{
	if (ticks <= 0) {
		return 0;
	}
	int64_t ms = (int64_t)ticks * ts_safe_loop_ms(stored_loop_ms);

	return ms > hi_ms ? hi_ms : (int)ms;
}
