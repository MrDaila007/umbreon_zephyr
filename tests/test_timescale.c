/* UMB-64: tick-counted quantities must behave the same in wall-clock time at
 * any control period LMS. Exercises the real src/timescale.h helpers that
 * control.c/car.c/imu.c/tachometer.c use. */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "../src/timescale.h"

#define CHECK(c) assert(c)

/* Mirror of control.c's counter: ticks until the trigger fires, as ms. */
static int fire_ms(int thresh_ms, int lms)
{
	int count = 0;

	for (;;) {
		count++;
		if (ts_ticks_exceed_ms(count, thresh_ms, lms)) {
			return count * lms;
		}
	}
}

static void ticks_cases(void)
{
	CHECK(ts_ms_to_ticks(320, 40) == 8);
	CHECK(ts_ms_to_ticks(320, 80) == 4);
	CHECK(ts_ms_to_ticks(2000, 40) == 50);
	CHECK(ts_ms_to_ticks(2000, 80) == 25);
	CHECK(ts_ms_to_ticks(321, 80) == 5); /* ceil */
	CHECK(ts_ms_to_ticks(0, 40) == 0 && ts_ms_to_ticks(-5, 40) == 0);
	/* never divides by zero / garbage period */
	CHECK(ts_ms_to_ticks(100, 0) == 10);
	CHECK(ts_ms_to_ticks(100, -7) == 10);
	CHECK(ts_ms_to_ticks(100, 100000) == 1);
}

static void stuck_stall_wallclock_cases(void)
{
	static const int thr[] = {320, 2000, 4000};

	for (size_t i = 0; i < 3; i++) {
		int t40 = fire_ms(thr[i], 40), t80 = fire_ms(thr[i], 80);

		/* tick-counted semantics unchanged at LMS 40: ticks+1 ticks */
		CHECK(t40 == (thr[i] / 40 + 1) * 40);
		/* same wall-clock time within one coarse period */
		CHECK(abs(t40 - t80) <= 80);
		CHECK(t80 >= thr[i] && t80 <= thr[i] + 2 * 80);
	}
}

static void lms_runtime_change_cases(void)
{
	int stk = 320;

	CHECK(ts_ms_to_ticks(stk, 40) == 8);
	CHECK(ts_ms_to_ticks(stk, 80) == 4); /* re-derived, setting untouched */
	CHECK(ts_ms_to_ticks(stk, 10) == 32);
}

static void decay_cases(void)
{
	CHECK(fabsf(ts_decay_per_tick(0.97f, 80) - 0.97f) < 1e-6f);
	/* decay after 960 ms is independent of the period */
	for (int lms = 10; lms <= 80; lms *= 2) {
		float v = 1.0f;
		int n = 960 / lms;

		for (int i = 0; i < n; i++) {
			v *= ts_decay_per_tick(0.97f, lms);
		}
		CHECK(fabsf(v - powf(0.97f, 12.0f)) < 1e-4f);
	}
	CHECK(fabsf(ts_accum_scale(80) - 1.0f) < 1e-6f);
	CHECK(fabsf(ts_accum_scale(160) - 2.0f) < 1e-6f);
	CHECK(fabsf(ts_accum_scale(40) - 0.5f) < 1e-6f);
}

static void ema_cases(void)
{
	/* exactly the old constants at LMS 80, no powf rounding, no jitter input */
	CHECK(ts_ema_alpha(0.7f, 80) == 0.7f);
	CHECK(ts_ema_alpha(0.3f, 80) == 0.3f);
	/* equal step response over 160 ms: 4 x 40 ms vs 2 x 80 ms */
	float a40 = ts_ema_alpha(0.7f, 40), a80 = ts_ema_alpha(0.7f, 80);
	float y40 = 0, y80 = 0;

	CHECK(a40 > 0.0f && a40 < a80);
	for (int i = 0; i < 4; i++) {
		y40 = a40 * 1.0f + (1 - a40) * y40;
	}
	for (int i = 0; i < 2; i++) {
		y80 = a80 * 1.0f + (1 - a80) * y80;
	}
	CHECK(fabsf(y40 - y80) < 1e-4f);
	/* slow loops: alpha stays in (0,1], tends to "take the new sample" */
	CHECK(ts_ema_alpha(0.7f, 1000) <= 1.0f && ts_ema_alpha(0.7f, 1000) > 0.99f);
	CHECK(ts_ema_alpha(0.7f, 0) > 0.0f); /* bad period is clamped */
}

static void migration_cases(void)
{
	CHECK(ts_migrate_ticks_to_ms(25, 80, 10000) == 2000);  /* the car */
	CHECK(ts_migrate_ticks_to_ms(50, 80, 20000) == 4000);
	CHECK(ts_migrate_ticks_to_ms(8, 40, 10000) == 320);    /* defaults */
	CHECK(ts_migrate_ticks_to_ms(50, 40, 20000) == 2000);
	CHECK(ts_migrate_ticks_to_ms(0, 80, 10000) == 0);
	CHECK(ts_migrate_ticks_to_ms(1000, 1000, 10000) == 10000); /* clamp */
	CHECK(ts_migrate_ticks_to_ms(5, 0, 10000) == 50);          /* bad LMS */
}

int main(void)
{
	ticks_cases();
	stuck_stall_wallclock_cases();
	lms_runtime_change_cases();
	decay_cases();
	ema_cases();
	migration_cases();
	puts("test_timescale: all passed");
	return 0;
}
