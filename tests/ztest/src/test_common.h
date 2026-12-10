/*
 * test_common.h — Shared helpers for ztest unit tests
 *
 * Extracted copies of static inline functions from production code.
 * When source changes — update these or expose originals via #ifdef UNIT_TEST.
 */
#pragma once

#include <zephyr/kernel.h>
#include <zephyr/ztest.h>
#include <math.h>
#include <string.h>
#include <stdlib.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* ─── From tachometer.c:37-41 ─────────────────────────────────────────────── */
static inline uint32_t cyc_delta_us(uint32_t from_cyc, uint32_t to_cyc)
{
	uint32_t delta_cyc = to_cyc - from_cyc;
	return (uint32_t)k_cyc_to_us_floor64(delta_cyc);
}

/* ─── From car.c:49-52 ────────────────────────────────────────────────────── */
static inline int map_val(int x, int in_min, int in_max, int out_min, int out_max)
{
	return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}

/* ─── Speed formula from tachometer.c:100-101 (extracted, no atomics) ─────── */
static inline float speed_formula(float wheel_diam_m, int encoder_holes, uint32_t elapsed_us)
{
	if (elapsed_us == 0 || elapsed_us > 500000 || encoder_holes <= 0) {
		return 0.0f;
	}
	return ((float)M_PI * wheel_diam_m) / ((float)encoder_holes * ((float)elapsed_us / 1e6f));
}
