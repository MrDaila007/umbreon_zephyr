/*
 * tests.c — 8 diagnostic/calibration tests accessible via WiFi ($TEST:<name>)
 *
 * Ported from Umbreon_roborace.ino: wifi_test_lidar(), wifi_test_servo(), etc.
 *
 * Tests run on the wifi_async thread. Every actuator write and every sleep
 * goes through test_guard (UMB-1): a stop source cancels the running test,
 * further writes are refused and the cancellable sleep returns at once, so
 * each test exits on its next write/sleep and never re-drives the ESC.
 */

#include "tests.h"
#include "settings.h"
#include "timescale.h"
#include "car.h"
#include "tachometer.h"
#include "sensors.h"
#include "imu.h"
#include "wifi_cmd.h"
#include "control.h"
#include "display.h"
#include "debug_trace.h"
#include "test_guard.h"
#include "buzzer.h"

#include <zephyr/kernel.h>
#include <zephyr/sys/util.h>
#include <zephyr/logging/log.h>
#include <string.h>
#include <math.h>
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

LOG_MODULE_REGISTER(tests, LOG_LEVEL_INF);

/* One step of the speed PID measurement (same source/filter/stale rule as
 * car_pid_control()) for the tuning tests: they must identify the plant as
 * the PID sees it. `dc` is the pulse count since the previous sample. */
static float pid_measure_step(const struct car_settings *cfg, uint32_t dc,
			      float dt, float prev_filtered,
			      uint32_t *implausible_ticks)
{
	float raw = 0.0f;
	float filtered;
	uint32_t stale_us = 500000U;
	bool use_counts = !IS_ENABLED(CONFIG_APP_CONTROL_INSTANT_TACHOMETER);

	if (IS_ENABLED(CONFIG_APP_CONTROL_INSTANT_TACHOMETER)) {
		if (taho_peek_pid_speed(&raw)) {
			*implausible_ticks = 0;
		} else if (*implausible_ticks <
			   (uint32_t)ts_ms_to_ticks(TAHO_PID_HOLD_MS, cfg->loop_ms)) {
			(*implausible_ticks)++;
			raw = prev_filtered; /* implausible: hold briefly */
		} else {
			use_counts = true; /* sustained: per-tick count */
		}
		stale_us = TAHO_PID_STALE_US;
	}
	if (use_counts && cfg->encoder_holes > 0) {
		raw = (dc / (float)cfg->encoder_holes) *
		      ((float)M_PI * cfg->wheel_diam_m) / dt;
	}
	float a = ts_ema_alpha(0.7f, cfg->loop_ms);

	filtered = a * raw + (1.0f - a) * prev_filtered;
	return taho_time_since_last_us() > stale_us ? 0.0f : filtered;
}

/* ─── Cancellation ────────────────────────────────────────────────────────── */
/* Each test returns as soon as a guarded write or sleep reports a cancel; the
 * stop source has already written neutral. Tests never feed the watchdog:
 * the control thread keeps ticking (idle) while a test runs (UMB-3). */

bool tests_is_active(void)
{
	return test_guard_active();
}

/* ─── Test: lidar (sensors) ───────────────────────────────────────────────── */

static void test_lidar(void)
{
	int64_t start = k_uptime_get();
	while ((k_uptime_get() - start) < 5000) {
		int s[SENSOR_COUNT];
		sensors_get_distances(s);
		wifi_cmd_printf("$T:LIDAR"
				",HL=%d,L=%d,FL=%d,FR=%d,R=%d,HR=%d\n",
				s[IDX_HARD_LEFT], s[IDX_LEFT], s[IDX_FRONT_LEFT],
				s[IDX_FRONT_RIGHT], s[IDX_RIGHT], s[IDX_HARD_RIGHT]);
		if (!test_sleep_ms(100))
			return;
	}
	wifi_cmd_send("$TDONE:lidar\n");
}

/* ─── Test: servo ─────────────────────────────────────────────────────────── */

static void test_servo(void)
{
	static const struct {
		const char *phase;
		int steer;
		int ms;
	} steps[] = {{"left", -1000, 800}, {"right", 1000, 800}, {"center", 0, 400}};

	for (size_t i = 0; i < ARRAY_SIZE(steps); i++) {
		wifi_cmd_printf("$T:SERVO,phase=%s\n", steps[i].phase);
		if (!test_write_steer(steps[i].steer) || !test_sleep_ms(steps[i].ms))
			return;
	}

	wifi_cmd_send("$T:SERVO,phase=sweep\n");
	for (int i = -100; i <= 100; i++) {
		if (!test_write_steer(i * 10) || !test_sleep_ms(8))
			return;
	}
	for (int i = 100; i >= -100; i--) {
		if (!test_write_steer(i * 10) || !test_sleep_ms(8))
			return;
	}
	if (!test_write_steer(0))
		return;
	wifi_cmd_send("$TDONE:servo\n");
}

/* ─── Test: taho ──────────────────────────────────────────────────────────── */

static void test_taho(void)
{
	taho_reset();
	int64_t start = k_uptime_get();
	while ((k_uptime_get() - start) < 5000) {
		uint32_t cnt = taho_get_count();
		bool stopped = taho_time_since_last_us() > 500000;
		float speed_ms = stopped ? 0.0f : taho_get_speed();

		wifi_cmd_printf("$T:TAHO,pulses=%u,speed=%.2f,state=%s\n",
				cnt, (double)speed_ms,
				stopped ? "stopped" : "spinning");
		if (!test_sleep_ms(150))
			return;
	}
	wifi_cmd_send("$TDONE:taho\n");
}

/* ─── Test: esc ───────────────────────────────────────────────────────────── */

static void test_esc(void)
{
	struct car_settings cfg;
	settings_get_copy(&cfg);
	wifi_cmd_send("$T:ESC,phase=arm\n");
	if (!test_write_speed(0) || !test_sleep_ms(2000))
		return;

	taho_reset();

	wifi_cmd_send("$T:ESC,phase=run\n");
	if (!test_write_esc_us(cfg.min_speed))
		return;

	int64_t esc_start = k_uptime_get();
	while ((k_uptime_get() - esc_start) < 2000) {
		uint32_t cnt = taho_get_count();
		bool stopped = taho_time_since_last_us() > 500000;
		float speed_ms = stopped ? 0.0f : taho_get_speed();
		float revs = (float)cnt / (float)cfg.encoder_holes;

		wifi_cmd_printf("$T:ESC,pulses=%u,revs=%.1f,speed=%.2f\n",
				cnt, (double)revs, (double)speed_ms);
		if (!test_sleep_ms(100))
			return;
	}

	if (!test_write_speed(0) || !test_sleep_ms(500))
		return;

	uint32_t final_cnt = taho_get_count();
	wifi_cmd_printf("$T:ESC,phase=done,total_pulses=%u,total_revs=%.1f\n",
			final_cnt,
			(double)((float)final_cnt / cfg.encoder_holes));
	wifi_cmd_send("$TDONE:esc\n");
}

/* ─── Test: speed (PID) ───────────────────────────────────────────────────── */

static void test_speed(void)
{
	float target = 1.5f;

	wifi_cmd_send("$T:SPEED,phase=arm\n");
	if (!test_write_speed(0) || !test_sleep_ms(2000))
		return;

	/* test_write_speed(0) above already reset the PID state. */
	taho_reset();

	wifi_cmd_send("$T:SPEED,phase=run\n");
	if (!test_write_speed_ms(target))
		return;
	int64_t prev_ms = k_uptime_get();
	int64_t start = k_uptime_get();

	while ((k_uptime_get() - start) < 10000) {
		int64_t now_ms = k_uptime_get();
		if (now_ms - prev_ms < 80) {
			if (!test_sleep_ms(10))
				return;
			continue;
		}
		prev_ms = now_ms;

		if (!test_pid_control())
			return;

		wifi_cmd_printf("$T:SPEED,target=%.2f,actual=%.2f\n",
				(double)target, (double)taho_get_speed());
	}

	if (!test_write_speed(0) || !test_write_speed_ms(0))
		return;
	wifi_cmd_send("$TDONE:speed\n");
}

/* ─── Test: autotune (relay method) ───────────────────────────────────────── */

static void test_autotune(void)
{
	struct car_settings cfg;
	settings_get_copy(&cfg);
	const float TARGET = 1.5f;
	const int RELAY_D = 20;
	const float HYST = 0.10f;
	const int BASE_ESC = cfg.min_speed + 20;
	const int SKIP_HALF = 4;
	const int NEED_HALF = 12;
	const int64_t TIMEOUT = 40000;

	wifi_cmd_send("$T:TUNE,phase=arm\n");
	if (!test_write_speed(0) || !test_sleep_ms(2000))
		return;
	taho_reset();

	wifi_cmd_send("$T:TUNE,phase=relay\n");

	bool relay_high = true;
	float filtered = 0;
	uint32_t implausible_ticks = 0;
	float speed_peak = 0, speed_trough = 999.0f;
	uint32_t prev_cnt = 0;
	int64_t prev_ms = k_uptime_get();
	int64_t start_ms = prev_ms;
	int half_cycle = 0;

	const int MAXM = 16;
	float meas_peaks[MAXM], meas_troughs[MAXM];
	int64_t sw_times[MAXM * 2];
	int np = 0, nt = 0, nsw = 0;

	int esc_val = CLAMP(BASE_ESC + RELAY_D, NEUTRAL_SPEED, cfg.max_speed);
	if (!test_write_esc_us(esc_val))
		return;

	while (k_uptime_get() - start_ms < TIMEOUT) {
		int64_t now = k_uptime_get();
		if (now - prev_ms < 80) {
			if (!test_sleep_ms(10))
				return;
			continue;
		}
		float dt = (now - prev_ms) / 1000.0f;
		prev_ms = now;

		uint32_t cnt = taho_get_count();
		uint32_t dc = cnt - prev_cnt;
		prev_cnt = cnt;
		filtered = pid_measure_step(&cfg, dc, dt, filtered,
				    &implausible_ticks);  /* match PID */

		if (filtered > speed_peak)   speed_peak = filtered;
		if (filtered < speed_trough) speed_trough = filtered;

		float spd_err = filtered - TARGET;

		if (relay_high && spd_err > HYST) {
			relay_high = false;
			if (half_cycle >= SKIP_HALF && nt < MAXM)
				meas_troughs[nt++] = speed_trough;
			if (half_cycle >= SKIP_HALF && nsw < MAXM * 2)
				sw_times[nsw++] = now;
			half_cycle++;
			speed_peak = filtered;
			speed_trough = 999.0f;
		} else if (!relay_high && spd_err < -HYST) {
			relay_high = true;
			if (half_cycle >= SKIP_HALF && np < MAXM)
				meas_peaks[np++] = speed_peak;
			if (half_cycle >= SKIP_HALF && nsw < MAXM * 2)
				sw_times[nsw++] = now;
			half_cycle++;
			speed_trough = filtered;
			speed_peak = 0;
		}

		esc_val = relay_high ? (BASE_ESC + RELAY_D) : (BASE_ESC - RELAY_D);
		esc_val = CLAMP(esc_val, NEUTRAL_SPEED, cfg.max_speed);
		if (!test_write_esc_us(esc_val))
			return;

		wifi_cmd_printf("$T:TUNE,speed=%.2f,relay=%d,half=%d\n",
				(double)filtered, relay_high ? 1 : 0, half_cycle);

		if (half_cycle >= SKIP_HALF + NEED_HALF) break;
	}

	if (!test_write_speed(0) || !test_sleep_ms(500))
		return;

	if (np < 2 || nt < 2 || nsw < 4) {
		wifi_cmd_send("$T:TUNE,phase=error,msg=not_enough_data\n");
		wifi_cmd_send("$TDONE:autotune\n");
		return;
	}

	float avg_peak = 0, avg_trough = 0;
	for (int i = 0; i < np; i++) avg_peak += meas_peaks[i];
	for (int i = 0; i < nt; i++) avg_trough += meas_troughs[i];
	avg_peak /= np;
	avg_trough /= nt;
	float amplitude = (avg_peak - avg_trough) / 2.0f;
	if (amplitude < 0.01f) {
		wifi_cmd_send("$T:TUNE,phase=error,msg=no_oscillation\n");
		wifi_cmd_send("$TDONE:autotune\n");
		return;
	}

	float sum_period = 0;
	int n_periods = 0;
	for (int i = 0; i + 2 < nsw; i++) {
		sum_period += (sw_times[i + 2] - sw_times[i]) / 1000.0f;
		n_periods++;
	}
	float Tu = (n_periods > 0) ? sum_period / n_periods : 1.0f;
	float Ku = 4.0f * RELAY_D / (3.14159f * amplitude);

	wifi_cmd_printf("$TR:TUNE,Ku=%.2f,Tu=%.3f,amp=%.3f\n",
			(double)Ku, (double)Tu, (double)amplitude);

	/* Ziegler-Nichols */
	float zn_kP = 0.6f * Ku;
	float zn_kI = zn_kP / (0.5f * Tu);
	float zn_kD = zn_kP * Tu / 8.0f;
	wifi_cmd_printf("$TR:ZN,KP=%.2f,KI=%.2f,KD=%.3f\n",
			(double)zn_kP, (double)zn_kI, (double)zn_kD);

	/* Tyreus-Luyben */
	float tl_kP = Ku / 2.2f;
	float tl_kI = tl_kP / (2.2f * Tu);
	float tl_kD = tl_kP * Tu / 6.3f;
	wifi_cmd_printf("$TR:TL,KP=%.2f,KI=%.2f,KD=%.3f\n",
			(double)tl_kP, (double)tl_kI, (double)tl_kD);

	/* PI only */
	float pi_kP = 0.45f * Ku;
	float pi_kI = pi_kP / (0.83f * Tu);
	wifi_cmd_printf("$TR:PI,KP=%.2f,KI=%.2f,KD=0.000\n",
			(double)pi_kP, (double)pi_kI);

	wifi_cmd_send("$TDONE:autotune\n");
}

/* ─── Test: pidtune (step-response FOPDT identification) ──────────────────── */
/*
 * Step-response PID tuning for low-speed operation (0.1–0.5 m/s).
 * Applies open-loop ESC steps while steering reactively to avoid walls.
 * Fits FOPDT model at each operating point; Lambda/IMC tuning produces
 * conservative coefficients that won't "kick" at low speed.
 *
 * Protocol:
 *   $T:PTUNE,phase=arm
 *   $T:PTUNE,phase=step,n=1/5,esc=1530
 *   $T:PTUNE,n=1,v=0.12,t=0.55          (real-time speed samples)
 *   $TR:PTUNE,n=1,K=0.00230,L=0.30,tau=0.85,ss=0.45
 *   ...
 *   $TR:PTUNE,best=1,K=...,L=...,tau=...  (best ≈ step nearest 0.4 m/s ss, else lowest ss)
 *   $TR:IMC,KP=...,KI=...,KD=...,lambda=...
 *   $TR:PI,KP=...,KI=...,KD=0.0000
 *   $TR:PTUNE,ff_esc=1520
 *   $TDONE:pidtune
 */

#define PTUNE_MAX_STEPS     8
#define PTUNE_MAX_SAMPLES   60   /* 3 s @ 50 ms */
#define PTUNE_SAMPLE_MS     50
#define PTUNE_STEP_MS       3000 /* drive duration per step */
#define PTUNE_SETTLE_MS     1500 /* wait after stop */
#define PTUNE_NOISE_THRESH  0.03f
#define PTUNE_MAX_SPEED     0.50f /* abort step if exceeded */

/* Reactive steering for pidtune — keeps car away from walls. False once
 * the test is cancelled. */
static bool ptune_steer(void)
{
	struct car_settings cfg;
	settings_get_copy(&cfg);
	int s[SENSOR_COUNT];
	sensors_get_distances(s);

	int diff;
	if (s[IDX_LEFT] > cfg.side_open_dist &&
	    s[IDX_RIGHT] > cfg.side_open_dist) {
		diff = 0;
	} else {
		diff = s[IDX_RIGHT] - s[IDX_LEFT];
	}

	diff += (int)((s[IDX_HARD_RIGHT] - s[IDX_HARD_LEFT]) * 0.25f);

	/* Front obstacle — steer hard away */
	if (s[IDX_FRONT_LEFT] < cfg.front_obstacle_dist)
		diff += cfg.front_obstacle_dist - s[IDX_FRONT_LEFT];
	if (s[IDX_FRONT_RIGHT] < cfg.front_obstacle_dist)
		diff -= cfg.front_obstacle_dist - s[IDX_FRONT_RIGHT];

	int steer = (int)(diff * cfg.coe_clear);
	return test_write_steer(steer);
}

static void test_pidtune(void)
{
	struct car_settings cfg;
	settings_get_copy(&cfg);
	const int N_STEPS = 5;

	wifi_cmd_send("$T:PTUNE,phase=arm\n");
	if (!test_write_speed(0) || !test_write_steer(0) || !test_sleep_ms(2000))
		return;
	taho_reset();

	/* ESC values: N steps within the low-speed region.
	 * We cap the range so steady-state stays ≤ 0.5 m/s.
	 * Use min_speed … min_speed + 60 µs (typically covers 0–0.5 m/s). */
	int esc_vals[PTUNE_MAX_STEPS];
	int esc_lo  = cfg.min_speed;
	int esc_hi  = cfg.min_speed + 60;
	if (esc_hi > cfg.max_speed) esc_hi = cfg.max_speed;
	for (int i = 0; i < N_STEPS; i++) {
		esc_vals[i] = esc_lo + (i * (esc_hi - esc_lo)) / (N_STEPS - 1);
	}

	/* Per-step FOPDT results */
	float step_K[PTUNE_MAX_STEPS];
	float step_L[PTUNE_MAX_STEPS];
	float step_tau[PTUNE_MAX_STEPS];
	float step_ss[PTUNE_MAX_STEPS];
	int   step_esc[PTUNE_MAX_STEPS];
	int   nv = 0; /* valid count */

	float samples[PTUNE_MAX_SAMPLES];

	for (int si = 0; si < N_STEPS; si++) {
		int esc = esc_vals[si];

		wifi_cmd_printf("$T:PTUNE,phase=step,n=%d/%d,esc=%d\n",
				si + 1, N_STEPS, esc);

		/* Full stop between steps */
		if (!test_write_esc_us(NEUTRAL_SPEED) || !test_write_steer(0))
			return;
		taho_reset();
		if (!test_sleep_ms(PTUNE_SETTLE_MS))
			return;

		/* Apply ESC step */
		uint32_t prev_cnt = taho_get_count();
		float filtered = 0;
		uint32_t implausible_ticks = 0;
		int ns = 0;
		int64_t t0 = k_uptime_get();
		int64_t prev_t = t0;
		bool speed_cut = false;

		if (!test_write_esc_us(esc))
			return;

		while ((k_uptime_get() - t0) < PTUNE_STEP_MS &&
		       ns < PTUNE_MAX_SAMPLES) {

			/* Reactive wall-avoidance steering */
			if (!ptune_steer())
				return;

			int64_t now = k_uptime_get();
			if (now - prev_t < PTUNE_SAMPLE_MS) {
				if (!test_sleep_ms(5))
					return;
				continue;
			}
			float dt = (now - prev_t) / 1000.0f;
			prev_t = now;

			uint32_t cnt = taho_get_count();
			uint32_t dc = cnt - prev_cnt;
			prev_cnt = cnt;
			filtered = pid_measure_step(&cfg, dc, dt, filtered,
					    &implausible_ticks);

			/* Safety: abort step if speed exceeds limit */
			if (filtered > PTUNE_MAX_SPEED) {
				speed_cut = true;
				break;
			}

			samples[ns++] = filtered;

			wifi_cmd_printf("$T:PTUNE,n=%d,v=%.3f,t=%.2f\n",
					si + 1, (double)filtered,
					(double)((now - t0) / 1000.0f));
		}

		if (!test_write_esc_us(NEUTRAL_SPEED) || !test_write_steer(0))
			return;

		if (speed_cut) {
			wifi_cmd_printf("$T:PTUNE,step_cut,n=%d,v=%.2f\n",
					si + 1, (double)filtered);
			/* Skip this and all higher ESC steps */
			break;
		}

		if (ns < 10) {
			wifi_cmd_printf("$T:PTUNE,step_skip,n=%d,samples=%d\n",
					si + 1, ns);
			continue;
		}

		/* --- Steady-state: mean of last 25% of samples --- */
		int i0 = ns * 3 / 4;
		float ss = 0;
		for (int i = i0; i < ns; i++) ss += samples[i];
		ss /= (ns - i0);

		if (ss < PTUNE_NOISE_THRESH) {
			wifi_cmd_printf("$T:PTUNE,step_skip,n=%d,no_motion\n",
					si + 1);
			continue;
		}

		/* --- Dead time L: first sample above threshold --- */
		float L = 0;
		for (int i = 0; i < ns; i++) {
			if (samples[i] > PTUNE_NOISE_THRESH) {
				L = i * (PTUNE_SAMPLE_MS / 1000.0f);
				break;
			}
		}

		/* --- Time constant tau: L → 63.2 % of ss --- */
		float tgt63 = 0.632f * ss;
		float tau = 0.5f; /* fallback */
		for (int i = 0; i < ns; i++) {
			float t = i * (PTUNE_SAMPLE_MS / 1000.0f);
			if (t > L && samples[i] >= tgt63) {
				tau = t - L;
				if (tau < 0.05f) tau = 0.05f;
				break;
			}
		}

		/* --- Process gain K = Δspeed / ΔESC (in (m/s) / µs) --- */
		float d = (float)(esc - NEUTRAL_SPEED);
		float K = ss / d;

		step_K[nv]   = K;
		step_L[nv]   = L;
		step_tau[nv] = tau;
		step_ss[nv]  = ss;
		step_esc[nv] = esc;
		nv++;

		wifi_cmd_printf("$TR:PTUNE,n=%d,K=%.5f,L=%.3f,tau=%.3f,ss=%.3f\n",
				si + 1, (double)K, (double)L, (double)tau,
				(double)ss);
	}

	if (!test_write_speed(0) || !test_write_steer(0) || !test_sleep_ms(500))
		return;

	if (nv < 1) {
		wifi_cmd_send("$T:PTUNE,phase=error,msg=no_valid_steps\n");
		wifi_cmd_send("$TDONE:pidtune\n");
		return;
	}

	/* Prefer a valid step whose steady-state is in the usual cruise band
	 * (~0.3–0.5 m/s) so IMC/PI matches real driving.  Fallback: lowest ss. */
#define PTUNE_SS_TARGET   0.40f
#define PTUNE_SS_BAND_LO  0.22f
#define PTUNE_SS_BAND_HI  0.55f

	int best = 0;
	bool in_band = false;
	float best_dist = 1e9f;
	for (int i = 0; i < nv; i++) {
		float ss = step_ss[i];
		if (ss >= PTUNE_SS_BAND_LO && ss <= PTUNE_SS_BAND_HI) {
			float d = fabsf(ss - PTUNE_SS_TARGET);
			if (!in_band || d < best_dist) {
				in_band = true;
				best_dist = d;
				best = i;
			}
		}
	}
	if (!in_band) {
		for (int i = 1; i < nv; i++) {
			if (step_ss[i] < step_ss[best]) {
				best = i;
			}
		}
	}

	float K   = step_K[best];
	float L   = step_L[best];
	float tau = step_tau[best];

	wifi_cmd_printf("$TR:PTUNE,best=%d,K=%.5f,L=%.3f,tau=%.3f\n",
			best + 1, (double)K, (double)L, (double)tau);

	/* Lambda / IMC tuning — conservative, minimal overshoot */
	float lambda = fmaxf(tau, 3.0f * L);
	if (lambda < 0.3f) lambda = 0.3f;

	float kP = tau / (K * (lambda + L));
	float kI = kP / tau;
	float kD = kP * L / 2.0f;

	wifi_cmd_printf("$TR:IMC,KP=%.2f,KI=%.2f,KD=%.4f,lambda=%.3f\n",
			(double)kP, (double)kI, (double)kD, (double)lambda);

	/* PI-only variant — safest for low speed */
	float pi_kP = 0.8f * kP;
	float pi_kI = pi_kP / tau;

	wifi_cmd_printf("$TR:PI,KP=%.2f,KI=%.2f,KD=0.0000\n",
			(double)pi_kP, (double)pi_kI);

	/* Feedforward reference: lowest ESC that produced motion */
	wifi_cmd_printf("$TR:PTUNE,ff_esc=%d\n", step_esc[0]);

	wifi_cmd_send("$TDONE:pidtune\n");
}

/* ─── Test: reactive steering ─────────────────────────────────────────────── */

static void test_reactive(void)
{
	struct car_settings cfg;
	settings_get_copy(&cfg);
	const int CLOSE_DIST = cfg.front_obstacle_dist;
	const int FAR_DIST = 3000;

	int64_t start = k_uptime_get();
	while ((k_uptime_get() - start) < 30000) {
		int s[SENSOR_COUNT];
		sensors_get_distances(s);

		int L  = s[IDX_LEFT],  FL = s[IDX_FRONT_LEFT];
		int FR = s[IDX_FRONT_RIGHT], R = s[IDX_RIGHT];
		float diff = (float)(R - L);
		if (FL < CLOSE_DIST) diff += (float)(CLOSE_DIST - FL);
		if (FR < CLOSE_DIST) diff -= (float)(CLOSE_DIST - FR);
		diff += (float)(s[IDX_HARD_RIGHT] - s[IDX_HARD_LEFT]) * 0.3f;

		float steer_f = CLAMP(diff / (float)FAR_DIST, -1.0f, 1.0f);
		int steer_val = (int)(steer_f * 1000.0f);
		if (!test_write_steer(steer_val))
			return;

		wifi_cmd_printf("$T:REACT,L=%d,FL=%d,FR=%d,R=%d,steer=%d\n",
				L, FL, FR, R, steer_val);
		if (!test_sleep_ms(50))
			return;
	}

	if (!test_write_steer(0))
		return;
	wifi_cmd_send("$TDONE:reactive\n");
}

/* ─── Test: calibration ───────────────────────────────────────────────────── */

/* ESC calibration max → min → neutral, shared by $TEST:cal and the first-boot
 * path (tests_run_boot_calibration). Caller owns the test_guard token, so a
 * stop source cancels it: the stop writes neutral under control's mutex, every
 * further write here is refused, an interrupted run saves nothing and
 * restores CAL, and $T:CAL,phase=aborted is reported (no $TDONE). */
static void test_cal(void)
{
	static const struct {
		const char *phase;
		int us;
		int ms;
	} steps[] = {
		{"esc_max", 2000, 3000},
		{"esc_min", 1000, 3000},
		{"esc_neutral", NEUTRAL_SPEED, 1000},
	};
	struct car_settings cfg;
	settings_get_copy(&cfg);

	settings_apply("CAL=0");
	for (size_t i = 0; i < ARRAY_SIZE(steps); i++) {
		wifi_cmd_printf("$T:CAL,phase=%s\n", steps[i].phase);
		if (!test_write_esc_us(steps[i].us) || !test_sleep_ms(steps[i].ms))
			goto aborted;
	}
	/* Final neutral, then the commit point: CAL=1 is applied only after a
	 * stop can no longer abort the run. A stop after this still leaves the
	 * ESC neutral (the stop source wrote it) but the run is done and saved. */
	if (!test_write_esc_us(NEUTRAL_SPEED) || !test_guard_commit())
		goto aborted;

	if (!settings_apply("CAL=1") || !settings_save()) {
		/* Not persisted: RAM goes back, and the wire must not say done. */
		settings_apply(cfg.calibrated ? "CAL=1" : "CAL=0");
		LOG_ERR("ESC calibration: saving CAL failed");
		wifi_cmd_send("$T:CAL,phase=save_failed\n");
		return;
	}

	wifi_cmd_send("$T:CAL,phase=done\n");
	wifi_cmd_send("$TDONE:cal\n");
	buzzer_play(BUZZER_CAL_DONE);
	return;

aborted:
	if (cfg.calibrated)
		settings_apply("CAL=1");
	wifi_cmd_send("$T:CAL,phase=aborted\n");
}

/* First boot, main thread, before control_init() (so the control_ready gate
 * and control_try_begin_test() cannot be used): claim the same token
 * directly. Every stop source reaches test_guard_cancel() through
 * neutralize_locked(), so a stop aborts the calibration like a $TEST:cal. */
void tests_run_boot_calibration(void)
{
	if (!test_guard_begin(test_guard_epoch())) {
		/* A stop landed after the epoch read, or a test owns the token. */
		LOG_WRN("ESC calibration not started: stop or test in progress");
		wifi_cmd_send("$T:CAL,phase=aborted\n");
		return;
	}
	test_cal();
	const char *src = test_guard_end();
	if (src)
		LOG_WRN("ESC calibration aborted by %s", src);
	else
		LOG_INF("ESC calibration complete");
}

/* ─── Dispatcher ──────────────────────────────────────────────────────────── */

static const struct {
	const char *name;
	void (*run)(void);
} test_table[] = {
	{"lidar", test_lidar},       {"servo", test_servo},       {"taho", test_taho},
	{"esc", test_esc},           {"speed", test_speed},       {"autotune", test_autotune},
	{"pidtune", test_pidtune},   {"reactive", test_reactive}, {"cal", test_cal},
};

static int find_test(const char *name)
{
	for (size_t i = 0; i < ARRAY_SIZE(test_table); i++) {
		if (strcmp(name, test_table[i].name) == 0)
			return (int)i;
	}
	return -1;
}

bool tests_name_valid(const char *name)
{
	return find_test(name) >= 0;
}

void tests_run_by_name(const char *name, uint32_t epoch)
{
	int idx = find_test(name);
	if (idx < 0 || !control_try_begin_test(epoch)) {
		/* Unknown (only table names are queued), not idle, battery cutoff,
		 * or a stop since it was queued. The menu already showed the
		 * test screen. */
		wifi_cmd_send(idx < 0 ? "$NAK:unknown_test\n" : "$NAK:busy\n");
		display_notify_test_state(false);
		return;
	}
	/* Table names only: safe inside the k=v event payload. */
	name = test_table[idx].name;
	dbg_ev("TEST", "name=%s,state=start", name);
	display_notify_test_state(true);

	test_table[idx].run();

	/* Normal end leaves neutral through the guard. After a cancel the stop
	 * source already did, and these writes are refused. */
	(void)test_write_speed(0);
	(void)test_write_steer(0);

	display_notify_test_state(false);
	const char *src = test_guard_end();
	if (src)
		dbg_ev("TEST", "name=%s,state=cancelled,src=%s", name, src);
	else
		dbg_ev("TEST", "name=%s,state=end", name);
}
