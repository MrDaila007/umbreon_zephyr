/*
 * car.c — PWM servo/ESC control + PID speed controller
 *
 * Ported from luna_car.h: write_steer(), write_speed(), pid_control_motor()
 */

#include "car.h"
#include "settings.h"
#include "tachometer.h"
#include "timescale.h"
#include "buzzer.h"

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/pwm.h>
#include <zephyr/sys/util.h>
#include <zephyr/logging/log.h>
#include <math.h>
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

LOG_MODULE_REGISTER(car, LOG_LEVEL_INF);

/* ─── PWM devices ─────────────────────────────────────────────────────────── */
static const struct pwm_dt_spec servo_pwm = PWM_DT_SPEC_GET(DT_NODELABEL(servo));
static const struct pwm_dt_spec esc_pwm   = PWM_DT_SPEC_GET(DT_NODELABEL(esc));
static volatile int esc_last_us = NEUTRAL_SPEED;
static volatile int steer_last_cmd;
static volatile int steer_req_cmd; /* before servo_reverse, for telemetry */
/* Fail-safe neutral (car_failsafe_neutral): PWM rate cached at init and the
 * servo neutral pulse refreshed by every car_write_steer(). */
static uint64_t pwm_cycles_per_sec;
static volatile int servo_neutral_us = 1500;

/* ─── PID state ───────────────────────────────────────────────────────────── */
static float target_speed;
static float pid_ref_applied; /* setpoint after spd_slew limiting */
static float pid_integral;
static float pid_prev_filtered;  /* for derivative-on-measurement */
static float pid_filtered;
static uint32_t pid_prev_cnt;
static uint32_t pid_implausible_ticks; /* consecutive implausible readings */
static int64_t pid_prev_ms;
/* Start boost: edge on forward command from rest */
static int64_t kick_until_ms;
static bool launch_pending; /* UMB-40: launch from rest, no pulse yet */
/* UMB-40: I term (ESC us) kept at the first pulse, so the ESC stays above breakaway */
#define LAUNCH_I_CAP_US 10.0f
static float kick_prev_pid_ref;
/* Last PID tick term contributions (ESC us), telemetry only */
static float pid_p_term;
static float pid_i_term;
static float pid_d_term;

/* ─── Helpers ─────────────────────────────────────────────────────────────── */

/* Convert microseconds to PWM pulse width (in nanoseconds for Zephyr API) */
static inline void servo_set_us(int us)
{
	pwm_set_pulse_dt(&servo_pwm, PWM_USEC(us));
}

static inline void esc_set_us(int us)
{
	esc_last_us = us;
	pwm_set_pulse_dt(&esc_pwm, PWM_USEC(us));
}

/* Map a value from one range to another (Arduino map() equivalent) */
static inline int map_val(int x, int in_min, int in_max, int out_min, int out_max)
{
	return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}

/* ─── Init ────────────────────────────────────────────────────────────────── */

void car_init(void)
{
	if (!pwm_is_ready_dt(&servo_pwm)) {
		LOG_ERR("Servo PWM not ready");
	}
	if (!pwm_is_ready_dt(&esc_pwm)) {
		LOG_ERR("ESC PWM not ready");
	} else if (pwm_get_cycles_per_sec(esc_pwm.dev, esc_pwm.channel,
					  &pwm_cycles_per_sec) != 0) {
		pwm_cycles_per_sec = 0;
	}

	/* Neutral position */
	car_write_steer(0);
	car_write_speed(0);

	LOG_INF("Car PWM init done (servo GP10, ESC GP11)");
}

/* ─── Steering ────────────────────────────────────────────────────────────── */
/* Port of Car::write_steer() from luna_car.h:408-415 */

void car_write_steer(int s)
{
	struct car_settings c;
	settings_get_copy(&c);

	steer_req_cmd = CLAMP(s, -1000, 1000);
	if (c.servo_reverse) {
		s = -s;
	}
	s = CLAMP(s, -1000, 1000);
	steer_last_cmd = s;

	int angle;
	if (s < 0) {
		angle = map_val(s, -1000, 0, c.min_point, c.neutral_point);
	} else {
		angle = map_val(s, 0, 1000, c.neutral_point, c.max_point);
	}

	/* Convert angle (0–180°) to pulse width (700–2300 µs) */
	int pulse_us = 700 + angle * 1600 / 180;
	servo_neutral_us = 700 + c.neutral_point * 1600 / 180;
	servo_set_us(pulse_us);
}

/* Fatal-error context (interrupts locked, kernel state untrusted): ESC to
 * neutral first, then servo to neutral. Uses pwm_set_cycles() with cycle
 * counts from the rate cached at car_init(): the RP2350 driver's set_cycles
 * only writes PWM slice registers (no locks, no kernel calls), whereas the
 * nanosecond pwm_set_pulse_dt() path also queries the clock-control driver.
 * Servo and ESC share PWM slice 5, so one rate serves both. */
static void failsafe_pulse(const struct pwm_dt_spec *spec, uint64_t cps, int us)
{
	uint32_t period = (uint32_t)((uint64_t)spec->period * cps / NSEC_PER_SEC);
	uint32_t pulse = (uint32_t)((uint64_t)us * cps / USEC_PER_SEC);

	(void)pwm_set_cycles(spec->dev, spec->channel, period, pulse, spec->flags);
}

void car_failsafe_neutral(void)
{
	uint64_t cps = pwm_cycles_per_sec;

	if (cps == 0) {
		return; /* car_init() not reached: PWM outputs never driven */
	}
	failsafe_pulse(&esc_pwm, cps, NEUTRAL_SPEED);
	failsafe_pulse(&servo_pwm, cps, servo_neutral_us);
}

void car_write_servo_raw(int angle)
{
	angle = CLAMP(angle, 0, 180);
	int pulse_us = 700 + angle * 1600 / 180;
	servo_set_us(pulse_us);
}

/* ─── ESC ─────────────────────────────────────────────────────────────────── */

void car_write_esc_us(int us)
{
	us = CLAMP(us, 1000, 2000);
	esc_set_us(us);
}

/* Port of Car::write_speed() from luna_car.h:396-405 */
void car_write_speed(int s)
{
	struct car_settings c;
	settings_get_copy(&c);

	/* Reset PID state — direct control bypasses PID */
	car_pid_reset();

	s = CLAMP(s, -1000, 1000);
	int us;
	if (s > 0) {
		us = map_val(s, 1, 1000, c.min_speed, c.max_speed);
	} else if (s < 0) {
		us = map_val(s, -1000, -1, 1000, c.min_bspeed);
	} else {
		us = NEUTRAL_SPEED;
	}
	esc_set_us(us);
}

void car_write_speed_ms(float target)
{
	target_speed = target;
}

int car_get_esc_us(void)
{
	return esc_last_us;
}

/* ─── PID ─────────────────────────────────────────────────────────────────── */
/* Port of Car::pid_control_motor() from luna_car.h:350-390 */

void car_pid_reset(void)
{
	pid_integral = 0;
	pid_prev_filtered = 0;
	pid_filtered = 0;
	pid_prev_cnt = taho_get_count();
	pid_implausible_ticks = 0;
	pid_prev_ms = 0;
	target_speed = 0;
	pid_ref_applied = 0;
	kick_until_ms = 0;
	launch_pending = false;
	kick_prev_pid_ref = 0;
	pid_p_term = 0;
	pid_i_term = 0;
	pid_d_term = 0;
}

void car_pid_get_debug(struct car_pid_debug *out)
{
	out->target = target_speed;
	out->ref_applied = pid_ref_applied;
	out->filtered = pid_filtered;
	out->p = pid_p_term;
	out->i = pid_i_term;
	out->d = pid_d_term;
	out->esc_us = esc_last_us;
	out->steer = steer_req_cmd;
}

void car_pid_control(void)
{
	struct car_settings c;
	settings_get_copy(&c);

	int64_t now_ms = k_uptime_get();
	if (pid_prev_ms == 0) {
		pid_prev_ms = now_ms;
		return;
	}

	float dt = (now_ms - pid_prev_ms) / 1000.0f;
	if (dt < 0.01f) {
		return;
	}
	pid_prev_ms = now_ms;

	/* Always keep the count bookkeeping current (Kconfig-off path and a
	 * clean switch-over); only the measurement source differs. */
	uint32_t cnt = taho_get_count();
	uint32_t delta_cnt = cnt - pid_prev_cnt;
	pid_prev_cnt = cnt;

	float raw_speed = 0.0f;
	bool use_counts = !IS_ENABLED(CONFIG_APP_CONTROL_INSTANT_TACHOMETER);
	if (IS_ENABLED(CONFIG_APP_CONTROL_INSTANT_TACHOMETER)) {
		/* Pulse-interval speed: decays smoothly between pulses instead of
		 * jumping 0 <-> 1 pulse/tick at low speed. Peek variant: must not
		 * advance the shared count/EMA window (control.c, tests.c). */
		if (taho_peek_pid_speed(&raw_speed)) {
			pid_implausible_ticks = 0;
		} else if (pid_implausible_ticks <
			   (uint32_t)ts_ms_to_ticks(TAHO_PID_HOLD_MS, c.loop_ms)) {
			/* Implausible (>10 m/s EMI double pulse): hold briefly. */
			pid_implausible_ticks++;
			raw_speed = pid_filtered;
		} else {
			/* Sustained: per-tick count (chatter reads high = safe,
			 * a stalled wheel reads 0). */
			use_counts = true;
		}
	}
	if (use_counts && c.encoder_holes > 0) {
		/* Count-based speed measurement */
		raw_speed = (delta_cnt / (float)c.encoder_holes) *
			    ((float)M_PI * c.wheel_diam_m) / dt;
	}

	/* EMA filter (0.7 = responsive, 0.3 = smooth) */
	float a = ts_ema_alpha(0.7f, c.loop_ms);

	pid_filtered = a * raw_speed + (1.0f - a) * pid_filtered;
	/* On-path: 1 s window (a 500 ms one zeroes <0.19 m/s again). */
	uint32_t since_pulse_us = taho_time_since_last_us();
	if (since_pulse_us >
	    (IS_ENABLED(CONFIG_APP_CONTROL_INSTANT_TACHOMETER) ? TAHO_PID_STALE_US : 500000U)) {
		pid_filtered = 0;
	}

	/* Slew-limit setpoint (m/s²) — smooth start / mode transitions */
	if (c.spd_slew > 0.001f) {
		float step = c.spd_slew * dt;
		if (target_speed > pid_ref_applied + step) {
			pid_ref_applied += step;
		} else if (target_speed < pid_ref_applied - step) {
			pid_ref_applied -= step;
		} else {
			pid_ref_applied = target_speed;
		}
	} else {
		pid_ref_applied = target_speed;
	}

	/* On-path: the 1 s window keeps a stopped wheel reading 0.19..0.12 m/s,
	 * so launch decisions also treat >500 ms without a pulse as at rest. */
	bool stale_rest = IS_ENABLED(CONFIG_APP_CONTROL_INSTANT_TACHOMETER) &&
			  since_pulse_us > 500000U;

	/* Kick-off pulse: % of forward ESC span for kick_ms after forward edge from rest */
	bool want_fwd = pid_ref_applied > 0.02f;
	bool had_fwd = kick_prev_pid_ref > 0.02f;
	if (!want_fwd) {
		kick_until_ms = 0;
	} else if (!had_fwd && (pid_filtered < 0.10f || stale_rest) && c.kick_pct > 0.05f &&
		   c.kick_ms > 0) {
		kick_until_ms = now_ms + c.kick_ms;
	}
	if (want_fwd && pid_ref_applied > 0.05f &&
	    pid_filtered >= pid_ref_applied * 0.78f) {
		kick_until_ms = 0;
	}
	/* UMB-40: arm on a launch from rest (edge, incl. a recent stop), or mid-drive
	 * only once the 1 s PID reading has really decayed (wheel stopped). */
	if (IS_ENABLED(CONFIG_APP_CONTROL_INSTANT_TACHOMETER) && want_fwd && !launch_pending &&
	    ((!had_fwd && (pid_filtered < 0.10f || stale_rest)) || pid_filtered < 0.10f)) {
		launch_pending = true;
	}
	kick_prev_pid_ref = pid_ref_applied;

	/* PID — derivative on measurement (no kick on target change) */
	float error = pid_ref_applied - pid_filtered;
	pid_integral += error * dt;
	pid_integral = CLAMP(pid_integral, -50.0f, 50.0f);
	/* UMB-40: on the first plausible pulse after a launch, cap the windup built
	 * while waiting (keeps ff + cap above breakaway; negative I is kept). */
	if (IS_ENABLED(CONFIG_APP_CONTROL_INSTANT_TACHOMETER)) {
		bool pulse_ok = delta_cnt > 0 && pid_implausible_ticks == 0;
		if (launch_pending && pulse_ok && c.pid_ki > 0.0f) {
			pid_integral = MIN(pid_integral, LAUNCH_I_CAP_US / c.pid_ki);
		}
		if (pulse_ok || !want_fwd) {
			launch_pending = false;
		}
	}
	float deriv = -(pid_filtered - pid_prev_filtered) / dt;
	pid_prev_filtered = pid_filtered;

	/* Feedforward: jump past motor dead zone (follows slewed setpoint) */
	float ff = (pid_ref_applied > 0.01f) ? (float)(c.min_speed - NEUTRAL_SPEED) : 0;
	pid_p_term = c.pid_kp * error;
	pid_i_term = c.pid_ki * pid_integral;
	pid_d_term = c.pid_kd * deriv;
	float output = ff + pid_p_term + pid_i_term + pid_d_term;

	float kick_us = 0.0f;
	int corner_kick_us = 0;
	if (c.kick_pct > 0.05f && want_fwd && now_ms < kick_until_ms) {
		int span = c.max_speed - NEUTRAL_SPEED;
		if (span < 1) {
			span = 1;
		}
		kick_us = (c.kick_pct / 100.0f) * (float)span;
		if (kick_us > 60.0f) {
			kick_us = 60.0f;
		}
	}
	if (want_fwd && (pid_filtered < 0.12f || stale_rest)) {
		int steer_abs = steer_last_cmd < 0 ? -steer_last_cmd : steer_last_cmd;
		corner_kick_us = (steer_abs * c.corner_kick_us) / 1000;
	}

	int esc_val = NEUTRAL_SPEED + (int)(output + kick_us) + corner_kick_us;
	if (want_fwd && (pid_filtered < 0.12f || stale_rest)) {
		int launch_floor = c.min_speed + (int)kick_us + corner_kick_us;
		esc_val = MAX(esc_val, launch_floor);
	}
	esc_val = CLAMP(esc_val, NEUTRAL_SPEED, c.max_speed);
	esc_set_us(esc_val);
}
