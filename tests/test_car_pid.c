/* UMB-42: the speed PID must measure speed from the pulse interval (smooth
 * between pulses) behind CONFIG_APP_CONTROL_INSTANT_TACHOMETER. The real
 * car.c and tachometer.c are compiled; only the PWM/GPIO/time boundary and
 * settings are faked. Built twice: Kconfig on (this file) and off
 * (test_car_pid_off.c defines the option to 0 and includes this file). */
#include <fake_zephyr.h>
#include "../src/tachometer.c"
#include "../src/car.c"

static struct car_settings config;
static int last_esc_us;
void settings_get_copy(struct car_settings *out)
{
	*out = config;
}
int pwm_set_pulse_dt(const struct pwm_dt_spec *spec, uint32_t pulse_ns)
{
	if (spec == &esc_pwm)
		last_esc_us = (int)(pulse_ns / 1000U);
	return 0;
}

#define TICK_MS 80
#define CYC_PER_US 150ULL
#define SPIN_UP_TICKS 40

static int64_t pulse_next_us; /* absolute time of the next simulated pulse */
static int64_t now_us;
static int64_t taho_window_ms; /* shared count/EMA window after reset */

static void set_time_us(int64_t us)
{
	now_us = us;
	atomic_store(&fake_now_ms, us / 1000);
	atomic_store(&fake_cycles, (uint32_t)(us * CYC_PER_US));
}

/* Advance one control tick, firing the pulses of a wheel at true_speed (0 = none). */
static void advance_tick(float true_speed)
{
	int64_t end_us = now_us + TICK_MS * 1000LL;
	if (true_speed > 0.0f) {
		int64_t period_us = (int64_t)(((float)M_PI * config.wheel_diam_m * 1e6f) /
					      ((float)config.encoder_holes * true_speed));
		while (pulse_next_us <= end_us) {
			set_time_us(pulse_next_us);
			tach_isr(NULL, NULL, 0);
			pulse_next_us += period_us;
		}
	}
	set_time_us(end_us);
	car_pid_control();
}

static void setup(float target)
{
	settings_defaults(&config);
	config.encoder_holes = 2;
	config.wheel_diam_m = 0.06f;
	config.loop_ms = TICK_MS;
	set_time_us(1000000);
	taho_reset();
	taho_window_ms = taho_speed_prev_ms;
	pulse_next_us = now_us + 300000;
	car_pid_reset();
	car_write_speed_ms(target);
	car_pid_control(); /* first tick only latches the time base */
}

/* Steady 0.3 m/s manual speed: measurement must not drop to 0 between pulses. */
static void steady_cases(void)
{
	setup(0.3f);
	config.spd_slew = 0.0f;
	int low = 0, esc_min = 9999, esc_max = 0, n = 0;
	float fmin = 1e9f, fmax = 0.0f;
	for (int i = 0; i < 200; i++) {
		advance_tick(0.3f);
		if (i < SPIN_UP_TICKS)
			continue;
		struct car_pid_debug d;
		car_pid_get_debug(&d);
		n++;
		fmin = MIN(fmin, d.filtered);
		fmax = MAX(fmax, d.filtered);
		if (d.filtered < 0.12f)
			low++;
		esc_min = MIN(esc_min, last_esc_us);
		esc_max = MAX(esc_max, last_esc_us);
	}
	printf("steady: n=%d filtered[%.3f..%.3f] below0.12=%d esc[%d..%d] min_speed=%d\n", n, fmin, fmax, low,
	       esc_min, esc_max, config.min_speed);
#if CONFIG_APP_CONTROL_INSTANT_TACHOMETER
	assert(fmin > 0.2f && fmax < 0.45f);
	assert(low == 0);
	assert(esc_max - esc_min < 40); /* no launch-floor torque pulses */
	/* The PID must not advance the shared count/EMA window. */
	assert(taho_speed_prev_ms == taho_window_ms);
#else
	/* Old count/EMA behaviour: speed collapses to ~0 on pulse-less ticks. */
	assert(low * 4 > n);
	assert(fmin < 0.05f && fmax > 0.6f);
#endif
}

/* Off path: >500 ms without a pulse reads as stopped. On path the window is
 * TAHO_PID_STALE_US (1 s): still decaying at 640 ms, exactly 0 after 1 s. */
static void stale_cases(void)
{
	setup(0.3f);
	for (int i = 0; i < SPIN_UP_TICKS; i++)
		advance_tick(0.3f);
	struct car_pid_debug d;
	car_pid_get_debug(&d);
	assert(d.filtered > 0.0f);
	for (int i = 0; i < 8; i++) /* 640 ms without pulses */
		advance_tick(0.0f);
	car_pid_get_debug(&d);
#if CONFIG_APP_CONTROL_INSTANT_TACHOMETER
	assert(d.filtered > 0.0f);
	for (int i = 0; i < 7; i++) /* 1200 ms without pulses */
		advance_tick(0.0f);
#endif
	car_pid_get_debug(&d);
	assert(d.filtered == 0.0f);
}

#if CONFIG_APP_CONTROL_INSTANT_TACHOMETER
/* True 0.15 m/s (628 ms between pulses): never reads 0 / below the 0.12
 * launch floor between pulses (500 ms stale rule would zero it). */
static void low_speed_case(void)
{
	setup(0.15f);
	config.spd_slew = 0.0f;
	float fmin = 1e9f;
	int n = 0;
	for (int i = 0; i < 100; i++) {
		advance_tick(0.15f);
		if (i < SPIN_UP_TICKS)
			continue;
		struct car_pid_debug d;
		car_pid_get_debug(&d);
		fmin = MIN(fmin, d.filtered);
		n++;
	}
	printf("low speed: n=%d fmin=%.3f\n", n, fmin);
	assert(fmin >= 0.12f);
}

/* EMI double pulse 2 ms after a real one: the PID holds its previous
 * measurement; it must not pull in the (frozen, here seeded) count/EMA. */
static void spike_case(void)
{
	setup(0.3f);
	for (int i = 0; i < SPIN_UP_TICKS; i++)
		advance_tick(0.3f);
	struct car_pid_debug d;
	car_pid_get_debug(&d);
	float prev = d.filtered;
	assert(prev > 0.2f);

	k_mutex_lock(&taho_speed_mutex, K_FOREVER);
	taho_speed_filtered = 3.0f; /* distinctive stale EMA */
	k_mutex_unlock(&taho_speed_mutex);

	set_time_us(now_us + 20000);
	tach_isr(NULL, NULL, 0); /* real pulse */
	set_time_us(now_us + 2000);
	tach_isr(NULL, NULL, 0); /* double pulse, interval 2 ms -> >10 m/s */
	assert(taho_peek_instant_speed() == 3.0f); /* old fallback would see it */
	float v = -1.0f;
	assert(!taho_peek_pid_speed(&v) && v == -1.0f);
	set_time_us(now_us + 8000);
	car_pid_control();
	car_pid_get_debug(&d);
	assert(fabsf(d.filtered - prev) < 1e-4f);
	assert(taho_speed_filtered == 3.0f); /* window/EMA untouched */
}

/* Stopped wheel: reading decays, below the launch floor well before the
 * 1 s window, and is exactly 0 once the window has passed. */
static void stopped_case(void)
{
	setup(0.3f);
	for (int i = 0; i < SPIN_UP_TICKS; i++)
		advance_tick(0.3f);
	float last = 1e9f;
	int decaying = 0, zero = 0;
	for (int i = 0; i < 20; i++) {
		advance_tick(0.0f);
		struct car_pid_debug d;
		car_pid_get_debug(&d);
		uint32_t since = taho_time_since_last_us();
		assert(d.filtered <= last + 1e-6f);
		last = d.filtered;
		if (since > TAHO_PID_STALE_US) {
			assert(d.filtered == 0.0f);
			zero++;
		} else {
			assert(d.filtered > 0.0f);
			decaying++;
		}
		if (since > 900000U)
			assert(d.filtered < 0.12f);
	}
	assert(decaying > 3 && zero > 0);
}

/* EMI double pulse 2 ms after a real one at steady 0.3 m/s: the measurement
 * must not climb as the interval-aged reading decays through 10 m/s -> 1/t
 * (the plausibility check is on the interval alone), and recovers on the next
 * real pulses. */
static void spike_decay_case(void)
{
	setup(0.3f);
	config.spd_slew = 0.0f;
	for (int i = 0; i < SPIN_UP_TICKS; i++)
		advance_tick(0.3f);
	set_time_us(now_us + 20000);
	tach_isr(NULL, NULL, 0); /* real pulse */
	int64_t real_us = now_us;
	set_time_us(now_us + 2000);
	tach_isr(NULL, NULL, 0); /* EMI double pulse */
	static const int at_ms[] = {8, 40, 120, 160, 240};
	float vmax = 0.0f;
	for (unsigned i = 0; i < sizeof(at_ms) / sizeof(at_ms[0]); i++) {
		set_time_us(real_us + 2000 + at_ms[i] * 1000LL);
		car_pid_control();
		struct car_pid_debug d;
		car_pid_get_debug(&d);
		printf("spike decay: +%3d ms filtered=%.3f\n", at_ms[i], d.filtered);
		vmax = MAX(vmax, d.filtered);
	}
	assert(vmax < 0.6f);
	pulse_next_us = real_us + 628000; /* real wheel keeps turning at 0.3 m/s */
	for (int i = 0; i < 30; i++)
		advance_tick(0.3f);
	struct car_pid_debug d;
	car_pid_get_debug(&d);
	printf("spike decay: recovered filtered=%.3f\n", d.filtered);
	assert(d.filtered > 0.2f && d.filtered < 0.45f);
}

/* Sustained chatter (a pulse every 2 ms) from a stopped wheel: held for at
 * most TAHO_PID_HOLD_TICKS ticks, then the per-tick count reads high (the
 * safe direction) and the ESC output drops to neutral instead of climbing. */
static void chatter_case(void)
{
	setup(0.3f);
	config.spd_slew = 0.0f;
	config.kick_pct = 0.0f;
	config.corner_kick_us = 0;
	int esc_peak_hold = 0;
	for (int t = 0; t < 6; t++) {
		int64_t start_us = now_us;
		for (int k = 1; k <= 40; k++) { /* 0.5 s of chatter is 6+ ticks */
			set_time_us(start_us + k * 2000LL);
			tach_isr(NULL, NULL, 0);
		}
		set_time_us(start_us + TICK_MS * 1000LL);
		car_pid_control();
		struct car_pid_debug d;
		car_pid_get_debug(&d);
		printf("chatter: tick %d filtered=%.3f esc=%d\n", t + 1, d.filtered, last_esc_us);
		assert(last_esc_us <= config.min_speed + 60); /* never toward max */
		if (t < 3) { /* at most 3 hold ticks, by design */
			esc_peak_hold = MAX(esc_peak_hold, last_esc_us);
		} else {
			assert(d.filtered > 5.0f); /* count-based: reads high */
			assert(last_esc_us == NEUTRAL_SPEED); /* power cut */
		}
	}
	assert(esc_peak_hold >= config.min_speed); /* launch floor only while held */
}

/* The wheel stops, then an EMI double pulse lands 0.9 s after the last real
 * pulse: the reading must drop within a few ticks, not 1 s after the spike. */
static void stall_after_spike_case(void)
{
	setup(0.3f);
	config.spd_slew = 0.0f;
	for (int i = 0; i < SPIN_UP_TICKS; i++)
		advance_tick(0.3f);
	while (taho_time_since_last_us() < 780000U)
		advance_tick(0.0f);
	int64_t last_real_us = now_us - taho_time_since_last_us();
	set_time_us(last_real_us + 900000);
	tach_isr(NULL, NULL, 0);
	set_time_us(now_us + 2000);
	tach_isr(NULL, NULL, 0);
	struct car_pid_debug d;
	car_pid_get_debug(&d);
	float before = d.filtered;
	assert(before > 0.05f);
	for (int i = 0; i < 4; i++) {
		advance_tick(0.0f);
		car_pid_get_debug(&d);
		printf("stall after spike: tick %d filtered=%.3f\n", i + 1, d.filtered);
	}
	assert(d.filtered < 0.05f);
}

/* Stopped wheel 0.6 s after the last pulse still reads ~0.15 m/s on the 1 s
 * window; a relaunch from here must still get the kick and the launch floor. */
static void relaunch_at_rest_case(void)
{
	setup(0.3f);
	config.spd_slew = 0.0f;
	config.kick_pct = 20.0f;
	config.kick_ms = 300;
	config.corner_kick_us = 100;
	config.max_speed = 2000; /* keep the floor below the clamp */
	steer_last_cmd = 500;
	for (int i = 0; i < SPIN_UP_TICKS; i++)
		advance_tick(0.3f);
	car_write_speed_ms(0.0f);
	while (taho_time_since_last_us() < 550000U)
		advance_tick(0.0f);
	car_write_speed_ms(0.3f);
	advance_tick(0.0f);
	struct car_pid_debug d;
	car_pid_get_debug(&d);
	uint32_t since = taho_time_since_last_us();
	int span = config.max_speed - NEUTRAL_SPEED;
	float kick_us = MIN(60.0f, (config.kick_pct / 100.0f) * (float)span);
	int corner = (500 * config.corner_kick_us) / 1000;
	printf("relaunch: since=%u us filtered=%.3f esc=%d floor=%d\n", since, d.filtered, last_esc_us,
	       config.min_speed + (int)kick_us + corner);
	assert(since > 500000U && d.filtered >= 0.12f);
	assert(kick_until_ms > now_us / 1000);
	assert(last_esc_us >= config.min_speed + (int)kick_us + corner);
	steer_last_cmd = 0;
}
#endif

#if !CONFIG_APP_CONTROL_INSTANT_TACHOMETER
/* Old path: one pulse in a tick gives 0.7 * (1/2 * pi * 0.06 / 0.08). */
static void count_ema_case(void)
{
	setup(0.3f);
	set_time_us(now_us + 10000);
	tach_isr(NULL, NULL, 0);
	set_time_us(now_us + TICK_MS * 1000LL - 10000);
	car_pid_control();
	struct car_pid_debug d;
	car_pid_get_debug(&d);
	float expect = 0.7f * (0.5f * (float)M_PI * 0.06f / 0.08f);
	assert(fabsf(d.filtered - expect) < 0.01f);
	assert(pid_prev_cnt == taho_get_count());
}
#endif

int main(void)
{
	steady_cases();
	stale_cases();
#if CONFIG_APP_CONTROL_INSTANT_TACHOMETER
	low_speed_case();
	spike_case();
	stopped_case();
	spike_decay_case();
	chatter_case();
	stall_after_spike_case();
	relaunch_at_rest_case();
#endif
#if !CONFIG_APP_CONTROL_INSTANT_TACHOMETER
	count_ema_case();
#endif
	puts(CONFIG_APP_CONTROL_INSTANT_TACHOMETER
		 ? "PASS car PID measures pulse-interval speed (UMB-42)"
		 : "PASS car PID count/EMA path unchanged with Kconfig off");
	return 0;
}
