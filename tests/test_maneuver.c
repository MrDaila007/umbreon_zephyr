/* Actual control translation unit. Clock/PWM/sensor/transport are faked. */
#define CONFIG_APP_BLACKBOX 1
#include <fake_zephyr.h>
#include <setjmp.h>
#include "../src/control.c"
#include "../src/debug_trace.c"
#include "../src/test_guard.c"
#include <stdarg.h>
static struct car_settings config;
static int esc, steer_out, pid_calls, polls, recoveries;
static float target, measured, voltage = 8.0f;
static uint32_t pulses;
static bool needs_recovery;
static void (*poll_hook)(void);
static int range[SENSOR_COUNT];
void settings_get_copy(struct car_settings *out)
{
	*out = config;
}
void car_write_speed(int v)
{
	esc = v;
	target = 0;
}
void car_write_steer(int v)
{
	steer_out = v;
}
void car_write_speed_ms(float v)
{
	target = v;
}
void car_pid_control(void)
{
	pid_calls++;
	esc = target > 0 ? 100 : 0;
}
void car_pid_reset(void)
{
	target = 0;
}
void car_write_esc_us(int v)
{
	esc = v;
}
void car_write_servo_raw(int v)
{
	steer_out = v;
}
float taho_get_speed(void)
{
	return measured;
}
float taho_get_instant_speed(void)
{
	return measured;
}
uint32_t taho_get_count(void)
{
	return pulses;
}
void sensors_get_distances(int out[6])
{
	polls++;
	if (poll_hook)
		poll_hook();
	memcpy(out, range, sizeof(range));
}
bool sensors_recovery_needed(void)
{
	return needs_recovery;
}
static bool recovery_backoff;
bool sensors_recovery_backoff(void)
{
	return recovery_backoff;
}
bool sensors_recover_all(void)
{
	recoveries++;
	assert(esc == 0 && steer_out == 0);
	assert(control_is_busy());
	assert(!control_request_start());
	assert(!control_set_drv_enabled(true));
	assert(!control_request_recovery());
	assert(!control_bench_esc(1600));
	needs_recovery = false;
	return true;
}
int sensors_online_count(void)
{
	return 6;
}
uint32_t sensors_restart_count(void)
{
	return 0;
}
void imu_update(void) {}
void imu_reset_heading(void) {}
float imu_get_yaw_rate(void)
{
	return 0;
}
float imu_get_heading(void)
{
	return 0;
}
float battery_get_voltage(void)
{
	return voltage;
}
/* Bounded capture of every transmitted line (events, telemetry, ACKs). */
static char tx_log[16384];
static size_t tx_len;
static void clear_log(void)
{
	tx_len = 0;
	tx_log[0] = '\0';
}
void wifi_cmd_send(const char *s)
{
	size_t n = strlen(s);
	if (tx_len + n >= sizeof(tx_log))
		clear_log();
	memcpy(tx_log + tx_len, s, n + 1);
	tx_len += n;
}
void wifi_cmd_printf(const char *fmt, ...)
{
	char buf[384];
	va_list ap;
	va_start(ap, fmt);
	vsnprintf(buf, sizeof(buf), fmt, ap);
	va_end(ap);
	wifi_cmd_send(buf);
}
uint32_t wifi_cmd_tx_drops(void)
{
	return 0;
}
float taho_peek_speed(void)
{
	return measured;
}
float taho_peek_control_speed(void)
{
	return measured;
}
float taho_peek_instant_speed(void)
{
	return measured;
}
void car_pid_get_debug(struct car_pid_debug *out)
{
	*out = (struct car_pid_debug){.target = target, .esc_us = esc, .steer = steer_out};
}
void sensors_get_snapshot(struct sensors_snapshot *out)
{
	memset(out, 0, sizeof(*out));
	out->online = 6;
}
void display_notify_run_state(bool v)
{
	ARG_UNUSED(v);
}
void buzzer_play(enum buzzer_event e)
{
	ARG_UNUSED(e);
}
/* Fail-safe and black-box boundaries: observe the control-thread hooks. */
static int bbox_begins, bbox_ticks;
static struct dbg_tick_info bbox_last;
int failsafe_wdt_start(void)
{
	return 0;
}
bool wdt_feed_from_control(void)
{
	return true;
}
int64_t failsafe_sleep_until(int64_t deadline_ms)
{
	ARG_UNUSED(deadline_ms);
	return k_uptime_get();
}
void blackbox_tick_begin(void)
{
	bbox_begins++;
}
void blackbox_tick(const struct dbg_tick_info *info)
{
	assert(bbox_begins == bbox_ticks + 1);
	bbox_ticks++;
	bbox_last = *info;
}
/* Queue owned by async_cmd.c (covered by test_tests_guard). */
static int purges;
void async_cmd_purge(void)
{
	purges++;
}
static void reset(void)
{
	control_cmd_stop("test");
	settings_defaults(&config);
	cutoff_active = false;
	recovery_active = false;
	recovery_pending = false;
	bat_low_since = -1;
	fake_now_ms = 100;
	voltage = 8;
	measured = 0;
	pulses = 0;
	poll_hook = NULL;
	needs_recovery = false;
	recovery_backoff = false;
	backoff_stopped = false;
	mnv = MNV_NONE;
	work_generation = mode_generation;
	for (int i = 0; i < 6; i++)
		range[i] = 2000;
}
static void arm(void)
{
	assert(control_set_drv_enabled(true));
	assert(control_set_manual(400, 1));
	control_step(&config, k_uptime_get());
	assert(esc > 0);
}
static void stop_during_poll(void)
{
	poll_hook = NULL;
	control_cmd_stop("test");
}
static void refresh_during_poll(void)
{
	poll_hook = NULL;
	assert(control_set_manual(-300, 0.4f));
}
static void drive_and_timeout(void)
{
	reset();
	config.loop_ms = 1000;
	arm();
	fake_now_ms = 599;
	assert(manual_timeout_check() == 1);
	assert(esc > 0);
	fake_now_ms = 600;
	int purged = purges;
	assert(manual_timeout_check() == -1);
	assert(esc == 0 && steer_out == 0 && !drv_enabled && !manual_mode);
	assert(purges == purged + 1); /* a stop source drops queued async work */
	assert(!control_set_manual(0, 1));
	assert(control_request_start());
	assert(!monitor_mode);
	control_cancel_start_request();
	arm();
	fake_now_ms = 1099;
	assert(control_set_manual(-200, 0.5f));
	fake_now_ms = 1100;
	assert(manual_timeout_check() == 499);
	fake_now_ms = 1599;
	assert(manual_timeout_check() == -1);
	assert(esc == 0);
}
static void stale_work_cases(void)
{
	reset();
	arm();
	poll_hook = stop_during_poll;
	control_step(&config, 100);
	assert(esc == 0 && steer_out == 0);
	arm();
	poll_hook = refresh_during_poll;
	control_step(&config, 100);
	assert(steer_out == 400);
	control_step(&config, 100);
	assert(steer_out == -300 && target == 0.4f);
	reset();
	assert(control_request_start());
	start_state = CTRL_START_RUNNING;
	poll_hook = stop_during_poll;
	control_step(&config, 100);
	assert(esc == 0 && steer_out == 0);
	reset();
	arm();
	uint64_t old = work_generation;
	control_cmd_stop("test");
	assert(control_set_drv_enabled(true));
	assert(control_set_manual(0, 1));
	work_generation = old;
	guarded_speed(400);
	guarded_speed_ms(1);
	guarded_pid();
	assert(esc == 0);
}
static void safety_modes(void)
{
	reset();
	control_cmd_monitor();
	assert(control_is_monitor());
	assert(control_request_start());
	assert(!control_is_monitor());
	control_cancel_start_request();
	control_cmd_monitor();
	config.bat_enabled = true;
	voltage = 5;
	control_step(&config, 100);
	control_step(&config, 10101);
	assert(cutoff_active && !monitor_mode && esc == 0 && steer_out == 0);
	assert(!control_request_start());
	assert(!control_set_drv_enabled(true));
	control_cmd_monitor();
	assert(!monitor_mode);
	voltage = 8;
	control_step(&config, 10200);
	assert(control_request_start());
	control_cancel_start_request();
	assert(control_bench_esc(1600));
	control_step(&config, 10300);
	assert(esc == 1600);
	arm();
	assert(control_request_recovery());
	assert(esc == 0);
	assert(!control_request_recovery());
	control_step(&config, 10400);
	assert(recoveries == 1 && !drv_enabled && !control_is_running());
	assert(!control_set_manual(0, 1));
	reset();
	arm();
	needs_recovery = true;
	control_step(&config, 100);
	assert(esc == 0 && !drv_enabled);
	/* UMB-44: dead bus, last recovery failed. While it is backed off control
	 * neither retries nor starts motion, tick after tick. */
	reset();
	arm();
	needs_recovery = true;
	recovery_backoff = true;
	int tries = recoveries;
	for (int i = 0; i < 3; i++) {
		(void)control_request_start();
		control_step(&config, 100 + i);
		assert(recoveries == tries && esc == 0 && steer_out == 0);
		assert(!drv_enabled && !control_is_running() && !control_is_countdown());
	}
	/* $RECOVER is manual and runs despite the back-off. */
	assert(control_request_recovery());
	control_step(&config, 200);
	assert(recoveries == tries + 1);
	recovery_backoff = false;
}
/* UMB-44: during the recovery back-off the stop side effects (queued async
 * work purged, $TEST cancelled, mode generation bumped) run once on entry, not
 * on all ~25 ticks per second; outputs are still driven neutral every tick and
 * any motion request accepted meanwhile is dropped within one tick. */
static void backoff_stop_once(void)
{
	reset();
	arm();
	needs_recovery = true;
	recovery_backoff = true;
	int tries = recoveries;
	int purged = purges;
	uint32_t epoch0 = test_guard_epoch(), epoch1 = 0;
	for (int i = 0; i < 20; i++) {
		esc = 1700; /* anything that might have been written non-neutral */
		steer_out = 400;
		control_step(&config, 100 + i * 40);
		assert(esc == 0 && steer_out == 0 && !drv_enabled && !manual_mode);
		if (i == 0) {
			epoch1 = test_guard_epoch();
			assert(purges == purged + 1 && epoch1 != epoch0);
		}
	}
	uint64_t generation = mode_generation;
	assert(purges == purged + 1 && test_guard_epoch() == epoch1 && recoveries == tries);
	control_step(&config, 1000);
	assert(mode_generation == generation);
	/* Motion commands are refused at accept time (back-off, and plain "recovery
	 * needed"), so nothing drives for even one tick; $STOP/$RECOVER still work. */
	for (int pass = 0; pass < 2; pass++) {
		recovery_backoff = pass == 0;
		needs_recovery = pass == 1;
		esc = steer_out = 0;
		assert(!control_request_start());
		control_cmd_monitor();
		assert(!control_is_monitor());
		assert(!control_set_drv_enabled(true) && !drv_enabled);
		assert(!control_set_manual(300, 1));
		assert(!control_bench_esc(1600) && esc == 0);
		assert(!control_bench_servo(500) && steer_out == 0 && !raw_hold); /* $SRVCAL shares bench_write */
		assert(!control_is_countdown() && !control_is_running() && !manual_mode);
		assert(control_set_drv_enabled(false)); /* disabling is always allowed */
	}
	recovery_backoff = true;
	needs_recovery = true;
	/* Backstop: a command that raced the check is dropped by the next tick. */
	start_state = CTRL_START_COUNTDOWN;
	esc = 1700;
	control_step(&config, 1040);
	assert(!control_is_countdown() && esc == 0 && purges == purged + 2);
	drv_enabled = manual_mode = true;
	control_step(&config, 1080);
	assert(!drv_enabled && !manual_mode && esc == 0 && steer_out == 0);
	assert(purges == purged + 3);
	monitor_mode = true;
	control_step(&config, 1120);
	assert(!control_is_monitor() && purges == purged + 4);
	/* A $TEST begun meanwhile is cancelled by the next tick. */
	assert(control_try_begin_test(test_guard_epoch()) && test_guard_running());
	control_step(&config, 1160);
	assert(!test_guard_running() && purges == purged + 5);
	for (int i = 0; i < 10; i++) {
		esc = 1650;
		control_step(&config, 1200 + i * 40);
		assert(esc == 0 && steer_out == 0);
	}
	assert(purges == purged + 5 && recoveries == tries);
	/* Back-off over: the retry runs; a new back-off stops once more. */
	recovery_backoff = false;
	control_step(&config, 2000);
	assert(recoveries == tries + 1);
	needs_recovery = true;
	recovery_backoff = true;
	control_step(&config, 2040);
	control_step(&config, 2080);
	assert(purges == purged + 5 + 1 /* recovery start */ + 1 /* new back-off */);
	recovery_backoff = false;
	needs_recovery = false;
}
static void maneuver_cases(void)
{
	reset();
	assert(control_request_start());
	start_state = CTRL_START_RUNNING;
	work_generation = mode_generation;
	measured = 1;
	mnv_deadline = -999;
	fake_now_ms = 1000;
	maneuver_start_long(&config);
	assert(mnv_deadline == 3000 && mnv == MNV_LONG_WAIT_STOP);
	fake_now_ms = 2999;
	maneuver_tick(&config);
	assert(mnv == MNV_LONG_WAIT_STOP);
	fake_now_ms = 3000;
	maneuver_tick(&config);
	assert(mnv == MNV_LONG_BRAKE && esc == config.reverse_brake_cmd);
	fake_now_ms = mnv_deadline;
	maneuver_tick(&config);
	assert(mnv == MNV_LONG_NEUTRAL && esc == 0);
	fake_now_ms += 79;
	maneuver_tick(&config);
	assert(mnv == MNV_LONG_NEUTRAL);
	fake_now_ms++;
	maneuver_tick(&config);
	assert(mnv == MNV_LONG_REVERSE && esc == config.reverse_drive_cmd);
	fake_now_ms = mnv_deadline;
	maneuver_tick(&config);
	assert(mnv == MNV_LONG_FORWARD && target == config.long_forward_speed_cap);
	assert(mnv_deadline == k_uptime_get() + config.long_forward_ms);
	fake_now_ms = mnv_deadline;
	maneuver_tick(&config);
	assert(mnv == MNV_NONE);
	for (int cw = 0; cw < 2; cw++) {
		config.race_cw = cw;
		measured = 0;
		range[IDX_LEFT] = range[IDX_RIGHT] = 800;
		maneuver_start_back(&config);
		assert(mnv_steer == (cw ? -600 : 600));
		maneuver_tick(&config);
		assert(mnv == MNV_BACK_BRAKE);
		fake_now_ms = mnv_deadline;
		maneuver_tick(&config);
		assert(mnv == MNV_BACK_NEUTRAL);
		fake_now_ms = mnv_deadline;
		maneuver_tick(&config);
		assert(mnv == MNV_BACK_REVERSE);
		fake_now_ms = mnv_deadline;
		maneuver_tick(&config);
		assert(mnv == MNV_NONE && esc == 0);
	}
	maneuver_start_burst(&config);
	fake_now_ms = mnv_deadline;
	maneuver_tick(&config);
	assert(mnv == MNV_BURST_PRE_STEER);
	fake_now_ms = mnv_deadline;
	maneuver_tick(&config);
	assert(mnv == MNV_BACK_WAIT_STOP);
	maneuver_tick(&config);
	fake_now_ms = mnv_deadline;
	maneuver_tick(&config);
	fake_now_ms = mnv_deadline;
	maneuver_tick(&config);
	fake_now_ms = mnv_deadline;
	maneuver_tick(&config);
	assert(mnv == MNV_BURST_FORWARD && target == config.burst_forward_speed);
	fake_now_ms = mnv_deadline;
	maneuver_tick(&config);
	assert(mnv == MNV_NONE);
}
/* UMB-11: reverse steer = toward the NEAR wall so the nose swings to free
 * space; latched at start; burst K-turn signs are not overwritten. */
static void run_to_reverse(void)
{
	measured = 0;
	for (int i = 0; i < 3; i++) {
		maneuver_tick(&config);
		if (i < 2)
			fake_now_ms = mnv_deadline;
	}
	assert(mnv == MNV_BACK_REVERSE);
}
static void reverse_steer_cases(void)
{
	reset();
	assert(control_request_start());
	start_state = CTRL_START_RUNNING;
	work_generation = mode_generation;
	/* case, left, right, cw, expected steer */
	static const int t[][4] = {
		{ 1000, 300, 1, 600 },  { 300, 1000, 1, -600 },
		{ 1000, 300, 0, 600 },  { 300, 1000, 0, -600 },
		{ 800, 800, 1, -600 },  { 800, 800, 0, 600 },
		{ 800, 840, 1, -600 },  { 840, 800, 0, 600 },
	};
	for (size_t i = 0; i < sizeof(t) / sizeof(t[0]); i++) {
		config.race_cw = t[i][2];
		range[IDX_LEFT] = t[i][0];
		range[IDX_RIGHT] = t[i][1];
		maneuver_start_back(&config);
		assert(mnv_steer == t[i][3]);
		run_to_reverse();
		/* distances flip strongly mid-reverse: side stays latched */
		for (int k = 0; k < 3; k++) {
			range[IDX_LEFT] = 300 + 500 * (k & 1);
			range[IDX_RIGHT] = 800 - 500 * (k & 1);
			range[IDX_FRONT_LEFT] = range[IDX_FRONT_RIGHT] = 50;
			maneuver_tick(&config);
			assert(mnv == MNV_BACK_REVERSE);
			assert(mnv_steer == t[i][3] && steer_out == t[i][3]);
		}
		range[IDX_FRONT_LEFT] = range[IDX_FRONT_RIGHT] = 2000;
		fake_now_ms = mnv_deadline;
		maneuver_tick(&config);
		assert(mnv == MNV_NONE);
		for (int j = 0; j < 6; j++)
			range[j] = 2000;
	}
	/* burst K-turn: reverse +-1000 then forward -+1000, unaffected by sides */
	for (int cw = 0; cw < 2; cw++) {
		config.race_cw = cw;
		reset();
		config.race_cw = cw;
		assert(control_request_start());
		start_state = CTRL_START_RUNNING;
		work_generation = mode_generation;
		range[IDX_LEFT] = 1500;
		range[IDX_RIGHT] = 200;
		maneuver_start_burst(&config);
		int rev = cw ? 1000 : -1000;
		assert(mnv_steer == rev);
		fake_now_ms = mnv_deadline;
		maneuver_tick(&config);
		fake_now_ms = mnv_deadline;
		maneuver_tick(&config);
		assert(mnv == MNV_BACK_WAIT_STOP);
		run_to_reverse();
		for (int k = 0; k < 3; k++) {
			range[IDX_LEFT] = k & 1 ? 200 : 1500;
			range[IDX_RIGHT] = k & 1 ? 1500 : 200;
			range[IDX_FRONT_LEFT] = range[IDX_FRONT_RIGHT] = 50;
			maneuver_tick(&config);
			assert(mnv_steer == rev);
		}
		range[IDX_FRONT_LEFT] = range[IDX_FRONT_RIGHT] = 2000;
		fake_now_ms = mnv_deadline;
		maneuver_tick(&config);
		assert(mnv == MNV_BURST_FORWARD);
		assert(steer_out == (cw ? -1000 : 1000));
	}
}
static void maneuver_exit_cases(void)
{
	reset();
	assert(control_request_start());
	start_state = CTRL_START_RUNNING;
	work_generation = mode_generation;
	range[IDX_LEFT] = 1000;
	range[IDX_RIGHT] = 300;
	maneuver_start_back(&config);
	assert(mnv_steer == 600); /* left freer: nose left, wheels right */
	range[IDX_LEFT] = 300;
	range[IDX_RIGHT] = 1000;
	maneuver_start_back(&config);
	assert(mnv_steer == -600);
	measured = 1;
	fake_now_ms = mnv_deadline - 1;
	maneuver_tick(&config);
	assert(mnv == MNV_BACK_WAIT_STOP);
	fake_now_ms++;
	maneuver_tick(&config);
	assert(mnv == MNV_BACK_BRAKE);
	fake_now_ms = mnv_deadline;
	maneuver_tick(&config);
	fake_now_ms = mnv_deadline;
	maneuver_tick(&config);
	assert(mnv == MNV_BACK_REVERSE);
	range[IDX_FRONT_LEFT] = 2000;
	range[IDX_FRONT_RIGHT] = 2000;
	pulses = 1;
	maneuver_tick(&config);
	assert(mnv == MNV_BACK_REVERSE); /* <0.13m */
	pulses = 2;
	range[IDX_FRONT_LEFT] = 100;
	maneuver_tick(&config);
	assert(mnv == MNV_BACK_REVERSE);
	range[IDX_FRONT_LEFT] = 2000;
	maneuver_tick(&config);
	assert(mnv == MNV_NONE && esc == 0);
	measured = 0;
	maneuver_start_long(&config);
	maneuver_tick(&config);
	assert(mnv == MNV_LONG_BRAKE);
	control_cmd_stop("test");
	fake_now_ms = mnv_deadline;
	maneuver_tick(&config);
	assert(esc == 0);
	control_step(&config, k_uptime_get());
	assert(mnv == MNV_NONE);
}
/* Returns the position of needle in the log at/after from, or NULL. */
static const char *expect_after(const char *from, const char *needle)
{
	const char *at = strstr(from, needle);
	if (!at) {
		fprintf(stderr, "missing '%s' in log:\n%s\n", needle, from);
		assert(0);
	}
	return at + strlen(needle);
}
/* Like expect_after, and the matched text must sit on a "$EV:" line. */
static const char *expect_event(const char *from, const char *body)
{
	const char *end = expect_after(from, body);
	const char *line = end - strlen(body);
	while (line > tx_log && line[-1] != '\n')
		line--;
	assert(strncmp(line, "$EV:", 4) == 0);
	return end;
}
/* UMB-25: one black-box entry per control tick, in every mode. */
static void blackbox_hook_cases(void)
{
	reset();
	bbox_begins = bbox_ticks = 0;
	control_step(&config, k_uptime_get());
	assert(bbox_ticks == 1 && bbox_last.mode == DBG_MODE_IDLE);
	assert(!bbox_last.cutoff && !bbox_last.drv);
	arm();
	assert(bbox_ticks == 2 && bbox_last.mode == DBG_MODE_MANUAL && bbox_last.drv);
	reset();
	needs_recovery = true;
	control_step(&config, k_uptime_get());
	assert(bbox_ticks == 3 && bbox_last.mode == DBG_MODE_RECOVERY);
	reset();
	config.bat_enabled = true;
	voltage = 5.0f; /* below bat_low for longer than 10 s */
	bat_low_since = 0;
	fake_now_ms = 20000;
	control_step(&config, k_uptime_get());
	assert(bbox_ticks == 4 && bbox_last.cutoff && cutoff_active);
	assert(control_is_idle()); /* cutoff: actuators neutral, still idle */
	config.bat_enabled = false;
	voltage = 8.0f;
	cutoff_active = false;
	/* Idle predicate used by $SAVE/$BBOX gating. */
	reset();
	assert(control_is_idle());
	assert(control_set_drv_enabled(true) && !control_is_idle());
	control_cmd_stop("test");
	control_cmd_monitor();
	assert(control_is_monitor() && !control_is_idle());
	control_cmd_stop("test");
	assert(control_request_start() && !control_is_idle());
	control_cmd_stop("test");
	assert(control_is_idle());
	assert(control_request_recovery() && !control_is_idle());
	recovery_pending = false;
	assert(control_is_idle());
}
static void debug_event_cases(void)
{
	reset();
	config.stuck_thresh = 2 * config.loop_ms; /* ms: 2 ticks */
	config.stall_thresh = 0;
	config.wrong_detect_mode = WRONG_DETECT_IMU;
	assert(control_request_start());
	start_state = CTRL_START_RUNNING;
	clear_log();
	range[IDX_FRONT_LEFT] = 50;
	for (int i = 0; i < 4 && mnv == MNV_NONE; i++)
		control_step(&config, k_uptime_get());
	assert(mnv == MNV_BACK_WAIT_STOP);
	control_step(&config, k_uptime_get()); /* stopped: brake phase */
	assert(mnv == MNV_BACK_BRAKE);
	const char *p = expect_event(tx_log, ",MODE,from=");
	p = expect_after(p, ",to=RUN\n");
	p = expect_event(p, ",STUCK,fl=50,fr=2000,ticks=3\n");
	p = expect_event(p, ",MNV,phase=BACK_WAIT_STOP,steer=");
	p = expect_event(p, ",MNV,phase=BACK_BRAKE,steer=");
	assert(!strstr(tx_log, "$D1:") && !strstr(tx_log, "$D2:")); /* level 0 */
	/* Extended telemetry is opt-in per level and only while driving. */
	dbg_cmd(":2");
	clear_log();
	control_step(&config, k_uptime_get());
	p = expect_after(tx_log, "$D1:");
	p = expect_after(p, ",RUN,BACK_");
	expect_after(p, "$D2:");
	dbg_cmd(":0");
	clear_log();
	control_cmd_stop("wifi");
	p = expect_event(tx_log, ",STOP,src=wifi\n");
	control_step(&config, k_uptime_get());
	p = expect_event(p, ",MNV,phase=NONE,");
	expect_event(p, ",MODE,from=RUN,to=IDLE\n");
	/* Manual DRV timeout reports its own stop source. */
	reset();
	arm();
	clear_log();
	fake_now_ms += 500;
	assert(manual_timeout_check() == -1);
	expect_event(tx_log, ",STOP,src=drv_timeout\n");
}
static void countdown_cancel_sleep(int64_t ms)
{
	fake_now_ms += ms;
	control_cmd_stop("test");
	assert(control_request_start());
	fake_sleep_hook = NULL;
}
static void countdown_cases(void)
{
	reset();
	control_cmd_monitor();
	assert(control_request_start());
	fake_sleep_hook = countdown_cancel_sleep;
	control_cmd_start();
	assert(control_is_countdown()); /* old generation cannot finish a new countdown */
	control_cmd_start();
	assert(control_is_running());
	control_cmd_stop("test");
	assert(!control_is_countdown() && !control_is_running());
}
/* UMB-10: raw $ESC/$SRV hold the output only 500 ms, like $DRV. */
static void raw_hold_cases(void)
{
	reset();
	fake_now_ms = 1000;
	assert(manual_timeout_check() == -1); /* nothing armed */
	clear_log();
	assert(control_bench_esc(1600) && control_bench_servo(100));
	assert(esc == 1600 && steer_out == 100);
	assert(!control_is_idle()); /* held output: $SAVE/$BBOX/calibration refuse */
	assert(!control_try_begin_test(test_guard_epoch()));
	fake_now_ms = 1499;
	assert(manual_timeout_check() == 1);
	assert(esc == 1600);
	assert(control_bench_esc(1550)); /* refresh before 500 ms re-arms */
	fake_now_ms = 1998;
	assert(manual_timeout_check() == 1);
	assert(esc == 1550 && steer_out == 100);
	fake_now_ms = 1999;
	int purged = purges;
	assert(manual_timeout_check() == -1);
	assert(esc == 0 && steer_out == 0); /* ESC neutral, servo center */
	assert(purges == purged + 1);
	expect_event(tx_log, ",STOP,src=raw_timeout\n");
	assert(strstr(tx_log, "$STS:STOP\n"));
	assert(control_is_idle());
	assert(manual_timeout_check() == -1);
	/* A stop clears the hold: no late raw_timeout. */
	assert(control_bench_servo(80));
	control_cmd_stop("test");
	fake_now_ms = 5000;
	clear_log();
	assert(manual_timeout_check() == -1 && !strstr(tx_log, "raw_timeout"));
	/* Only while idle. */
	assert(control_set_drv_enabled(true));
	assert(!control_bench_esc(1500) && !control_bench_servo(90));
	control_cmd_stop("test");
	control_cmd_monitor();
	assert(!control_bench_esc(1500) && !control_bench_servo(90));
	control_cmd_stop("test");
	/* Mode entry clears the hold: a countdown is not stopped 500 ms later. */
	assert(control_bench_esc(1600));
	assert(control_request_start());
	fake_now_ms += 1000;
	assert(manual_timeout_check() == -1 && control_is_countdown());
	control_cancel_start_request();
}
static jmp_buf timeout_exit;
static void timeout_wait(int64_t t)
{
	if (t < 0)
		longjmp(timeout_exit, 1);
	assert(t == 500);
	fake_now_ms += t;
}
static void timeout_thread_case(void)
{
	reset();
	arm();
	fake_wait_hook = timeout_wait;
	if (!setjmp(timeout_exit))
		timeout_thread(NULL, NULL, NULL);
	fake_wait_hook = NULL;
	assert(esc == 0 && !drv_enabled);
	/* Created once by control_init() in main(). */
	assert(control_is_ready());
	assert(timeout_thread_data.priority == 1 && timeout_thread_data.stack == 2048);
}
static int csv_lines(void)
{
	int n = 0;
	for (const char *p = tx_log; *p; p = strchr(p, '\n') ? strchr(p, '\n') + 1 : p + strlen(p)) {
		long long ms;
		int v[7];
		if (sscanf(p, "%lld,%d,%d,%d,%d,%d,%d,%d,", &ms, &v[0], &v[1], &v[2], &v[3],
			   &v[4], &v[5], &v[6]) == 8)
			n++;
	}
	return n;
}
/* UMB-43: a same-mode $DRV must not reset per-mode state, so RUN CSV flows. */
static void manual_telemetry_cases(void)
{
	reset();
	config.loop_ms = 80;
	assert(control_set_drv_enabled(true));
	uint64_t gen = mode_generation;
	assert(control_set_manual(100, 1));
	assert(mode_generation == gen + 1); /* entering manual still invalidates */
	gen = mode_generation;
	control_step(&config, fake_now_ms);
	clear_log();
	int64_t last_drv = fake_now_ms;
	for (int i = 0; i < 25; i++) { /* 2 s of 80 ms ticks, $DRV every 200 ms */
		fake_now_ms += 80;
		if (fake_now_ms - last_drv >= 200) {
			assert(control_set_manual(100 + i, 1));
			last_drv = fake_now_ms;
		}
		control_step(&config, fake_now_ms);
		assert(esc > 0 && drv_enabled && manual_mode);
	}
	assert(mode_generation == gen); /* same-mode refresh does not bump */
	/* UMB-64: the CSV period is time-based (divider x 40 ms), 240 ms at 80 ms ticks */
	assert(csv_lines() == 25 / ts_ms_to_ticks(CONFIG_APP_RUN_CSV_TELEMETRY_DIVIDER * 40, 80));
	/* Timeout is still 500 ms after the last $DRV. */
	fake_now_ms = last_drv + 499;
	assert(manual_timeout_check() == 1 && esc > 0);
	fake_now_ms = last_drv + 500;
	assert(manual_timeout_check() == -1);
	assert(esc == 0 && steer_out == 0 && !drv_enabled && !manual_mode);
	/* After the stop: refused, and re-entering bumps again. */
	gen = mode_generation;
	assert(!control_set_manual(0, 1));
	assert(control_set_drv_enabled(true));
	assert(control_set_manual(0, 1));
	gen = mode_generation;
	control_cmd_stop("test");
	assert(mode_generation > gen && !manual_mode);
	assert(!control_set_manual(0, 1));
	/* $DRVOFF then $DRVEN + $DRV enters manual afresh. */
	assert(control_set_drv_enabled(true) && control_set_manual(5, 1));
	gen = mode_generation;
	assert(control_set_drv_enabled(false) && mode_generation > gen);
	assert(!control_set_manual(0, 1));
	assert(control_set_drv_enabled(true));
	gen = mode_generation;
	assert(control_set_manual(0, 1) && mode_generation == gen + 1);
}
int main(void)
{
	control_init(); /* actuator entry points are refused until control is up */
	drive_and_timeout();
	stale_work_cases();
	safety_modes();
	backoff_stop_once();
	maneuver_cases();
	maneuver_exit_cases();
	reverse_steer_cases();
	countdown_cases();
	debug_event_cases();
	blackbox_hook_cases();
	timeout_thread_case();
	raw_hold_cases();
	manual_telemetry_cases();
	puts("PASS production control: deadline thread, rearm, stale work, 1000ms loop, recovery, "
	     "cutoff, maneuver phases, $EV/$D1/$D2 hooks, black-box tick hook, idle gate, "
	     "raw $ESC/$SRV 500 ms hold");
}
