/* UMB-1: production tests.c + control.c + test_guard.c + async_cmd.c.
 * $TEST runs on "wifi_async"; stop sources run on other threads. Car, sensor,
 * transport and settings boundaries are faked; time advances only inside the
 * tests' cancellable sleeps (fake_wait_hook). */
#define CONFIG_APP_BLACKBOX 1
#include <fake_zephyr.h>
#include "../src/control.c"
#include "../src/test_guard.c"
/* Inject a stop exactly between the final neutral write and the commit. */
static void (*commit_hook)(void);
static _Atomic bool after_stop;
static bool test_guard_commit_hooked(void)
{
	if (commit_hook) {
		void (*hook)(void) = commit_hook;
		commit_hook = NULL;
		hook();
		after_stop = true;
	}
	return test_guard_commit();
}
#define test_guard_commit test_guard_commit_hooked
#include "../src/tests.c"
#include "../src/async_cmd.c"
#include "../src/debug_trace.c"
#include <stdarg.h>
#include <time.h>

static struct car_settings config;
static float voltage = 8.0f;
static int range[SENSOR_COUNT];
static bool needs_recovery;
static int settings_saves;

/* ── Car boundary: every actuator write is recorded. After a stop source
 * has returned (after_stop), any further write is a violation. ── */
static _Atomic int esc_us = NEUTRAL_SPEED, steer_out, writes, violations;
static void note_write(void)
{
	atomic_fetch_add(&writes, 1);
	if (atomic_load(&after_stop))
		atomic_fetch_add(&violations, 1);
}
void car_write_speed(int v)
{
	note_write();
	esc_us = v == 0 ? NEUTRAL_SPEED : NEUTRAL_SPEED + v / 2;
}
void car_write_steer(int v)
{
	note_write();
	steer_out = v;
}
void car_write_speed_ms(float v)
{
	note_write();
	ARG_UNUSED(v);
}
void car_pid_control(void)
{
	note_write();
	esc_us = NEUTRAL_SPEED + 60;
}
void car_pid_reset(void) {}
void car_write_esc_us(int v)
{
	note_write();
	esc_us = v;
}
void car_write_servo_raw(int v)
{
	note_write();
	steer_out = v;
}
void car_pid_get_debug(struct car_pid_debug *out)
{
	*out = (struct car_pid_debug){.esc_us = esc_us, .steer = steer_out};
}
/* ── Settings ── */
void settings_get_copy(struct car_settings *out)
{
	*out = config;
}
bool settings_apply(const char *args)
{
	if (strcmp(args, "CAL=0") == 0)
		config.calibrated = false;
	else if (strcmp(args, "CAL=1") == 0)
		config.calibrated = true;
	else
		return false;
	return true;
}
static void (*save_hook)(void);
static bool save_ok = true;
bool settings_save(void)
{
	settings_saves++;
	if (save_hook) { /* a stop source lands while the flash write runs */
		void (*hook)(void) = save_hook;
		save_hook = NULL;
		hook();
		after_stop = true;
	}
	return save_ok;
}
/* ── Sensing ── */
float taho_get_speed(void)
{
	return 0;
}
float taho_get_instant_speed(void)
{
	return 0;
}
float taho_peek_speed(void)
{
	return 0;
}
float taho_peek_control_speed(void)
{
	return 0;
}
float taho_peek_instant_speed(void)
{
	return 0;
}
bool taho_peek_pid_speed(float *out)
{
	*out = 0.0f;
	return true;
}
uint32_t taho_get_count(void)
{
	return 0;
}
uint32_t taho_time_since_last_us(void)
{
	return 1000000;
}
void taho_reset(void) {}
void sensors_get_distances(int out[6])
{
	memcpy(out, range, sizeof(range));
}
bool sensors_recovery_needed(void)
{
	return needs_recovery;
}
bool sensors_recovery_backoff(void)
{
	return false;
}
bool sensors_recover_all(void)
{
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
void sensors_get_snapshot(struct sensors_snapshot *out)
{
	memset(out, 0, sizeof(*out));
	out->online = 6;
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
/* ── Transport: bounded capture, shared by both pthreads in the race case ── */
static char tx_log[32768];
static size_t tx_len;
static pthread_mutex_t tx_lock = PTHREAD_MUTEX_INITIALIZER;
static void clear_log(void)
{
	pthread_mutex_lock(&tx_lock);
	tx_len = 0;
	tx_log[0] = '\0';
	pthread_mutex_unlock(&tx_lock);
}
void wifi_cmd_send(const char *s)
{
	pthread_mutex_lock(&tx_lock);
	size_t n = strlen(s);
	if (tx_len + n >= sizeof(tx_log))
		tx_len = 0;
	memcpy(tx_log + tx_len, s, n + 1);
	tx_len += n;
	pthread_mutex_unlock(&tx_lock);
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
static bool logged(const char *needle)
{
	pthread_mutex_lock(&tx_lock);
	bool found = strstr(tx_log, needle) != NULL;
	pthread_mutex_unlock(&tx_lock);
	return found;
}
/* ── UI / fail-safe / black box ── */
static _Atomic bool display_test;
void display_notify_run_state(bool v)
{
	ARG_UNUSED(v);
}
void display_notify_test_state(bool v)
{
	display_test = v;
}
static _Atomic int stop_beeps, other_beeps;
void buzzer_play(enum buzzer_event e)
{
	atomic_fetch_add(e == BUZZER_STOP ? &stop_beeps : &other_beeps, 1);
}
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
void blackbox_tick_begin(void) {}
void blackbox_tick(const struct dbg_tick_info *info)
{
	ARG_UNUSED(info);
}

/* ── Scenario plumbing ── */
static int64_t stop_at, stop_time;
static void (*stop_action)(void);
static int sleeps;
/* Cancellable test sleep: advance the clock; at stop_at run the stop source
 * exactly once, as another thread would while the test sleeps. */
static void wait_hook(int64_t t)
{
	assert(t >= 0 && t <= 3000);
	sleeps++;
	fake_now_ms += t;
	if (stop_action && fake_now_ms >= stop_at) {
		void (*action)(void) = stop_action;
		stop_action = NULL;
		action();
		stop_time = fake_now_ms;
		after_stop = true;
	}
}
static void reset(void)
{
	control_cmd_stop("test");
	async_cmd_purge();
	settings_defaults(&config);
	config.calibrated = true;
	cutoff_active = false;
	recovery_active = false;
	recovery_pending = false;
	bat_low_since = -1;
	fake_now_ms = 100;
	voltage = 8;
	needs_recovery = false;
	esc_us = NEUTRAL_SPEED;
	steer_out = 0;
	writes = violations = 0;
	after_stop = false;
	stop_action = NULL;
	commit_hook = NULL;
	save_hook = NULL;
	save_ok = true;
	stop_at = stop_time = 0;
	sleeps = 0;
	settings_saves = 0;
	fake_wait_hook = wait_hook;
	for (int i = 0; i < SENSOR_COUNT; i++)
		range[i] = 2000;
	clear_log();
}
static void run_test(const char *name)
{
	tests_run_by_name(name, test_guard_epoch());
}
static void stop_wifi(void)
{
	control_cmd_stop("wifi");
}
static void stop_menu(void)
{
	control_cmd_stop("menu");
}
static void stop_cutoff(void)
{
	config.bat_enabled = true;
	voltage = 5.0f;
	bat_low_since = k_uptime_get();
	fake_now_ms += 10001; /* low for longer than 10 s */
	control_step(&config, k_uptime_get());
	assert(cutoff_active);
}
static void stop_recovery(void)
{
	needs_recovery = true;
	control_step(&config, k_uptime_get());
}
static void stop_drvoff(void)
{
	assert(control_set_drv_enabled(false));
}
static void expect_cancelled(const char *name, const char *src)
{
	char want[96];
	snprintf(want, sizeof(want), ",TEST,name=%s,state=cancelled,src=%s\n", name, src);
	if (!logged(want)) {
		fprintf(stderr, "missing '%s' in log:\n%s\n", want, tx_log);
		assert(0);
	}
	snprintf(want, sizeof(want), ",TEST,name=%s,state=end", name);
	assert(!logged(want));
}

/* STOP while each motor test is mid-flight: neutral immediately, no test
 * write afterwards, exit without another sleep (within one loop period). */
static void stop_cancels_motor_tests(void)
{
	static const char *const names[] = {"esc",      "speed",    "autotune", "pidtune",
					    "reactive", "servo",    "cal",      "lidar",
					    "taho"};
	for (size_t i = 0; i < ARRAY_SIZE(names); i++) {
		reset();
		stop_at = k_uptime_get() + 2500;
		stop_action = stop_wifi;
		run_test(names[i]);
		assert(after_stop);
		assert(violations == 0);
		assert(esc_us == NEUTRAL_SPEED && steer_out == 0);
		assert(fake_now_ms == stop_time); /* no sleep after the stop */
		assert(!tests_is_active() && !test_guard_running() && !display_test);
		expect_cancelled(names[i], "wifi");
		assert(!logged("$TDONE:"));
		/* A stop is not a mode: motion entry is free again right away. */
		assert(control_request_start());
		control_cancel_start_request();
	}
	/* Interrupted ESC calibration neither saves nor leaves CAL=0 behind. */
	assert(settings_saves == 0 && config.calibrated);
}

/* Every other stop source cancels too, and names itself. */
static void other_stop_sources(void)
{
	static const struct {
		void (*action)(void);
		const char *src;
	} cases[] = {
		{stop_menu, "menu"},
		{stop_recovery, "recovery"},
		{stop_drvoff, "neutral"},
		{stop_cutoff, "cutoff"}, /* last: stays latched for the checks below */
	};
	for (size_t i = 0; i < ARRAY_SIZE(cases); i++) {
		reset();
		stop_at = k_uptime_get() + 3000;
		stop_action = cases[i].action;
		run_test("autotune");
		assert(after_stop && violations == 0 && fake_now_ms == stop_time);
		assert(esc_us == NEUTRAL_SPEED && steer_out == 0);
		expect_cancelled("autotune", cases[i].src);
	}
	/* Latched cutoff: no test may start (queue or late dequeue). */
	assert(cutoff_active && control_is_idle());
	assert(async_cmd_request_test("esc") == -EBUSY);
	clear_log();
	writes = 0;
	after_stop = false;
	run_test("esc");
	assert(logged("$NAK:busy\n") && writes == 0 && !logged(",TEST,"));
}

static bool queued_start_ran;
/* Queue contents survive until a stop; then nothing queued may run. */
static void queue_purge(void)
{
	reset();
	assert(async_cmd_request_test("esc") == 0);
	assert(async_cmd_request_test("lidar") == -EBUSY); /* one pending at a time */
	assert(k_msgq_num_used_get(&async_cmd_q) == 1);
	control_cmd_stop("wifi");
	assert(k_msgq_num_used_get(&async_cmd_q) == 0);
	assert(!async_cmd_run_next(false));
	assert(writes == 2); /* only the stop's own neutral writes */
	/* Countdown request queued, then STOP: purged and inert. */
	assert(control_request_start() && async_cmd_queue_start());
	control_cmd_stop("menu");
	assert(!async_cmd_run_next(false) && !control_is_countdown());
	/* Dequeued before the stop but started after it: stale epoch, refused. */
	reset();
	assert(async_cmd_request_test("servo") == 0);
	struct async_cmd_msg msg;
	assert(k_msgq_get(&async_cmd_q, &msg, K_NO_WAIT) == 0);
	control_cmd_stop("wifi");
	clear_log();
	writes = 0;
	tests_run_by_name(msg.arg, msg.epoch);
	assert(logged("$NAK:busy\n") && writes == 0 && !logged(",TEST,"));
	/* A normally queued test runs to completion through the worker. */
	reset();
	assert(async_cmd_request_test("servo") == 0);
	assert(async_cmd_run_next(false));
	assert(logged(",TEST,name=servo,state=start\n") && logged("$TDONE:servo\n"));
	assert(logged(",TEST,name=servo,state=end\n") && steer_out == 0);
	assert(esc_us == NEUTRAL_SPEED && violations == 0);
	queued_start_ran = true;
}

/* Only idle may start a test; names come from the test table only. */
static void busy_and_names(void)
{
	reset();
	static const char *const bad[] = {"",       "foo",     "esc,x=1", "esc=1", "ESC",
					  "lidarx", "lidar\t", "speed ", "es"};
	for (size_t i = 0; i < ARRAY_SIZE(bad); i++)
		assert(async_cmd_request_test(bad[i]) == -EINVAL);
	assert(control_set_drv_enabled(true));
	assert(async_cmd_request_test("esc") == -EBUSY);
	control_cmd_stop("test");
	control_cmd_monitor();
	assert(async_cmd_request_test("esc") == -EBUSY);
	control_cmd_stop("test");
	assert(control_request_start());
	assert(async_cmd_request_test("esc") == -EBUSY);
	control_cmd_stop("test");
	assert(control_request_recovery());
	assert(async_cmd_request_test("esc") == -EBUSY);
	recovery_pending = false;
	/* Idle when queued, $DRVEN before the worker runs it: refused there. */
	reset();
	assert(async_cmd_request_test("esc") == 0);
	assert(control_set_drv_enabled(true));
	clear_log();
	display_test = true; /* the menu marks the test screen before queuing */
	assert(async_cmd_run_next(false));
	assert(logged("$NAK:busy\n") && !logged(",TEST,") && esc_us == NEUTRAL_SPEED);
	assert(!display_test);
	control_cmd_stop("test");
}

/* While a test runs, every motion-mode entry and bench write is refused. */
static void mode_entry_while_test(void)
{
	stop_action = NULL;
	clear_log();
	assert(test_guard_running() && tests_is_active() && control_is_busy());
	assert(!control_request_start());
	assert(!control_set_drv_enabled(true));
	assert(!control_bench_esc(1600) && !control_bench_servo(90));
	assert(async_cmd_request_test("lidar") == -EBUSY);
	control_cmd_monitor();
	assert(logged("$NAK:busy\n") && !control_is_monitor());
	assert(control_is_idle());
}
static void mode_hook(int64_t t)
{
	fake_now_ms += t;
	if (!sleeps++)
		mode_entry_while_test();
}
static void refuse_modes_during_test(void)
{
	reset();
	fake_wait_hook = mode_hook;
	run_test("lidar");
	assert(sleeps > 1 && logged(",TEST,name=lidar,state=end\n") && logged("$TDONE:lidar\n"));
	assert(!control_is_busy() && control_request_start());
	control_cancel_start_request();
}

/* Real concurrency: the test runs on its own pthread (wifi_async); the main
 * thread issues $STOP while it writes. No write may follow the stop. */
static _Atomic bool racing;
static void race_wait(int64_t t)
{
	struct timespec ts = {0, 100000};
	nanosleep(&ts, NULL);
	fake_now_ms += t;
}
static void *race_worker(void *arg)
{
	ARG_UNUSED(arg);
	tests_run_by_name("reactive", test_guard_epoch());
	racing = false;
	return NULL;
}
static void stop_from_other_thread(void)
{
	for (int round = 0; round < 20; round++) {
		reset();
		fake_wait_hook = race_wait;
		racing = true;
		pthread_t worker;
		assert(pthread_create(&worker, NULL, race_worker, NULL) == 0);
		while (writes < 5 + round)
			sched_yield();
		control_cmd_stop("wifi");
		after_stop = true;
		struct timespec deadline;
		clock_gettime(CLOCK_REALTIME, &deadline);
		deadline.tv_sec += 2;
		assert(pthread_timedjoin_np(worker, NULL, &deadline) == 0);
		assert(!racing && violations == 0);
		assert(esc_us == NEUTRAL_SPEED && steer_out == 0);
		expect_cancelled("reactive", "wifi");
	}
}

/* Before control_init() no thread enforces the 500 ms raw/manual hold or
 * ticks the modes (UMB-39): every actuator entry is refused, stop paths
 * still work, and the same calls succeed once control is up. */
static void refuse_actuators_before_control_init(void)
{
	settings_defaults(&config);
	config.calibrated = true;
	writes = 0;
	assert(!control_is_ready());
	assert(!control_bench_esc(1600) && !control_bench_servo(90));
	assert(!control_set_drv_enabled(true));
	/* Only readiness may differ: drv_enabled set, everything else idle, so
	 * this refusal can come from nothing but the control_ready term. */
	drv_enabled = true;
	assert(!control_set_manual(0, 1.0f));
	assert(!manual_mode);
	drv_enabled = false;
	assert(!control_request_recovery());
	assert(!recovery_pending && !recovery_active);
	assert(!control_request_start());
	control_cmd_monitor();
	assert(!control_is_monitor());
	assert(!control_try_begin_test(test_guard_epoch()));
	assert(writes == 0 && esc_us == NEUTRAL_SPEED);
	/* Disabling is always allowed (it only writes neutral). */
	assert(control_set_drv_enabled(false) && esc_us == NEUTRAL_SPEED);

	control_init();
	assert(control_is_ready());
	assert(control_bench_esc(1600) && esc_us == 1600);
	control_cmd_stop("test");
	assert(esc_us == NEUTRAL_SPEED);
	drv_enabled = true;
	assert(control_set_manual(0, 1.0f));
	control_cmd_stop("test");
	assert(control_request_recovery());
	recovery_pending = false;
}

/* First-boot ESC calibration (main thread, before control_init) runs under
 * the test_guard token: every stop source puts the ESC to neutral at once,
 * nothing is written afterwards, CAL=1 is neither applied nor saved. */
static void boot_calibration_normal(void)
{
	reset();
	config.calibrated = false;
	tests_run_boot_calibration();
	assert(config.calibrated && settings_saves == 1);
	assert(logged("$T:CAL,phase=done\n") && logged("$TDONE:cal\n"));
	assert(!logged("phase=aborted"));
	assert(esc_us == NEUTRAL_SPEED && violations == 0 && !tests_is_active());
}

static void boot_calibration_stopped(const char *label, void (*action)(void), int64_t after_ms)
{
	reset();
	config.calibrated = false;
	stop_at = k_uptime_get() + after_ms;
	stop_action = action;
	tests_run_boot_calibration();
	if (!after_stop || violations || esc_us != NEUTRAL_SPEED || config.calibrated ||
	    settings_saves || fake_now_ms != stop_time || tests_is_active() ||
	    !logged("$T:CAL,phase=aborted\n") || logged("$TDONE:") || logged("phase=done")) {
		fprintf(stderr, "boot cal stop '%s' @%lld: after=%d viol=%d esc=%d cal=%d saves=%d "
			"now=%lld stop=%lld log:\n%s\n", label, (long long)after_ms,
			(int)after_stop, (int)violations, (int)esc_us, config.calibrated,
			settings_saves, (long long)fake_now_ms, (long long)stop_time, tx_log);
		assert(0);
	}
}

static void boot_calibration_abort(void)
{
	static const struct {
		const char *label;
		void (*action)(void);
	} sources[] = {{"wifi", stop_wifi},
		       {"menu", stop_menu},
		       {"drvoff", stop_drvoff}}; /* cutoff/recovery live in control_step */
	static const int64_t points[] = {1000, 4000, 6500}; /* max, min, neutral phase */

	boot_calibration_normal();
	for (size_t i = 0; i < ARRAY_SIZE(sources); i++)
		for (size_t j = 0; j < ARRAY_SIZE(points); j++)
			boot_calibration_stopped(sources[i].label, sources[i].action, points[j]);
}

/* Commit point: a stop before it aborts with nothing applied or saved (CAL=1
 * never visible); a stop after it, even during the flash save, leaves the
 * calibration completed so the wire matches the saved state. */
static bool cal_visible_early; /* CAL=1 seen before the commit */
static void probe_cal(void)
{
	if (config.calibrated)
		cal_visible_early = true;
	stop_wifi();
}
static void boot_calibration_commit_point(void)
{
	reset();
	config.calibrated = false;
	cal_visible_early = false;
	commit_hook = probe_cal;
	tests_run_boot_calibration();
	assert(after_stop && !cal_visible_early);
	assert(!config.calibrated && settings_saves == 0 && esc_us == NEUTRAL_SPEED);
	assert(violations == 0 && logged("$T:CAL,phase=aborted\n") && !logged("$TDONE:"));

	reset();
	config.calibrated = false;
	save_hook = stop_wifi;
	tests_run_boot_calibration();
	assert(after_stop && config.calibrated && settings_saves == 1);
	assert(esc_us == NEUTRAL_SPEED && violations == 0 && !tests_is_active());
	assert(logged("$T:CAL,phase=done\n") && logged("$TDONE:cal\n"));
	assert(!logged("phase=aborted"));

	/* $TEST:cal: committed run ends as 'end', not 'cancelled'. */
	reset();
	config.calibrated = false;
	save_hook = stop_wifi;
	run_test("cal");
	assert(config.calibrated && settings_saves == 1 && logged("$TDONE:cal\n"));
	assert(logged(",TEST,name=cal,state=end") && !logged("state=cancelled"));
	/* ... and a stop before the commit is cancelled with nothing saved. */
	reset();
	config.calibrated = false;
	commit_hook = stop_wifi;
	run_test("cal");
	assert(!config.calibrated && settings_saves == 0 && logged("phase=aborted"));
	assert(logged("state=cancelled,src=wifi"));

	/* NVS write fails: save_failed, no done/$TDONE, CAL restored. */
	reset();
	config.calibrated = false;
	save_ok = false;
	tests_run_boot_calibration();
	assert(!config.calibrated && settings_saves == 1 && esc_us == NEUTRAL_SPEED);
	assert(logged("$T:CAL,phase=save_failed\n"));
	assert(!logged("phase=done") && !logged("$TDONE:") && !logged("phase=aborted"));
	reset();
	config.calibrated = true; /* $TEST:cal on a calibrated car keeps CAL=1 */
	save_ok = false;
	run_test("cal");
	assert(config.calibrated && settings_saves == 1);
	assert(logged("$T:CAL,phase=save_failed\n"));
	assert(!logged("phase=done") && !logged("$TDONE:"));
	reset();
	config.calibrated = false;
	save_ok = false;
	run_test("cal");
	assert(!config.calibrated && logged("phase=save_failed") && !logged("$TDONE:"));

	/* Token already taken (stop/queue raced the claim): reported, not silent. */
	reset();
	config.calibrated = false;
	assert(test_guard_begin(test_guard_epoch()));
	tests_run_boot_calibration();
	assert(logged("$T:CAL,phase=aborted\n") && !logged("$TDONE:") && settings_saves == 0);
	(void)test_guard_end();
}

/* ESP flash bridge lockout: only from idle, then every motion entry point
 * refuses until control_flash_unlock(); the control state machine is intact. */
static void flash_lock_refuses_motion(void)
{
	reset();
	writes = 0;
	assert(control_is_ready());

	/* Not idle: refused, and nothing is left locked. */
	assert(control_request_start()); /* countdown */
	assert(!control_try_flash_lock() && control_is_ready());
	control_cancel_start_request();
	assert(control_bench_esc(1600));
	assert(!control_try_flash_lock() && control_is_ready()); /* raw hold */
	control_cmd_stop("test");
	assert(test_guard_begin(test_guard_epoch()));
	assert(!control_try_flash_lock() && control_is_ready()); /* $TEST active */
	(void)test_guard_end();
	reset();

	assert(control_try_flash_lock());
	assert(!control_is_ready() && esc_us == NEUTRAL_SPEED && steer_out == 0);
	assert(!control_try_flash_lock()); /* no nesting */
	writes = 0;
	assert(!control_request_start());
	control_cmd_monitor();
	assert(!control_is_monitor());
	assert(!control_set_drv_enabled(true));
	drv_enabled = true; /* isolate the readiness term */
	assert(!control_set_manual(0, 1.0f));
	drv_enabled = false;
	assert(!control_bench_esc(1600) && !control_bench_servo(90));
	assert(!control_request_recovery() && !recovery_pending);
	assert(!control_try_begin_test(test_guard_epoch()));
	assert(writes == 0 && esc_us == NEUTRAL_SPEED);
	assert(control_set_drv_enabled(false)); /* stopping stays allowed */

	control_flash_unlock();
	assert(control_is_ready());
	control_flash_unlock(); /* idempotent */
	assert(control_is_ready());
	assert(control_request_start());
	control_cancel_start_request();
	reset();
}

/* UMB-71: STOP beeps only when it stopped or aborted something. The ack and
 * $STS:STOP are always sent (host tools and the ESP bridge rely on them). */
static void stop_beep_case(const char *name, int expect_beeps)
{
	clear_log();
	stop_beeps = 0;
	control_cmd_stop("wifi");
	if (stop_beeps != expect_beeps || !logged("$ACK\n") || !logged("$STS:STOP\n")) {
		fprintf(stderr, "stop beep case %s: beeps=%d want %d\n", name, stop_beeps,
			expect_beeps);
		abort();
	}
	/* STOP does not end a recovery (the recovery owner does); clear it so the
	 * repeat sees an idle car. */
	recovery_pending = recovery_active = false;
	/* A repeat right after the first is silent, with ack and status. */
	clear_log();
	stop_beeps = 0;
	control_cmd_stop("wifi");
	assert(stop_beeps == 0 && logged("$ACK\n") && logged("$STS:STOP\n"));
	assert(esc_us == NEUTRAL_SPEED && steer_out == 0);
}

static void stop_beeps_only_when_active(void)
{
	reset();
	stop_beep_case("idle", 0);

	assert(control_request_start()); /* countdown */
	stop_beep_case("countdown", 1);
	reset();
	start_state = CTRL_START_RUNNING;
	stop_beep_case("run", 1);
	reset();
	assert(test_guard_begin(test_guard_epoch()));
	stop_beep_case("test", 1);
	(void)test_guard_end();
	reset();
	control_cmd_monitor();
	assert(control_is_monitor());
	stop_beep_case("monitor", 1);
	reset();
	assert(control_set_drv_enabled(true));
	stop_beep_case("drv", 1);
	reset();
	assert(control_set_drv_enabled(true) && control_set_manual(0, 1.0f));
	stop_beep_case("manual", 1);
	reset();
	assert(control_bench_esc(1600));
	stop_beep_case("raw_hold", 1);
	reset();
	recovery_pending = true;
	stop_beep_case("recovery_pending", 0); /* recovery runs neutral */
	reset();
	recovery_active = true;
	stop_beep_case("recovery_active", 0);
	reset();
	esc_us = NEUTRAL_SPEED + 60; /* output not neutral, no mode flag set */
	stop_beep_case("esc_output", 1);
	reset();
	steer_out = 200;
	stop_beep_case("servo_output", 1);

	/* Flash-locked: outputs neutral, nothing active, so STOP is silent. */
	reset();
	assert(control_try_flash_lock());
	stop_beep_case("flash_lock", 0);
	control_flash_unlock();
	reset();
}

int main(void)
{
	refuse_actuators_before_control_init();
	boot_calibration_abort();
	boot_calibration_commit_point();
	stop_cancels_motor_tests();
	other_stop_sources();
	queue_purge();
	busy_and_names();
	refuse_modes_during_test();
	flash_lock_refuses_motion();
	stop_beeps_only_when_active();
	stop_from_other_thread();
	assert(queued_start_ran);
	puts("PASS production $TEST guard: actuators and recovery refused before control_init, "
	     "boot ESC calibration aborts on every stop source, "
	     "STOP/menu/cutoff/recovery/DRVOFF cancel every test "
	     "immediately, no write after stop, queue purge, stale epoch, idle-only start, "
	     "name table, mode entry refused, flash-bridge lockout, cross-thread stop");
}
