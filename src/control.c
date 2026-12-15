/*
 * control.c — Main 40ms control loop
 *
 * Ported from Umbreon_roborace.ino: work(), loop(), go_back(), stuck/wrong-dir detection
 *
 * Thread: control_thread (priority 2, stack 4096, period ~40ms)
 */

#include "control.h"
#include "settings.h"
#include "timescale.h"
#include "car.h"
#include "tachometer.h"
#include "sensors.h"
#include "imu.h"
#include "wifi_cmd.h"
#include "battery.h"
#include "buzzer.h"
#include "display.h"
#include "maneuver.h"
#include "debug_trace.h"
#include "failsafe.h"
#include "blackbox.h"
#include "test_guard.h"
#include "async_cmd.h"
#include "fault_inject.h"

#include <zephyr/kernel.h>
#include <zephyr/sys/util.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/printk.h>
#include <math.h>
#include <string.h>
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

LOG_MODULE_REGISTER(control, LOG_LEVEL_INF);

/* ─── Thread config ───────────────────────────────────────────────────────── */
static K_THREAD_STACK_DEFINE(control_stack, CONFIG_APP_CONTROL_STACK_SIZE);
static struct k_thread control_thread_data;

/* ─── State ───────────────────────────────────────────────────────────────── */
static bool manual_mode;
static bool drv_enabled;
static bool monitor_mode;
static int manual_steer;
static float manual_speed;
static int64_t last_drv_ms;
/* Raw $ESC/$SRV output is held 500 ms from the last command (UMB-10). */
static bool raw_hold;
static int64_t last_raw_ms;
/* Set by control_init() once both threads exist; guarded by start_state_mutex. */
static bool control_ready;
/* ESP flash bridge session: control_ready is held false (every motion entry
 * point refuses) until control_flash_unlock(). Guarded by start_state_mutex. */
static bool flash_locked;

enum control_start_state {
	CTRL_START_IDLE = 0,
	CTRL_START_COUNTDOWN,
	CTRL_START_RUNNING,
};

static enum control_start_state start_state = CTRL_START_IDLE;
static bool start_cancel_requested;
/* Mode/manual state and actuator commits share this mutex. Never hold it
 * during sensing, sleeps, telemetry, or recovery. Maneuver/stuck accumulators
 * belong only to the control thread and are discarded on generation change. */
static K_MUTEX_DEFINE(start_state_mutex);

static uint64_t mode_generation;
static uint64_t work_generation;
static bool recovery_pending;
static bool recovery_active;
static bool cutoff_active;
static int64_t bat_low_since = -1;
static K_SEM_DEFINE(timeout_wake, 0, 1);
static K_THREAD_STACK_DEFINE(timeout_stack, 2048);
static struct k_thread timeout_thread_data;

/* True while ToF recovery is needed or backing off: no motion command may be
 * accepted, so nothing drives even for one tick. Sampled by the command
 * handlers BEFORE start_state_mutex (it takes the sensors' snapshot_mutex;
 * recover_sensors_while_stopped() nests them the other way round). The
 * per-tick neutralization stays as the backstop for a command that races it. */
static bool sensors_block_motion(void)
{
	return sensors_recovery_needed() || sensors_recovery_backoff();
}

/* Caller holds start_state_mutex. This also invalidates pending work and
 * cancels a running $TEST before the neutral writes (UMB-1). */
static void neutralize_locked(void)
{
	test_guard_cancel("neutral");
	mode_generation++;
	start_cancel_requested = true;
	start_state = CTRL_START_IDLE;
	manual_mode = false;
	drv_enabled = false;
	monitor_mode = false;
	manual_steer = 0;
	manual_speed = 0.0f;
	raw_hold = false;
	car_write_speed(0); /* includes PID reset */
	car_write_steer(0);
	k_sem_give(&timeout_wake);
}

/* Stop source: names the $TEST cancel and drops queued async work. */
static void stop_locked(const char *src)
{
	test_guard_cancel(src);
	async_cmd_purge();
	neutralize_locked();
}

static bool work_is_current_locked(void)
{
	return work_generation == mode_generation && !cutoff_active && !recovery_pending &&
	       !recovery_active &&
	       (start_state == CTRL_START_RUNNING || monitor_mode ||
		(drv_enabled && manual_mode && k_uptime_get() - last_drv_ms < 500));
}

static void guarded_steer(int value)
{
	k_mutex_lock(&start_state_mutex, K_FOREVER);
	if (work_is_current_locked())
		car_write_steer(value);
	k_mutex_unlock(&start_state_mutex);
}

static void guarded_speed(int value)
{
	k_mutex_lock(&start_state_mutex, K_FOREVER);
	if (work_is_current_locked())
		car_write_speed(value);
	k_mutex_unlock(&start_state_mutex);
}

static void guarded_speed_ms(float value)
{
	k_mutex_lock(&start_state_mutex, K_FOREVER);
	if (work_is_current_locked())
		car_write_speed_ms(value);
	k_mutex_unlock(&start_state_mutex);
}

static void guarded_pid(void)
{
	k_mutex_lock(&start_state_mutex, K_FOREVER);
	if (work_is_current_locked())
		car_pid_control();
	k_mutex_unlock(&start_state_mutex);
}

/* The semaphore only requests deadline recomputation. Expiry and a fresh DRV
 * or raw $ESC/$SRV serialize on the same lock; an old wakeup cannot stop a
 * newer command. Manual drive and raw hold are exclusive (raw needs DRVOFF,
 * every mode entry neutralizes). */
static int64_t manual_timeout_check(void)
{
	int64_t wait_ms = -1;
	const char *expired = NULL;
	k_mutex_lock(&start_state_mutex, K_FOREVER);
	bool drv = drv_enabled && manual_mode;
	if (drv || raw_hold) {
		wait_ms = (drv ? last_drv_ms : last_raw_ms) + 500 - k_uptime_get();
		if (wait_ms <= 0) {
			expired = drv ? "drv_timeout" : "raw_timeout";
			stop_locked(expired);
			wait_ms = -1;
		}
	}
	k_mutex_unlock(&start_state_mutex);
	if (expired) {
		dbg_ev("STOP", "src=%s", expired);
		display_notify_run_state(false);
		wifi_cmd_send("$STS:STOP\n");
	}
	return wait_ms;
}

static void timeout_thread(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);
	for (;;) {
		int64_t wait_ms = manual_timeout_check();
		k_sem_take(&timeout_wake, wait_ms < 0 ? K_FOREVER : K_MSEC(wait_ms));
	}
}

static void check_battery_cutoff(const struct car_settings *c, int64_t now)
{
	float voltage = battery_get_voltage();
	bool low = c->bat_enabled && voltage > 0.5f && voltage < c->bat_low;
	bool stopped = false;
	bool cleared = false;
	k_mutex_lock(&start_state_mutex, K_FOREVER);
	if (low) {
		if (bat_low_since < 0)
			bat_low_since = now;
		if (now - bat_low_since > 10000 && !cutoff_active) {
			cutoff_active = true;
			stop_locked("cutoff");
			stopped = true;
		}
	} else {
		bat_low_since = -1;
		cleared = cutoff_active;
		cutoff_active = false;
	}
	k_mutex_unlock(&start_state_mutex);
	if (cleared)
		dbg_ev("BAT_CUTOFF", "state=off,v=%.2f", (double)voltage);
	if (stopped) {
		dbg_ev("BAT_CUTOFF", "state=on,v=%.2f", (double)voltage);
		dbg_ev("STOP", "src=cutoff");
		display_notify_run_state(false);
		wifi_cmd_send("$STS:STOP\n");
		wifi_cmd_send("$T:BAT,phase=LOW_VOLTAGE_CUTOFF\n");
	}
}

/* Stuck detection (persistent across work() calls) */
static int stuck_time;
static int stall_time;
static float turns;

/* ─── RUN sub-state telemetry ────────────────────────────────────────────── */
enum run_substate {
	RUN_CLEAR      = 0,
	RUN_BLOCKED    = 1,
	RUN_STUCK_WAIT = 2,
	RUN_REVERSE    = 3,
	RUN_WRONG_DIR  = 4,
	RUN_STALL      = 5,
	RUN_SENSOR_RECOVERY = 6,
};
static int run_state;
/* $RUN telemetry period (5 ticks at the 80 ms reference period). */
#define RUN_STATE_TELEM_MS 400
static int run_telem_div;
static int run_csv_telem_div;

#if IS_ENABLED(CONFIG_APP_RUN_PROFILING)
struct run_prof_accum {
	uint32_t count;
	uint32_t total_max_us;
	uint64_t total_us;
	uint64_t sensors_us;
	uint64_t recover_us;
	uint64_t imu_us;
	uint64_t logic_us;
	uint64_t act_us;
	uint64_t telemetry_us;
	uint64_t state_us;
	uint64_t stuck_us;
};

static struct run_prof_accum run_prof;

static inline uint32_t prof_now_cyc(void)
{
	return k_cycle_get_32();
}

static inline uint32_t prof_elapsed_us(uint32_t start_cyc, uint32_t end_cyc)
{
	return (uint32_t)k_cyc_to_us_floor64(end_cyc - start_cyc);
}

static void run_prof_add(uint32_t total_us, uint32_t sensors_us,
			 uint32_t recover_us, uint32_t imu_us,
			 uint32_t logic_us, uint32_t act_us,
			 uint32_t telemetry_us, uint32_t state_us,
			 uint32_t stuck_us)
{
	run_prof.count++;
	run_prof.total_us += total_us;
	run_prof.sensors_us += sensors_us;
	run_prof.recover_us += recover_us;
	run_prof.imu_us += imu_us;
	run_prof.logic_us += logic_us;
	run_prof.act_us += act_us;
	run_prof.telemetry_us += telemetry_us;
	run_prof.state_us += state_us;
	run_prof.stuck_us += stuck_us;
	run_prof.total_max_us = MAX(run_prof.total_max_us, total_us);

	if (run_prof.count < CONFIG_APP_RUN_PROFILING_INTERVAL) {
		return;
	}

	uint32_t n = run_prof.count;
	wifi_cmd_printf("$T:RUNPROF,n=%u,total=%u,max=%u,sens=%u,rec=%u,imu=%u,"
			"logic=%u,act=%u,tel=%u,state=%u,stuck=%u\n",
			n,
			(uint32_t)(run_prof.total_us / n),
			run_prof.total_max_us,
			(uint32_t)(run_prof.sensors_us / n),
			(uint32_t)(run_prof.recover_us / n),
			(uint32_t)(run_prof.imu_us / n),
			(uint32_t)(run_prof.logic_us / n),
			(uint32_t)(run_prof.act_us / n),
			(uint32_t)(run_prof.telemetry_us / n),
			(uint32_t)(run_prof.state_us / n),
			(uint32_t)(run_prof.stuck_us / n));
	if (IS_ENABLED(CONFIG_APP_RUN_PROFILING_CONSOLE)) {
		printk("$T:RUNPROF,n=%u,total=%u,max=%u,sens=%u,rec=%u,imu=%u,"
		       "logic=%u,act=%u,tel=%u,state=%u,stuck=%u\n",
		       n,
		       (uint32_t)(run_prof.total_us / n),
		       run_prof.total_max_us,
		       (uint32_t)(run_prof.sensors_us / n),
		       (uint32_t)(run_prof.recover_us / n),
		       (uint32_t)(run_prof.imu_us / n),
		       (uint32_t)(run_prof.logic_us / n),
		       (uint32_t)(run_prof.act_us / n),
		       (uint32_t)(run_prof.telemetry_us / n),
		       (uint32_t)(run_prof.state_us / n),
		       (uint32_t)(run_prof.stuck_us / n));
	}
	memset(&run_prof, 0, sizeof(run_prof));
}
#endif

/* All modes consume the independently acquired six-sensor snapshot. */

/* ─── Heartbeat LED ──────────────────────────────────────────────────────── */
/* Present on Pico 2 (GP25). Absent on Pico 2W: that LED needs the radio. */
#if DT_HAS_ALIAS(led0)
static const struct gpio_dt_spec heartbeat_led =
	GPIO_DT_SPEC_GET(DT_ALIAS(led0), gpios);
#endif

/* ─── Wall follow bias ────────────────────────────────────────────────────── */
#define WALL_FOLLOW_BIAS 800
#define STEER_CMD_LIMIT  1000

/* ─── RUN sub-state message ───────────────────────────────────────────────── */

/* Control period of the current tick, for reporting tick counters as ms. */
static int run_tick_ms = TS_REF_LOOP_MS;

/* `stuck` is a tick count; $RUN reports it in ms (UMB-64). */
static void send_run_state(int state, int stuck, float trn, int how_clr, int dif)
{
	wifi_cmd_printf("$RUN:%d,%d,%.1f,%d,%d\n",
			state, stuck * run_tick_ms, (double)trn, how_clr, dif);
}

static int steer_distance(int d)
{
	if (d <= 0 || d > MAX_SENSOR_RANGE) {
		return MAX_SENSOR_RANGE;
	}
	return d;
}

static int wall_follow_diff(const int *s, int side_open_dist, int all_close_dist)
{
	int left = steer_distance(s[IDX_LEFT]);
	int right = steer_distance(s[IDX_RIGHT]);
	int hard_left = steer_distance(s[IDX_HARD_LEFT]);
	int hard_right = steer_distance(s[IDX_HARD_RIGHT]);
	int diff;

	if (left > side_open_dist && right > side_open_dist) {
		diff = WALL_FOLLOW_BIAS;
	} else {
		diff = right - left;
	}

	bool all_close = true;
	for (int i = 0; i < SENSOR_COUNT; i++) {
		if (steer_distance(s[i]) >= all_close_dist) {
			all_close = false;
			break;
		}
	}
	if (all_close) {
		diff = WALL_FOLLOW_BIAS;
	}

	diff += (int)((hard_right - hard_left) * 0.25f);
	return diff;
}

static int clamp_steer_cmd(int steer)
{
	return CLAMP(steer, -STEER_CMD_LIMIT, STEER_CMD_LIMIT);
}

/* ─── Maneuver state machine ─────────────────────────────────────────────── */
/* Non-blocking replacement for go_back() and go_back_long().
 * Called every loop_ms from work() — does not block the control loop.
 *
 * ESC brake-to-reverse protocol: RC ESCs treat the first reverse signal
 * after forward motion as BRAKE.  Must send brake → neutral → reverse
 * to engage actual reverse. */

#define REVERSE_MIN_DIST  0.13f   /* metres before checking front clear */

/* enum mnv_phase lives in maneuver.h (shared with debug_trace.c). */
static enum mnv_phase mnv;
static int64_t  mnv_deadline;
static int      mnv_steer;
static uint32_t mnv_start_count;
static bool     mnv_burst_chain;
static float    turns_sensor;

/* All phase changes go through here so $EV:MNV reports each transition. */
static void mnv_enter(enum mnv_phase phase)
{
	if (phase != mnv) {
		mnv = phase;
		dbg_mnv(phase);
	}
}

/* ── Maneuver starters ──────────────────────────────────────────────────── */

static void maneuver_start_back(const struct car_settings *c)
{
	int s[SENSOR_COUNT];
	sensors_get_distances(s);
	int left  = s[IDX_LEFT];
	int right = s[IDX_RIGHT];

	/*
	 * Convention: +steer = wheels right.  Reversing with wheels right
	 * swings the tail right and turns the NOSE LEFT.  "Nose toward free
	 * space": steer toward the NEAR wall.  Left freer -> +600, right
	 * freer -> -600.  Equal sides: nose along the race direction (CW =
	 * nose right = -600, CCW = +600).  Latched here for the whole
	 * reverse; the tick never recomputes it (UMB-11).
	 */
	if (left > right + 50) {
		mnv_steer = 600;
	} else if (right > left + 50) {
		mnv_steer = -600;
	} else {
		mnv_steer = c->race_cw ? -600 : 600;
	}

	send_run_state(RUN_REVERSE, stuck_time, turns, 0, mnv_steer);
	guarded_speed(0);
	mnv_burst_chain = false;
	mnv_deadline = k_uptime_get() + c->reverse_drive_ms;
	mnv_enter(MNV_BACK_WAIT_STOP);
	stuck_time = 0;
}

static void maneuver_start_burst(const struct car_settings *c)
{
	send_run_state(RUN_WRONG_DIR, stuck_time, turns, 0, 0);
	guarded_speed(0);
	mnv_steer = c->race_cw ? 1000 : -1000;
	guarded_steer(mnv_steer);
	mnv_burst_chain = true;
	mnv_deadline = k_uptime_get() + c->burst_stop_ms;
	mnv_enter(MNV_BURST_STOP);
	stuck_time = 0;
}

static void maneuver_start_long(const struct car_settings *c)
{
	send_run_state(RUN_WRONG_DIR, stuck_time, turns, 0, 0);
	guarded_speed(0);
	guarded_steer(c->race_cw ? 1000 : -1000);
	mnv_burst_chain = false;
	mnv_deadline = k_uptime_get() + 2000;
	mnv_enter(MNV_LONG_WAIT_STOP);
}

static float control_taho_get_speed(void)
{
	if (IS_ENABLED(CONFIG_APP_CONTROL_INSTANT_TACHOMETER)) {
		return taho_get_instant_speed();
	}

	return taho_get_speed();
}

/* ── One tick of the maneuver state machine ─────────────────────────────── */

static void maneuver_tick(const struct car_settings *c)
{
	int64_t now = k_uptime_get();

	switch (mnv) {

	/* ── stuck-escape phases ──────────────────────────────────────── */

	case MNV_BACK_WAIT_STOP:
		if (control_taho_get_speed() < 0.1f || now >= mnv_deadline) {
			guarded_steer(mnv_steer);
			guarded_speed(c->reverse_brake_cmd);
			mnv_deadline = now + c->reverse_brake_ms;
			mnv_enter(MNV_BACK_BRAKE);
		}
		break;

	case MNV_BACK_BRAKE:
		if (now >= mnv_deadline) {
			guarded_speed(0);
			mnv_deadline = now + 80;
			mnv_enter(MNV_BACK_NEUTRAL);
		}
		break;

	case MNV_BACK_NEUTRAL:
		if (now >= mnv_deadline) {
			guarded_speed(c->reverse_drive_cmd);
			mnv_start_count = taho_get_count();
			mnv_deadline = now + c->reverse_drive_ms;
			mnv_enter(MNV_BACK_REVERSE);
		}
		break;

	case MNV_BACK_REVERSE: {
		int s[SENSOR_COUNT];
		sensors_get_distances(s);

		uint32_t delta = taho_get_count() - mnv_start_count;
		float dist = ((float)delta * (float)M_PI * c->wheel_diam_m)
			     / (float)c->encoder_holes;

		bool front_clear =
			s[IDX_FRONT_LEFT]  > c->front_obstacle_dist &&
			s[IDX_FRONT_RIGHT] > c->front_obstacle_dist;

		if ((front_clear && dist >= REVERSE_MIN_DIST) ||
		    now >= mnv_deadline) {
			guarded_speed(0);
			if (mnv_burst_chain) {
				mnv_burst_chain = false;
				guarded_steer(c->race_cw ? -1000 : 1000);
				guarded_speed_ms(c->burst_forward_speed);
				mnv_deadline = now + c->burst_forward_ms;
				mnv_enter(MNV_BURST_FORWARD);
				break;
			}
			guarded_steer(mnv_steer);
			imu_reset_heading();
			send_run_state(RUN_REVERSE, 0, turns, 0, mnv_steer);
			mnv_enter(MNV_NONE);
			break;
		}

		/* mnv_steer is latched (stuck start or burst K-turn plan). */
		guarded_steer(mnv_steer);
		send_run_state(RUN_REVERSE, stuck_time, turns, 0, mnv_steer);
		break;
	}

	/* ── wrong-direction phases ───────────────────────────────────── */

	case MNV_LONG_WAIT_STOP:
		if (control_taho_get_speed() < 0.1f || now >= mnv_deadline) {
			guarded_speed(c->reverse_brake_cmd);
			mnv_deadline = now + c->long_reverse_brake_ms;
			mnv_enter(MNV_LONG_BRAKE);
		}
		break;

	case MNV_LONG_BRAKE:
		if (now >= mnv_deadline) {
			guarded_speed(0);
			mnv_deadline = now + 80;
			mnv_enter(MNV_LONG_NEUTRAL);
		}
		break;

	case MNV_LONG_NEUTRAL:
		if (now >= mnv_deadline) {
			guarded_speed(c->reverse_drive_cmd);
			mnv_deadline = now + c->long_reverse_drive_ms;
			mnv_enter(MNV_LONG_REVERSE);
		}
		break;

	case MNV_LONG_REVERSE:
		if (now >= mnv_deadline) {
			guarded_speed(0);
			guarded_steer(c->race_cw ? -700 : 700);
			guarded_speed_ms(MIN(c->spd_blocked, c->long_forward_speed_cap));
			mnv_deadline = now + c->long_forward_ms;
			mnv_enter(MNV_LONG_FORWARD);
		}
		break;

	case MNV_LONG_FORWARD:
		guarded_pid();
		if (now >= mnv_deadline) {
			turns = 0.0f;
			turns_sensor = 0.0f;
			imu_reset_heading();
			send_run_state(RUN_WRONG_DIR, 0, turns, 0, 0);
			mnv_enter(MNV_NONE);
		}
		break;

	/* ── wrong-direction burst phases ─────────────────────────────── */

	case MNV_BURST_STOP:
		if (now >= mnv_deadline) {
			guarded_steer(mnv_steer);
			mnv_deadline = now + c->burst_pre_steer_ms;
			mnv_enter(MNV_BURST_PRE_STEER);
		}
		break;

	case MNV_BURST_PRE_STEER:
		if (now >= mnv_deadline) {
			mnv_deadline = k_uptime_get() + c->reverse_drive_ms;
			mnv_enter(MNV_BACK_WAIT_STOP);
		}
		break;

	case MNV_BURST_FORWARD:
		guarded_pid();
		if (now >= mnv_deadline) {
			turns = 0.0f;
			turns_sensor = 0.0f;
			imu_reset_heading();
			send_run_state(RUN_WRONG_DIR, 0, turns, 0, 0);
			mnv_enter(MNV_NONE);
		}
		break;

	default:
		mnv_enter(MNV_NONE);
		break;
	}
}

/* ─── Telemetry ───────────────────────────────────────────────────────────── */

static void send_telemetry(int *s, int steer_val, float spd_target)
{
	wifi_cmd_printf("%lld,%d,%d,%d,%d,%d,%d,%d,%.2f,%.1f,%.1f,%.1f\n",
			k_uptime_get(),
			s[0], s[1], s[2], s[3], s[4], s[5],
			steer_val,
			(double)taho_get_speed(),
			(double)spd_target,
			(double)imu_get_yaw_rate(),
			(double)imu_get_heading());
}

static bool should_send_run_csv(int loop_ms)
{
	if (CONFIG_APP_RUN_CSV_TELEMETRY_DIVIDER <= 0) {
		return false;
	}
	if (++run_csv_telem_div >= ts_ms_to_ticks(CONFIG_APP_RUN_CSV_TELEMETRY_DIVIDER *
						 TS_REF_LOOP_MS, loop_ms)) {
		run_csv_telem_div = 0;
		return true;
	}
	return false;
}

/* ─── Idle telemetry (when not driving) ───────────────────────────────────── */

static void send_idle_telemetry(void)
{
	int s[SENSOR_COUNT];
	sensors_get_distances(s);
	imu_update();
	send_telemetry(s, 0, 0.0f);
}

/* Control thread only. True once stop_locked() ran for the current back-off
 * (reset when a recovery attempt starts or the array is healthy again). */
static bool backoff_stopped;

/* Caller holds start_state_mutex: anything that would drive or arm outputs. */
static bool motion_requested_locked(void)
{
	return start_state != CTRL_START_IDLE || monitor_mode || drv_enabled ||
	       manual_mode || raw_hold || test_guard_running();
}

/* Only control_thread executes recovery. Requests neutralize immediately,
 * reject duplicates and inhibit all motion starts until completion. */
static bool recover_sensors_while_stopped(void)
{
	k_mutex_lock(&start_state_mutex, K_FOREVER);
	bool manual = recovery_pending;
	if (!manual && sensors_recovery_backoff()) {
		/* Last recovery failed or aborted (dead bus): retry later, silently.
		 * The full stop (cancel $TEST, purge queued async work, drop modes)
		 * runs once on entry and again only when something asked for motion
		 * since: stopping every 40 ms tick would purge/cancel needlessly.
		 * Either way actuators are driven neutral on every tick, so a
		 * $START/$MON/$DRV/$ESC accepted meanwhile is dropped within a tick
		 * and the car never moves blind. */
		if (!backoff_stopped || motion_requested_locked()) {
			stop_locked("recovery");
			backoff_stopped = true;
		} else {
			car_write_speed(0);
			car_write_steer(0);
		}
		k_mutex_unlock(&start_state_mutex);
		return false;
	}
	backoff_stopped = false;
	recovery_pending = false;
	recovery_active = true;
	stop_locked("recovery");
	k_mutex_unlock(&start_state_mutex);
	mnv_enter(MNV_NONE);
	stuck_time = 0;
	stall_time = 0;
	run_state = RUN_SENSOR_RECOVERY;
	display_notify_run_state(false);
	dbg_ev("STOP", "src=recovery");
	dbg_ev("SNS_REC", "state=start,manual=%d", manual ? 1 : 0);
	send_run_state(RUN_SENSOR_RECOVERY, 0, turns, 0, 0);
	wifi_cmd_printf("$T:SNS,phase=%srecovery_start\n", manual ? "manual_" : "");
	bool ok = sensors_recover_all();
	wifi_cmd_printf("$T:SNS,phase=%srecovery_done,ok=%d,online=%d,restarts=%u\n",
			manual ? "manual_" : "", ok ? 1 : 0, sensors_online_count(),
			(unsigned int)sensors_restart_count());
	dbg_ev("SNS_REC", "state=end,ok=%d,online=%d", ok ? 1 : 0, sensors_online_count());
	k_mutex_lock(&start_state_mutex, K_FOREVER);
	recovery_active = false;
	k_mutex_unlock(&start_state_mutex);
	if (manual)
		buzzer_play(ok ? BUZZER_CAL_DONE : BUZZER_ERROR);
	return ok;
}

/* ─── work() — main autonomous control ────────────────────────────────────── */
/* Port from Umbreon_roborace.ino:1087-1240 */

static void work(const struct car_settings *c)
{
#if IS_ENABLED(CONFIG_APP_RUN_PROFILING)
	uint32_t prof_total_start = prof_now_cyc();
	uint32_t prof_mark;
	uint32_t prof_sensors_us = 0;
	uint32_t prof_recover_us = 0;
	uint32_t prof_imu_us = 0;
	uint32_t prof_logic_us = 0;
	uint32_t prof_act_us = 0;
	uint32_t prof_telemetry_us = 0;
	uint32_t prof_state_us = 0;
	uint32_t prof_stuck_us = 0;
#define RUN_PROF_FLUSH()							\
	do {									\
		uint32_t prof_total_end = prof_now_cyc();			\
		run_prof_add(prof_elapsed_us(prof_total_start,		\
					     prof_total_end),		\
			     prof_sensors_us, prof_recover_us,		\
			     prof_imu_us, prof_logic_us, prof_act_us,	\
			     prof_telemetry_us, prof_state_us,		\
			     prof_stuck_us);				\
	} while (0)
#else
#define RUN_PROF_FLUSH() do { } while (0)
#endif

	/* Maneuver in progress — advance state machine, skip normal logic */
	if (mnv != MNV_NONE) {
#if IS_ENABLED(CONFIG_APP_RUN_PROFILING)
		prof_mark = prof_now_cyc();
#endif
		imu_update();
#if IS_ENABLED(CONFIG_APP_RUN_PROFILING)
		prof_imu_us = prof_elapsed_us(prof_mark, prof_now_cyc());
		prof_mark = prof_now_cyc();
#endif
		maneuver_tick(c);
#if IS_ENABLED(CONFIG_APP_RUN_PROFILING)
		prof_logic_us = prof_elapsed_us(prof_mark, prof_now_cyc());
#endif
		RUN_PROF_FLUSH();
		return;
	}

#if IS_ENABLED(CONFIG_APP_RUN_PROFILING)
	prof_mark = prof_now_cyc();
#endif
	int s[SENSOR_COUNT];
	sensors_get_distances(s);
#if IS_ENABLED(CONFIG_APP_RUN_PROFILING)
	prof_sensors_us = prof_elapsed_us(prof_mark, prof_now_cyc());
	prof_mark = prof_now_cyc();
#endif
	if (sensors_recovery_needed()) {
		(void)recover_sensors_while_stopped();
#if IS_ENABLED(CONFIG_APP_RUN_PROFILING)
		prof_recover_us = prof_elapsed_us(prof_mark, prof_now_cyc());
#endif
		RUN_PROF_FLUSH();
		return;
	}
#if IS_ENABLED(CONFIG_APP_RUN_PROFILING)
	prof_recover_us = prof_elapsed_us(prof_mark, prof_now_cyc());
	prof_mark = prof_now_cyc();
#endif
	imu_update();
#if IS_ENABLED(CONFIG_APP_RUN_PROFILING)
	prof_imu_us = prof_elapsed_us(prof_mark, prof_now_cyc());
	prof_mark = prof_now_cyc();
#endif

	/* ── Steering ──────────────────────────────────────────────────────── */
	bool f_l = s[IDX_FRONT_LEFT]  < c->front_obstacle_dist;
	bool f_r = s[IDX_FRONT_RIGHT] < c->front_obstacle_dist;
	int diff = wall_follow_diff(s, c->side_open_dist, c->all_close_dist);

	/* ── Speed ─────────────────────────────────────────────────────────── */
	int how_clear = (int)f_l + (int)f_r;
	float coef, spd;

	if (how_clear == 0) {
		coef = c->coe_clear;
		spd = c->spd_clear;
	} else {
		coef = c->coe_blocked;
		spd = c->spd_blocked;
	}

	int steer_cmd = clamp_steer_cmd((int)(diff * coef));
#if IS_ENABLED(CONFIG_APP_RUN_PROFILING)
	prof_logic_us = prof_elapsed_us(prof_mark, prof_now_cyc());
	prof_mark = prof_now_cyc();
#endif

	/* ── Actuation ─────────────────────────────────────────────────────── */
	guarded_steer(steer_cmd);
	guarded_speed_ms(spd);
	guarded_pid();
#if IS_ENABLED(CONFIG_APP_RUN_PROFILING)
	prof_act_us = prof_elapsed_us(prof_mark, prof_now_cyc());
	prof_mark = prof_now_cyc();
#endif

	/* ── Telemetry ─────────────────────────────────────────────────────── */
	if (should_send_run_csv(c->loop_ms)) {
		send_telemetry(s, steer_cmd, spd);
	}
#if IS_ENABLED(CONFIG_APP_RUN_PROFILING)
	prof_telemetry_us = prof_elapsed_us(prof_mark, prof_now_cyc());
	prof_mark = prof_now_cyc();
#endif

	/* ── RUN sub-state telemetry ───────────────────────────────────────── */
	int cur_state;
	if (stall_time > 0 && stuck_time == 0) {
		cur_state = RUN_STALL;
	} else if (stuck_time > 0) {
		cur_state = RUN_STUCK_WAIT;
	} else if (how_clear > 0) {
		cur_state = RUN_BLOCKED;
	} else {
		cur_state = RUN_CLEAR;
	}
	run_state = cur_state;

	if (++run_telem_div >= ts_ms_to_ticks(RUN_STATE_TELEM_MS, c->loop_ms)) {
		run_telem_div = 0;
		send_run_state(cur_state, stuck_time, turns,
			       how_clear, steer_cmd);
	}
#if IS_ENABLED(CONFIG_APP_RUN_PROFILING)
	prof_state_us = prof_elapsed_us(prof_mark, prof_now_cyc());
	prof_mark = prof_now_cyc();
#endif

	/* ── Stuck detection ───────────────────────────────────────────────── */
	bool c_fl = s[IDX_FRONT_LEFT]  < c->close_front_dist;
	bool c_fr = s[IDX_FRONT_RIGHT] < c->close_front_dist;
	float measured_speed = control_taho_get_speed();
	bool low_speed = measured_speed < 0.1f;
	bool blocked = c_fl || c_fr;

	/* Path 1: sensor-confirmed wall hit — fast trigger.
	 * Do not depend on tachometer speed here: encoder noise can make a
	 * physically stopped car look like it is still moving. */
	if (blocked) {
		stuck_time++;
	} else {
		stuck_time = 0;
	}
	if (ts_ticks_exceed_ms(stuck_time, c->stuck_thresh, c->loop_ms)) {
		dbg_ev("STUCK", "fl=%d,fr=%d,ticks=%d", s[IDX_FRONT_LEFT], s[IDX_FRONT_RIGHT],
		       stuck_time);
		maneuver_start_back(c);
#if IS_ENABLED(CONFIG_APP_RUN_PROFILING)
		prof_stuck_us = prof_elapsed_us(prof_mark, prof_now_cyc());
#endif
		RUN_PROF_FLUSH();
		return;
	}

	/* Path 2: motor stall (commanded but not moving) — slow trigger */
	if (c->stall_thresh > 0 && low_speed && spd > 0.05f) {
		stall_time++;
	} else {
		stall_time = 0;
	}
	if (ts_ticks_exceed_ms(stall_time, c->stall_thresh, c->loop_ms)) {
		dbg_ev("STALL", "spd=%.2f,tgt=%.2f", (double)measured_speed, (double)spd);
		stall_time = 0;
		maneuver_start_back(c);
#if IS_ENABLED(CONFIG_APP_RUN_PROFILING)
		prof_stuck_us = prof_elapsed_us(prof_mark, prof_now_cyc());
#endif
		RUN_PROF_FLUSH();
		return;
	}

	/* ── Wrong-direction detection ─────────────────────────────────────── */
	float speed = control_taho_get_speed();
	bool wrong_way = false;

	if (c->wrong_detect_mode == WRONG_DETECT_SENSOR) {
		int left = steer_distance(s[IDX_LEFT]);
		int right = steer_distance(s[IDX_RIGHT]);
		turns_sensor += (float)(right - left) * speed / 1000.0f *
				ts_accum_scale(c->loop_ms);
		turns_sensor = CLAMP(turns_sensor, -10000.0f, 80.0f);
		if (c->race_cw) {
			wrong_way = turns_sensor < c->wrong_sensor_thresh;
		} else {
			wrong_way = turns_sensor > -c->wrong_sensor_thresh;
		}
	} else {
		turns += imu_get_yaw_rate() * (c->loop_ms / 1000.0f);
		float decay = ts_decay_per_tick(0.97f, c->loop_ms);

		if (c->race_cw && turns < 0.0f) {
			turns *= decay;
		}
		if (!c->race_cw && turns > 0.0f) {
			turns *= decay;
		}
		turns = CLAMP(turns, -200.0f, 200.0f);
		wrong_way = c->race_cw ? (turns > c->wrong_dir_deg)
				       : (turns < -c->wrong_dir_deg);
	}

	if (wrong_way) {
		bool by_sensor = c->wrong_detect_mode == WRONG_DETECT_SENSOR;
		dbg_ev("WRONGDIR", "mode=%s,turns=%.1f", by_sensor ? "sensor" : "imu",
		       (double)(by_sensor ? turns_sensor : turns));
		if (c->wrong_maneuver_mode == WRONG_MANEUVER_BURST) {
			maneuver_start_burst(c);
		} else {
			maneuver_start_long(c);
		}
#if IS_ENABLED(CONFIG_APP_RUN_PROFILING)
		prof_stuck_us = prof_elapsed_us(prof_mark, prof_now_cyc());
#endif
		RUN_PROF_FLUSH();
		return;
	}
#if IS_ENABLED(CONFIG_APP_RUN_PROFILING)
	prof_stuck_us = prof_elapsed_us(prof_mark, prof_now_cyc());
#endif
	RUN_PROF_FLUSH();
#undef RUN_PROF_FLUSH
}

/* ─── work_monitor() — diagnostic mode: sensors + servo, no motor ─────────── */

static void work_monitor(void)
{
	struct car_settings c;
	settings_get_copy(&c);

	int s[SENSOR_COUNT];
	sensors_get_distances(s);
	imu_update();

	/* Steering uses the same wall-follow logic as work(), but no motor. */
	int diff = wall_follow_diff(s, c.side_open_dist, c.all_close_dist);
	int steer_val = clamp_steer_cmd((int)(diff * c.coe_clear));
	guarded_steer(steer_val);

	/* No motor — no speed, no PID, no stuck/wrong-dir detection */

	send_telemetry(s, steer_val, 0.0f);
}

static enum control_start_state get_start_state(void)
{
	enum control_start_state st;
	k_mutex_lock(&start_state_mutex, K_FOREVER);
	st = start_state;
	k_mutex_unlock(&start_state_mutex);
	return st;
}

static bool is_start_cancelled(uint64_t generation)
{
	bool cancelled;
	k_mutex_lock(&start_state_mutex, K_FOREVER);
	cancelled = generation != mode_generation || (start_state != CTRL_START_COUNTDOWN) ||
		    start_cancel_requested;
	k_mutex_unlock(&start_state_mutex);
	return cancelled;
}

/* ─── Control thread ──────────────────────────────────────────────────────── */

static void control_step(const struct car_settings *c, int64_t now)
{
	run_tick_ms = ts_safe_loop_ms(c->loop_ms);
	dbg_tick_begin();
	blackbox_tick_begin();
	check_battery_cutoff(c, now);

	k_mutex_lock(&start_state_mutex, K_FOREVER);
	uint64_t generation = mode_generation;
	bool drv_active = drv_enabled && manual_mode;
	bool running = start_state == CTRL_START_RUNNING;
	bool countdown = start_state == CTRL_START_COUNTDOWN;
	bool monitor = monitor_mode;
	bool recovering = recovery_pending;
	int steer = manual_steer;
	float speed = manual_speed;
	bool cutoff = cutoff_active;
	bool drv = drv_enabled;
	k_mutex_unlock(&start_state_mutex);

	if (generation != work_generation) {
		mnv_enter(MNV_NONE);
		stuck_time = 0;
		stall_time = 0;
		turns = 0.0f;
		turns_sensor = 0.0f;
		run_telem_div = 0;
		run_csv_telem_div = 0;
		work_generation = generation;
		if (monitor || countdown || running) {
			imu_reset_heading();
		}
	}
	bool recover = recovering || sensors_recovery_needed();
	enum dbg_mode mode = dbg_mode_classify(recover, monitor, running, drv_active, countdown);
	dbg_mode(mode);
	if (!recover) {
		backoff_stopped = false;
	}
	if (recover) {
		(void)recover_sensors_while_stopped();
	} else if (monitor) {
		work_monitor();
	} else if (running) {
		work(c);
	} else if (drv_active) {
		int distances[SENSOR_COUNT];
		sensors_get_distances(distances);
		imu_update();
		guarded_steer(steer);
		guarded_speed_ms(speed);
		guarded_pid();
		if (should_send_run_csv(c->loop_ms))
			send_telemetry(distances, steer, speed);
	} else {
		/* Includes countdown: acquisition continues independently. */
		send_idle_telemetry();
	}
	struct dbg_tick_info info = {
		.mode = mode, .mnv_phase = mnv,
		.turns = c->wrong_detect_mode == WRONG_DETECT_SENSOR ? turns_sensor : turns,
		.cutoff = cutoff, .drv = drv};
	dbg_tick(&info);
	blackbox_tick(&info);
}

static void control_thread(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	struct car_settings c;
	settings_get_copy(&c);
	LOG_INF("Control thread started (period=%d ms)", c.loop_ms);

	/* This thread is the watchdog's only feeder (see failsafe.h). */
	(void)failsafe_wdt_start();
	int64_t next_loop = k_uptime_get();

	while (1) {
#if DT_HAS_ALIAS(led0)
		gpio_pin_toggle_dt(&heartbeat_led);
#endif

		int64_t now = failsafe_sleep_until(next_loop);
		fault_inject_control_tick(); /* $FI:HANG=control (bench only) */
		settings_get_copy(&c);
		next_loop = (next_loop + c.loop_ms > now)
			    ? next_loop + c.loop_ms
			    : now + c.loop_ms;

		control_step(&c, now);
		wdt_feed_from_control(); /* end of tick: the single feed point */
	}
}

/* ─── Public API ──────────────────────────────────────────────────────────── */

void control_init(void)
{
#if DT_HAS_ALIAS(led0)
	if (gpio_is_ready_dt(&heartbeat_led)) {
		gpio_pin_configure_dt(&heartbeat_led, GPIO_OUTPUT_INACTIVE);
	}
#endif

	k_thread_create(&timeout_thread_data, timeout_stack, K_THREAD_STACK_SIZEOF(timeout_stack),
			timeout_thread, NULL, NULL, NULL, 1, 0, K_NO_WAIT);
	k_thread_name_set(&timeout_thread_data, "manual_timeout");

	k_thread_create(&control_thread_data, control_stack,
			K_THREAD_STACK_SIZEOF(control_stack),
			control_thread, NULL, NULL, NULL,
			CONFIG_APP_CONTROL_PRIORITY, 0, K_NO_WAIT);
	k_thread_name_set(&control_thread_data, "control");

	k_mutex_lock(&start_state_mutex, K_FOREVER);
	control_ready = true;
	k_mutex_unlock(&start_state_mutex);
	LOG_INF("Control thread created");
}

bool control_is_ready(void)
{
	k_mutex_lock(&start_state_mutex, K_FOREVER);
	bool ready = control_ready;
	k_mutex_unlock(&start_state_mutex);
	return ready;
}

/* The bridge needs the car provably still for minutes: idle (no RUN,
 * countdown, MONITOR, $DRV, held raw output, recovery) and no $TEST. Motion
 * entry points all gate on control_ready, so clearing it blocks WiFi, UART0
 * and OLED menu starts alike; the control thread keeps ticking (watchdog). */
bool control_try_flash_lock(void)
{
	k_mutex_lock(&start_state_mutex, K_FOREVER);
	bool ok = control_ready && !flash_locked && start_state == CTRL_START_IDLE &&
		  !monitor_mode && !drv_enabled && !manual_mode && !recovery_pending &&
		  !recovery_active && !raw_hold && !test_guard_running();
	if (ok) {
		neutralize_locked(); /* ESC neutral, servo centre, PID reset */
		control_ready = false;
		flash_locked = true;
	}
	k_mutex_unlock(&start_state_mutex);
	return ok;
}

void control_flash_unlock(void)
{
	k_mutex_lock(&start_state_mutex, K_FOREVER);
	if (flash_locked) {
		flash_locked = false;
		control_ready = true;
	}
	k_mutex_unlock(&start_state_mutex);
}

bool control_is_running(void)
{
	return get_start_state() == CTRL_START_RUNNING;
}

bool control_is_countdown(void)
{
	return get_start_state() == CTRL_START_COUNTDOWN;
}

bool control_request_start(void)
{
	bool accepted = false;
	bool blind = sensors_block_motion();
	k_mutex_lock(&start_state_mutex, K_FOREVER);
	if (!blind && control_ready && start_state == CTRL_START_IDLE && !recovery_pending &&
	    !recovery_active && !cutoff_active && !test_guard_running()) {
		neutralize_locked();
		start_state = CTRL_START_COUNTDOWN;
		start_cancel_requested = false;
		accepted = true;
	}
	k_mutex_unlock(&start_state_mutex);
	return accepted;
}

void control_cancel_start_request(void)
{
	k_mutex_lock(&start_state_mutex, K_FOREVER);
	if (start_state == CTRL_START_COUNTDOWN) {
		neutralize_locked();
	}
	k_mutex_unlock(&start_state_mutex);
}

void control_cmd_start(void)
{
	k_mutex_lock(&start_state_mutex, K_FOREVER);
	uint64_t generation = mode_generation;
	bool countdown = start_state == CTRL_START_COUNTDOWN;
	k_mutex_unlock(&start_state_mutex);
	if (!countdown)
		return;

	/* 5-second countdown — idle telemetry flows */
	int64_t start_at = k_uptime_get() + 5000;
	while (k_uptime_get() < start_at) {
		if (is_start_cancelled(generation)) {
			return;
		}
		struct car_settings c;
		settings_get_copy(&c);
		k_msleep(c.loop_ms);
	}

	bool entered_run = false;
	k_mutex_lock(&start_state_mutex, K_FOREVER);
	if (generation == mode_generation && start_state == CTRL_START_COUNTDOWN &&
	    !start_cancel_requested && !recovery_pending && !recovery_active && !cutoff_active) {
		start_state = CTRL_START_RUNNING;
		entered_run = true;
	}
	k_mutex_unlock(&start_state_mutex);

	if (!entered_run) {
		return;
	}

	display_notify_run_state(true);
	buzzer_play(BUZZER_RUN_START);
	wifi_cmd_send("$STS:RUN\n");
}

void control_cmd_monitor(void)
{
	bool blind = sensors_block_motion();
	k_mutex_lock(&start_state_mutex, K_FOREVER);
	bool ok = !blind && control_ready && !recovery_pending && !recovery_active && !cutoff_active &&
		  !test_guard_running();
	if (ok) {
		neutralize_locked();
		monitor_mode = true;
	}
	k_mutex_unlock(&start_state_mutex);
	if (!ok) {
		wifi_cmd_send("$NAK:busy\n");
		return;
	}
	wifi_cmd_send("$ACK\n");
	wifi_cmd_send("$STS:MONITOR\n");
}

bool control_is_monitor(void)
{
	k_mutex_lock(&start_state_mutex, K_FOREVER);
	bool monitor = monitor_mode;
	k_mutex_unlock(&start_state_mutex);
	return monitor;
}

/* No motion mode, countdown, manual enable or recovery. A latched battery
 * cutoff counts as idle: actuators are already neutral. */
bool control_is_idle(void)
{
	k_mutex_lock(&start_state_mutex, K_FOREVER);
	bool idle = start_state == CTRL_START_IDLE && !monitor_mode && !drv_enabled &&
		    !manual_mode && !recovery_pending && !recovery_active && !raw_hold;
	k_mutex_unlock(&start_state_mutex);
	return idle;
}

bool control_is_busy(void)
{
	k_mutex_lock(&start_state_mutex, K_FOREVER);
	bool busy = recovery_pending || recovery_active || cutoff_active ||
		    test_guard_running();
	k_mutex_unlock(&start_state_mutex);
	return busy;
}

/* Atomic with every mode entry: those refuse while test_guard_running(). */
bool control_try_begin_test(uint32_t epoch)
{
	k_mutex_lock(&start_state_mutex, K_FOREVER);
	bool ok = control_ready && start_state == CTRL_START_IDLE && !monitor_mode &&
		  !drv_enabled && !manual_mode && !recovery_pending && !recovery_active &&
		  !cutoff_active && !raw_hold && test_guard_begin(epoch);
	k_mutex_unlock(&start_state_mutex);
	return ok;
}

/* Caller holds start_state_mutex. True when stop_locked() would stop or abort
 * something. A repeated $STOP on a parked car (the ESP bridge re-asserts it
 * about once a second during OTA) must stay silent (UMB-71). */
static bool stop_is_active_locked(void)
{
	struct car_pid_debug out;
	car_pid_get_debug(&out);
	return start_state != CTRL_START_IDLE || monitor_mode || drv_enabled || manual_mode ||
	       recovery_pending || recovery_active || raw_hold || test_guard_running() ||
	       out.esc_us != NEUTRAL_SPEED || out.steer != 0;
}

void control_cmd_stop(const char *src)
{
	k_mutex_lock(&start_state_mutex, K_FOREVER);
	bool was_active = stop_is_active_locked();
	stop_locked(src);
	k_mutex_unlock(&start_state_mutex);
	dbg_ev("STOP", "src=%s", src);
	display_notify_run_state(false);
	if (was_active)
		buzzer_play(BUZZER_STOP);
	wifi_cmd_send("$ACK\n");
	wifi_cmd_send("$STS:STOP\n");
}

bool control_set_manual(int steer, float speed)
{
	if (steer < -1000 || steer > 1000 || !isfinite(speed) || speed < 0 || speed > 5)
		return false;
	bool blind = sensors_block_motion();
	k_mutex_lock(&start_state_mutex, K_FOREVER);
	bool ok = !blind && control_ready && drv_enabled && !recovery_pending && !recovery_active &&
		  !cutoff_active;
	if (ok) {
		/* Only entering manual invalidates pending work. A refresh while
		 * already manual must not: the tick treats a new generation as a
		 * mode change and would reset the CSV divider (UMB-43). */
		if (!manual_mode)
			mode_generation++;
		manual_steer = steer;
		manual_speed = speed;
		manual_mode = true;
		last_drv_ms = k_uptime_get();
		k_sem_give(&timeout_wake);
	}
	k_mutex_unlock(&start_state_mutex);
	return ok;
}

bool control_set_drv_enabled(bool enabled)
{
	bool blind = enabled && sensors_block_motion();
	k_mutex_lock(&start_state_mutex, K_FOREVER);
	bool ok = !blind && (!enabled || (control_ready && !recovery_pending && !recovery_active &&
			       !cutoff_active && !test_guard_running()));
	if (ok) {
		neutralize_locked();
		drv_enabled = enabled;
	}
	k_mutex_unlock(&start_state_mutex);
	return ok;
}

bool control_request_recovery(void)
{
	k_mutex_lock(&start_state_mutex, K_FOREVER);
	bool ok = control_ready && !recovery_pending && !recovery_active;
	if (ok) {
		stop_locked("recover");
		recovery_pending = true;
	}
	k_mutex_unlock(&start_state_mutex);
	if (ok)
		display_notify_run_state(false);
	return ok;
}

/* Raw bench output ($ESC/$SRV): idle only (a held raw output may be
 * refreshed), respects safety inhibits, neutralized 500 ms after the last
 * command by the manual timeout thread (UMB-10). */
static bool bench_write(bool esc, int value)
{
	bool blind = sensors_block_motion(); /* $ESC and $SRV/$SRVCAL alike */
	k_mutex_lock(&start_state_mutex, K_FOREVER);
	bool ok = !blind && control_ready && !recovery_pending && !recovery_active && !cutoff_active &&
		  start_state == CTRL_START_IDLE && !drv_enabled && !manual_mode &&
		  !monitor_mode && !test_guard_running();
	if (ok) {
		if (esc)
			car_write_esc_us(value);
		else
			car_write_servo_raw(value);
		raw_hold = true;
		last_raw_ms = k_uptime_get();
		k_sem_give(&timeout_wake);
	}
	k_mutex_unlock(&start_state_mutex);
	return ok;
}

bool control_bench_esc(int value)
{
	return bench_write(true, value);
}

bool control_bench_servo(int value)
{
	return bench_write(false, value);
}

#ifdef CONFIG_APP_SERVO_CAL
/* $SRVCAL: the caller validated 0..180 (mechanical range, not MNP..XNP);
 * same idle gate and 500 ms hold as $SRV. */
bool control_bench_servo_cal(int angle)
{
	return bench_write(false, angle);
}
#endif
