/*
 * debug_trace.c — $EV transition events, $DBG level, $D1/$D2 telemetry
 *
 * Output: wifi_cmd_send()/wifi_cmd_printf() (non-blocking TX ring, whole
 * lines or nothing). Event state (last mode) and tick timing belong to the
 * control thread; the level is an atomic shared with the wifi_cmd thread.
 * Telemetry only uses read-only getters and never advances estimators.
 */

#include "debug_trace.h"
#include "maneuver.h"
#include "wifi_cmd.h"
#include "car.h"
#include "tachometer.h"
#include "imu.h"
#include "sensors.h"
#include "settings.h"

#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/util.h>
#include <errno.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define DBG_LEVEL_MAX 2

static const char *const mnv_names[MNV_PHASE_COUNT] = {
	[MNV_NONE] = "NONE",
	[MNV_BACK_WAIT_STOP] = "BACK_WAIT_STOP",
	[MNV_BACK_BRAKE] = "BACK_BRAKE",
	[MNV_BACK_NEUTRAL] = "BACK_NEUTRAL",
	[MNV_BACK_REVERSE] = "BACK_REVERSE",
	[MNV_LONG_WAIT_STOP] = "LONG_WAIT_STOP",
	[MNV_LONG_BRAKE] = "LONG_BRAKE",
	[MNV_LONG_NEUTRAL] = "LONG_NEUTRAL",
	[MNV_LONG_REVERSE] = "LONG_REVERSE",
	[MNV_LONG_FORWARD] = "LONG_FORWARD",
	[MNV_BURST_STOP] = "BURST_STOP",
	[MNV_BURST_PRE_STEER] = "BURST_PRE_STEER",
	[MNV_BURST_FORWARD] = "BURST_FORWARD",
};

static const char *const mode_names[] = {
	[DBG_MODE_IDLE] = "IDLE",
	[DBG_MODE_COUNTDOWN] = "COUNTDOWN",
	[DBG_MODE_RUN] = "RUN",
	[DBG_MODE_MANUAL] = "MANUAL",
	[DBG_MODE_MONITOR] = "MONITOR",
	[DBG_MODE_RECOVERY] = "RECOVERY",
};

const char *dbg_mnv_name(int phase)
{
	if (phase < 0 || phase >= MNV_PHASE_COUNT || !mnv_names[phase]) {
		return "?";
	}
	return mnv_names[phase];
}

const char *dbg_mode_name(enum dbg_mode mode)
{
	if ((unsigned int)mode >= ARRAY_SIZE(mode_names)) {
		return "?";
	}
	return mode_names[mode];
}

/* ─── Events ──────────────────────────────────────────────────────────────── */

#ifdef CONFIG_APP_DEBUG_EVENTS
void dbg_ev(const char *code, const char *fmt, ...)
{
	char buf[DBG_EV_BUF_SIZE];
	int n = snprintf(buf, sizeof(buf), "$EV:%lld,%s", (long long)k_uptime_get(), code);

	if (n < 0) {
		return;
	}
	if (fmt && n < (int)sizeof(buf) - 2) {
		va_list args;

		buf[n++] = ',';
		va_start(args, fmt);
		int m = vsnprintf(buf + n, sizeof(buf) - n, fmt, args);
		va_end(args);
		if (m < 0) {
			return;
		}
		n += m;
	}
	/* Truncate, but always terminate the line. */
	n = MIN(n, (int)sizeof(buf) - 2);
	buf[n++] = '\n';
	buf[n] = '\0';
	wifi_cmd_send(buf);
}

static enum dbg_mode last_mode = DBG_MODE_IDLE;

void dbg_mode(enum dbg_mode mode)
{
	if (mode == last_mode) {
		return;
	}
	dbg_ev("MODE", "from=%s,to=%s", dbg_mode_name(last_mode), dbg_mode_name(mode));
	last_mode = mode;
}

void dbg_mnv(int phase)
{
	struct car_pid_debug pid;

	car_pid_get_debug(&pid);
	dbg_ev("MNV", "phase=%s,steer=%d,esc=%d", dbg_mnv_name(phase), pid.steer, pid.esc_us);
}
#endif

/* ─── Level command ──────────────────────────────────────────────────────── */

#ifdef CONFIG_APP_DEBUG_TELEMETRY
static atomic_t dbg_level = ATOMIC_INIT(0);

int dbg_level_get(void)
{
	return (int)atomic_get(&dbg_level);
}

/* Strict: one or more decimal digits only, full string, in range. */
static bool parse_level(const char *s, int *out)
{
	if (*s < '0' || *s > '9') {
		return false;
	}
	char *end;
	errno = 0;
	long v = strtol(s, &end, 10);
	if (errno || *end != '\0' || v < 0 || v > DBG_LEVEL_MAX) {
		return false;
	}
	*out = (int)v;
	return true;
}

void dbg_cmd(const char *arg)
{
	int level;

	if (strcmp(arg, "?") == 0) {
		wifi_cmd_printf("$DBG:%d\n", dbg_level_get());
	} else if (arg[0] == ':' && parse_level(arg + 1, &level)) {
		atomic_set(&dbg_level, level);
		wifi_cmd_send("$ACK\n");
	} else {
		wifi_cmd_send("$NAK:bad_value\n");
	}
}
#else
void dbg_cmd(const char *arg)
{
	ARG_UNUSED(arg);
	wifi_cmd_send("$NAK:disabled\n");
}
#endif

/* ─── Extended telemetry ─────────────────────────────────────────────────── */

#ifdef CONFIG_APP_DEBUG_TELEMETRY
/* Control thread only. */
static uint64_t tick_start_cyc;
static uint32_t tick_prev_us;

static uint64_t cycles_now(void)
{
#ifdef CONFIG_TIMER_HAS_64BIT_CYCLE_COUNTER
	return k_cycle_get_64();
#else
	return k_cycle_get_32();
#endif
}

static uint32_t cycles_to_us(uint64_t start, uint64_t end)
{
#ifdef CONFIG_TIMER_HAS_64BIT_CYCLE_COUNTER
	return (uint32_t)k_cyc_to_us_floor64(end - start);
#else
	return (uint32_t)k_cyc_to_us_floor64((uint32_t)((uint32_t)end - (uint32_t)start));
#endif
}

void dbg_tick_begin(void)
{
	tick_start_cyc = cycles_now();
}

static void send_d1(int64_t now, const struct dbg_tick_info *info)
{
	struct car_pid_debug pid;

	car_pid_get_debug(&pid);
	wifi_cmd_printf("$D1:%lld,%s,%s,%d,%d,%.2f,%.2f,%.2f,%.1f,%.1f,%.1f,%.1f,%.1f,%u,%u\n",
			(long long)now, dbg_mode_name(info->mode), dbg_mnv_name(info->mnv_phase),
			pid.steer, pid.esc_us, (double)taho_peek_control_speed(),
			(double)taho_peek_speed(), (double)pid.ref_applied, (double)pid.p,
			(double)pid.i, (double)pid.d, (double)imu_get_yaw_rate(),
			(double)info->turns, (unsigned int)tick_prev_us,
			(unsigned int)wifi_cmd_tx_drops());
}

/* Age in ms since the sample's host read; status = ST range status, -1 when
 * no complete sample is available since init/recovery. */
static void send_d2(int64_t now)
{
	struct sensors_snapshot s;
	long long age[SENSOR_COUNT];
	int st[SENSOR_COUNT];

	sensors_get_snapshot(&s);
	for (int i = 0; i < SENSOR_COUNT; i++) {
		const struct sensor_sample_info *v = &s.sample[i];

		age[i] = v->available ? (long long)(now - v->last_read_ms) : -1LL;
		st[i] = v->available ? (int)v->range_status : -1;
	}
	wifi_cmd_printf("$D2:%lld,%lld,%lld,%lld,%lld,%lld,%lld,%d,%d,%d,%d,%d,%d,%d\n",
			(long long)now, age[0], age[1], age[2], age[3], age[4], age[5], st[0],
			st[1], st[2], st[3], st[4], st[5], s.online);
}

void dbg_tick(const struct dbg_tick_info *info)
{
	int level = dbg_level_get();
	bool active = info->mode == DBG_MODE_RUN || info->mode == DBG_MODE_MANUAL ||
		      info->mode == DBG_MODE_MONITOR;

	if (level >= 1 && active) {
		int64_t now = k_uptime_get();

		send_d1(now, info);
		if (level >= 2) {
			send_d2(now);
		}
	}
	tick_prev_us = cycles_to_us(tick_start_cyc, cycles_now());
}
#endif
