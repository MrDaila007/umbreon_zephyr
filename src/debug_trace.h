#pragma once

#include <stdbool.h>
#include <stdint.h>

/* ─── Debug event log ($EV) and extended telemetry ($D1/$D2) ─────────────── */
/* Thread context: any thread (control, wifi_cmd, wifi_async, display,
 * manual-timeout, sensor). Never call from ISR: output goes through the
 * mutex-protected, non-blocking wifi_cmd_send() ring. When the Kconfig
 * options are disabled the API compiles to no-ops, so call sites need no
 * #ifdef. */

#define DBG_EV_BUF_SIZE 160

enum dbg_mode {
	DBG_MODE_IDLE = 0,
	DBG_MODE_COUNTDOWN,
	DBG_MODE_RUN,
	DBG_MODE_MANUAL,
	DBG_MODE_MONITOR,
	DBG_MODE_RECOVERY,
};

/* Control-thread-owned values; everything else is read by debug_trace.c
 * through read-only getters. */
struct dbg_tick_info {
	enum dbg_mode mode;
	int mnv_phase; /* enum mnv_phase */
	float turns;
	bool cutoff; /* battery cutoff latched */
	bool drv;    /* $DRVEN manual drive enabled */
};

/* Same priority order as control_step() dispatch. */
static inline enum dbg_mode dbg_mode_classify(bool recovery, bool monitor, bool running,
					      bool manual, bool countdown)
{
	return recovery ? DBG_MODE_RECOVERY
	       : monitor ? DBG_MODE_MONITOR
	       : running ? DBG_MODE_RUN
	       : manual ? DBG_MODE_MANUAL
	       : countdown ? DBG_MODE_COUNTDOWN
			   : DBG_MODE_IDLE;
}

/* $DBG command tail after "$DBG": "?" or ":<0..2>". Always available so
 * disabled builds answer $NAK:disabled. Sends the reply itself. */
void dbg_cmd(const char *arg);

#ifdef CONFIG_APP_DEBUG_EVENTS
/* Emit "$EV:<uptime_ms>,<code>[,<payload>]\n"; fmt may be NULL. Payload is
 * comma-separated k=v pairs and is truncated to keep the line complete. */
void dbg_ev(const char *code, const char *fmt, ...) __attribute__((format(printf, 2, 3)));
/* Control thread only: MODE event when the mode differs from the last one. */
void dbg_mode(enum dbg_mode mode);
/* Control thread only: MNV event with current steering request and ESC µs. */
void dbg_mnv(int phase);
#else
static inline void dbg_ev(const char *code, const char *fmt, ...)
{
	(void)code;
	(void)fmt;
}
static inline void dbg_mode(enum dbg_mode mode)
{
	(void)mode;
}
static inline void dbg_mnv(int phase)
{
	(void)phase;
}
#endif

#ifdef CONFIG_APP_DEBUG_TELEMETRY
/* Current $DBG level (0..2). Not persisted. */
int dbg_level_get(void);
/* Control thread only: mark the start of a control tick body. */
void dbg_tick_begin(void);
/* Control thread only: emit $D1 (level>=1) and $D2 (level 2) while
 * RUN/MANUAL/MONITOR, then record this tick body's duration. */
void dbg_tick(const struct dbg_tick_info *info);
#else
static inline int dbg_level_get(void)
{
	return 0;
}
static inline void dbg_tick_begin(void)
{
}
static inline void dbg_tick(const struct dbg_tick_info *info)
{
	(void)info;
}
#endif

/* Names for logs/tests; "?" when out of range. */
const char *dbg_mnv_name(int phase);
const char *dbg_mode_name(enum dbg_mode mode);
