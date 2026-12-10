#pragma once

#include <stdbool.h>
#include <stdint.h>

/* ─── Fail-safe: fatal handler, single-feeder watchdog, reset cause ───────── */
/*
 * Watchdog rule (UMB-3): the hardware watchdog is started by, and fed ONLY
 * by, the control thread — once at the end of every control tick. No other
 * thread may feed it; wdt_feed_from_control() refuses (and counts) calls
 * from any other thread. A hung control loop therefore resets the MCU
 * within CONFIG_APP_WDT_TIMEOUT_MS. Long operations on other threads
 * (tests, ESC calibration, countdown, IMU calibration, $SAVE) need no feed
 * because the control thread keeps ticking during them.
 *
 * Interim exception (to be removed by UMB-5): ToF array recovery still runs
 * inside the control thread for 1-2 s, so sensors.c feeds between sensor
 * restarts through the same helper, which only works on the control thread.
 */

enum fs_reset_cause {
	FS_RESET_OTHER = 0,
	FS_RESET_POR,
	FS_RESET_PIN,
	FS_RESET_SOFTWARE,
	FS_RESET_WATCHDOG,
	FS_RESET_BROWNOUT,
	FS_RESET_DEBUG,
	FS_RESET_COUNT,
};

/* Lowercase protocol token ("watchdog", "software", ...); "other" if unknown. */
const char *failsafe_reset_cause_name(enum fs_reset_cause cause);

/* hwinfo_flags: Zephyr RESET_* bits. sw_marker: the fail-safe handler
 * requested the reboot (RP2350 hwinfo cannot report SYSRESETREQ).
 * wdt_timer: RP2350 WATCHDOG.REASON timer bit. Pure. */
enum fs_reset_cause failsafe_classify_reset(uint32_t hwinfo_flags, bool sw_marker,
					    bool wdt_timer);

/* Register snapshot taken in the fatal handler (0 when unavailable). */
struct failsafe_fault_info {
	uint32_t pc;
	uint32_t lr;
	uint32_t xpsr;
	uint32_t cfsr;
	uint32_t hfsr;
	uint32_t mmfar;
	uint32_t bfar;
	uint32_t uptime_ms;
	const char *thread; /* may be NULL */
};

struct failsafe_hooks {
	void (*neutral)(void);
	void (*record)(unsigned int reason, const struct failsafe_fault_info *info);
	void (*reboot)(void);
};

/* Fatal policy, independent of the CPU: actuators neutral FIRST, then the
 * black-box record, then reboot. NULL hooks are skipped. */
void failsafe_on_fatal(unsigned int reason, const struct failsafe_fault_info *info,
		       const struct failsafe_hooks *hooks);

/* Pure ownership check used by wdt_feed_from_control(). */
static inline bool failsafe_feed_allowed(const void *current, const void *owner)
{
	return owner != (const void *)0 && current == owner;
}

/* Control thread only: record the caller as the sole feeder and start the
 * hardware watchdog (CONFIG_APP_WDT_TIMEOUT_MS). Returns 0 or -errno. */
int failsafe_wdt_start(void);

/* Feed iff the caller is the registered control thread. Returns false and
 * counts a refusal otherwise (also before failsafe_wdt_start()). */
bool wdt_feed_from_control(void);

/* Refused feed attempts since boot (diagnostic). */
uint32_t failsafe_wdt_refusals(void);

/* Control thread: sleep until the absolute uptime deadline. When the period
 * exceeds half the watchdog window ($SET:LMS up to 1000 ms) the sleep is
 * sliced and the control thread feeds between slices. Returns uptime. */
int64_t failsafe_sleep_until(int64_t deadline_ms);

/* Boot (main thread, before any other module uses the black box): read and
 * clear the hardware reset cause, classify it, and hand it to the black box.
 * prev_fault is true when a fatal-error record from the previous session is
 * preserved. */
void failsafe_boot(void);
enum fs_reset_cause failsafe_reset_cause(void);
bool failsafe_prev_fault(void);
