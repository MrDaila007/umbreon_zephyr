/*
 * failsafe.c — fatal-error handler, single-feeder watchdog, reset cause
 *
 * Single-feeder rule: see failsafe.h. failsafe_wdt_start() and every feed
 * run on the control thread; wdt_feed_from_control() refuses other threads.
 *
 * Fatal path (k_sys_fatal_error_handler, interrupts locked):
 *   1. ESC + servo neutral via car_failsafe_neutral(): pwm_set_cycles() with
 *      cycle counts precomputed at car_init(). The RP2350 PWM driver's
 *      set_cycles is a lock-free sequence of slice register writes (no
 *      kernel objects, no clock-control query), so it is safe here; the
 *      nanosecond pwm_set_pulse_dt() path is avoided because it queries the
 *      clock-control driver.
 *   2. Black-box fault record (registers, thread, uptime) + reboot marker.
 *   3. sys_reboot(SYS_REBOOT_COLD) (NVIC_SystemReset on Cortex-M33).
 * Zephyr v4.4 has no CONFIG_RESET_ON_FATAL_ERROR (an nRF Connect SDK symbol),
 * so this handler is the only reset path; without it the default handler
 * halts the CPU while the PWM keeps the last ESC/servo pulse.
 */

#include "failsafe.h"
#include "blackbox.h"
#include "car.h"

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/hwinfo.h>
#include <zephyr/drivers/watchdog.h>
#include <zephyr/sys/reboot.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/util.h>
#include <zephyr/logging/log.h>
#include <errno.h>

#if defined(CONFIG_SOC_SERIES_RP2350)
#include <zephyr/init.h>
#include <hardware/structs/watchdog.h>
#endif

LOG_MODULE_REGISTER(failsafe, LOG_LEVEL_INF);

/* Slice for long control sleeps: two feeds per watchdog window. */
#define FAILSAFE_SLEEP_SLICE_MS (CONFIG_APP_WDT_TIMEOUT_MS / 2)

/* ─── Fatal policy ───────────────────────────────────────────────────────── */

void failsafe_on_fatal(unsigned int reason, const struct failsafe_fault_info *info,
		       const struct failsafe_hooks *hooks)
{
	static const struct failsafe_fault_info none;

	if (!hooks) {
		return;
	}
	if (hooks->neutral) {
		hooks->neutral();
	}
	if (hooks->record) {
		hooks->record(reason, info ? info : &none);
	}
	if (hooks->reboot) {
		hooks->reboot();
	}
}

/* ─── Reset cause ────────────────────────────────────────────────────────── */

static const char *const cause_names[FS_RESET_COUNT] = {
	[FS_RESET_OTHER] = "other",       [FS_RESET_POR] = "por",
	[FS_RESET_PIN] = "pin",           [FS_RESET_SOFTWARE] = "software",
	[FS_RESET_WATCHDOG] = "watchdog", [FS_RESET_BROWNOUT] = "brownout",
	[FS_RESET_DEBUG] = "debug",
};

const char *failsafe_reset_cause_name(enum fs_reset_cause cause)
{
	if ((unsigned int)cause >= FS_RESET_COUNT) {
		return "other";
	}
	return cause_names[cause];
}

/* RP2350 CHIP_RESET only records chip-level resets: a PSM watchdog reset or
 * SYSRESETREQ leaves the older POR/RUN bit set, so the software marker and
 * the watchdog reason are checked before the hwinfo pin/POR bits. */
enum fs_reset_cause failsafe_classify_reset(uint32_t hwinfo_flags, bool sw_marker,
					    bool wdt_timer)
{
	if (sw_marker) {
		return FS_RESET_SOFTWARE;
	}
	if (wdt_timer || (hwinfo_flags & RESET_WATCHDOG)) {
		return FS_RESET_WATCHDOG;
	}
	if (hwinfo_flags & RESET_BROWNOUT) {
		return FS_RESET_BROWNOUT;
	}
	if (hwinfo_flags & RESET_SOFTWARE) {
		return FS_RESET_SOFTWARE;
	}
	if (hwinfo_flags & RESET_PIN) {
		return FS_RESET_PIN;
	}
	if (hwinfo_flags & RESET_DEBUG) {
		return FS_RESET_DEBUG;
	}
	if (hwinfo_flags & RESET_POR) {
		return FS_RESET_POR;
	}
	return FS_RESET_OTHER;
}

static enum fs_reset_cause boot_cause = FS_RESET_OTHER;
static bool boot_prev_fault;

static bool watchdog_reason_timer(void)
{
#if defined(CONFIG_SOC_SERIES_RP2350)
	return (watchdog_hw->reason & WATCHDOG_REASON_TIMER_BITS) != 0;
#else
	return false;
#endif
}

void failsafe_boot(void)
{
	uint32_t flags = 0;

	if (hwinfo_get_reset_cause(&flags) != 0) {
		flags = 0;
	}
	(void)hwinfo_clear_reset_cause(); /* -ENOSYS on RP2350 (read-only) */
	bool sw = blackbox_take_sw_marker();

	boot_cause = failsafe_classify_reset(flags, sw, watchdog_reason_timer());
	(void)blackbox_boot(boot_cause);
	boot_prev_fault = blackbox_has_fault();
}

enum fs_reset_cause failsafe_reset_cause(void)
{
	return boot_cause;
}

bool failsafe_prev_fault(void)
{
	return boot_prev_fault;
}

#if defined(CONFIG_SOC_SERIES_RP2350)
/* sys_reboot() is SYSRESETREQ, which does not reset the RP2350 WATCHDOG
 * block: a timer armed by the previous session keeps counting and fires
 * ~0.5 s into boot (ToF init), long before the control thread re-arms it.
 * Bench 2026-12-10: $FI:FAULT gave a second, watchdog reset that consumed the
 * software marker and reported RST=WDT. A watchdog reset itself resets the
 * block through PSM WDSEL, so only soft resets leave it enabled. Stop it
 * before anything slow runs; failsafe_wdt_start() arms it again. */
static int failsafe_stop_stale_wdt(void)
{
	hw_clear_bits(&watchdog_hw->ctrl, WATCHDOG_CTRL_ENABLE_BITS);
	return 0;
}
SYS_INIT(failsafe_stop_stale_wdt, PRE_KERNEL_1, 0);
#endif

/* ─── Watchdog: control thread is the only feeder ────────────────────────── */

static const struct device *wdt_dev;
static int wdt_channel = -1;
static k_tid_t wdt_owner;
static atomic_t wdt_refused = ATOMIC_INIT(0);

int failsafe_wdt_start(void)
{
	k_tid_t self = k_current_get();

	if (wdt_owner) {
		return wdt_owner == self ? 0 : -EPERM;
	}
	wdt_owner = self;

	const struct device *dev = DEVICE_DT_GET(DT_NODELABEL(wdt0));

	if (!device_is_ready(dev)) {
		LOG_WRN("Watchdog not available");
		return -ENODEV;
	}

	struct wdt_timeout_cfg cfg = {
		.window.min = 0,
		.window.max = CONFIG_APP_WDT_TIMEOUT_MS,
		.callback = NULL,
		.flags = WDT_FLAG_RESET_SOC,
	};
	int ch = wdt_install_timeout(dev, &cfg);

	if (ch < 0) {
		LOG_ERR("Watchdog install failed: %d", ch);
		return ch;
	}
	int err = wdt_setup(dev, WDT_OPT_PAUSE_HALTED_BY_DBG);

	if (err) {
		LOG_ERR("Watchdog setup failed: %d", err);
		return err;
	}
	wdt_channel = ch;
	wdt_dev = dev;
	LOG_INF("Watchdog %d ms, fed by control thread only", CONFIG_APP_WDT_TIMEOUT_MS);
	return 0;
}

bool wdt_feed_from_control(void)
{
	if (!failsafe_feed_allowed(k_current_get(), wdt_owner)) {
		atomic_inc(&wdt_refused);
		return false;
	}
	if (wdt_dev) {
		(void)wdt_feed(wdt_dev, wdt_channel);
	}
	return true;
}

uint32_t failsafe_wdt_refusals(void)
{
	return (uint32_t)atomic_get(&wdt_refused);
}

int64_t failsafe_sleep_until(int64_t deadline_ms)
{
	int64_t now = k_uptime_get();

	while (now < deadline_ms) {
		k_msleep(MIN(deadline_ms - now, (int64_t)FAILSAFE_SLEEP_SLICE_MS));
		now = k_uptime_get();
		if (now < deadline_ms) {
			(void)wdt_feed_from_control();
		}
	}
	return now;
}

/* ─── Fatal error handler (target only) ──────────────────────────────────── */

#if defined(CONFIG_ARM)
#include <cmsis_core.h>
#include <zephyr/logging/log_ctrl.h>

static void fatal_reboot(void)
{
	blackbox_mark_sw_reboot();
	LOG_PANIC(); /* bench: flush the arch fault dump; no-op without logging */
	sys_reboot(SYS_REBOOT_COLD);
}

static const struct failsafe_hooks fatal_hooks = {
	.neutral = car_failsafe_neutral,
	.record = blackbox_record_fault,
	.reboot = fatal_reboot,
};

void k_sys_fatal_error_handler(unsigned int reason, const struct arch_esf *esf)
{
	(void)arch_irq_lock();

	struct failsafe_fault_info info = {
		.cfsr = SCB->CFSR,
		.hfsr = SCB->HFSR,
		.mmfar = SCB->MMFAR,
		.bfar = SCB->BFAR,
		.uptime_ms = k_uptime_get_32(),
	};
	if (esf) {
		info.pc = esf->basic.pc;
		info.lr = esf->basic.lr;
		info.xpsr = esf->basic.xpsr;
	}
	k_tid_t t = k_current_get();

	info.thread = t ? k_thread_name_get(t) : NULL;

	failsafe_on_fatal(reason, &info, &fatal_hooks);
	for (;;) {
		/* sys_reboot() does not return */
	}
}
#endif
