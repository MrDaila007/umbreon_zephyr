/* Real fail-safe policy, watchdog ownership and reset-cause code; the
 * watchdog/hwinfo drivers and the black box are faked at their boundary. */
#define CONFIG_APP_BLACKBOX 1
#include <fake_zephyr.h>
#include "../src/failsafe.c"

static int feeds, installs, setups;
static int64_t feed_at[64];
static struct wdt_timeout_cfg installed;
static uint32_t hw_flags;
static int hw_cleared;
static bool sw_marker;
static enum fs_reset_cause booted_cause;
static bool frozen_fault;

int wdt_install_timeout(const struct device *d, const struct wdt_timeout_cfg *cfg)
{
	ARG_UNUSED(d);
	installs++;
	installed = *cfg;
	return 0;
}
int wdt_setup(const struct device *d, uint8_t options)
{
	ARG_UNUSED(d);
	ARG_UNUSED(options);
	setups++;
	return 0;
}
int wdt_feed(const struct device *d, int channel)
{
	ARG_UNUSED(d);
	ARG_UNUSED(channel);
	if (feeds < (int)ARRAY_SIZE(feed_at))
		feed_at[feeds] = k_uptime_get();
	feeds++;
	return 0;
}
int hwinfo_get_reset_cause(uint32_t *cause)
{
	*cause = hw_flags;
	return 0;
}
int hwinfo_clear_reset_cause(void)
{
	hw_cleared++;
	return -ENOSYS; /* RP2350: read-only register */
}
bool blackbox_take_sw_marker(void)
{
	bool v = sw_marker;
	sw_marker = false;
	return v;
}
bool blackbox_boot(enum fs_reset_cause cause)
{
	booted_cause = cause;
	return frozen_fault;
}
bool blackbox_has_fault(void)
{
	return frozen_fault;
}

/* ── Fatal policy ordering ─────────────────────────────────────────────── */
static char order[8];
static int order_len;
static unsigned int rec_reason;
static struct failsafe_fault_info rec_info;
static void hook_neutral(void)
{
	order[order_len++] = 'N';
}
static void hook_record(unsigned int reason, const struct failsafe_fault_info *info)
{
	order[order_len++] = 'R';
	rec_reason = reason;
	rec_info = *info;
}
static void hook_reboot(void)
{
	order[order_len++] = 'B';
}

static void fatal_policy(void)
{
	const struct failsafe_hooks hooks = {hook_neutral, hook_record, hook_reboot};
	struct failsafe_fault_info info = {.pc = 0x10002000, .lr = 0x10003001, .cfsr = 0x100,
					   .thread = "control", .uptime_ms = 777};
	failsafe_on_fatal(4, &info, &hooks);
	assert(order_len == 3 && memcmp(order, "NRB", 3) == 0);
	assert(rec_reason == 4 && rec_info.pc == 0x10002000 && rec_info.cfsr == 0x100);
	assert(strcmp(rec_info.thread, "control") == 0 && rec_info.uptime_ms == 777);
	/* Missing hooks are skipped; neutral still precedes reboot. */
	order_len = 0;
	failsafe_on_fatal(0, &info, &(struct failsafe_hooks){hook_neutral, NULL, hook_reboot});
	assert(order_len == 2 && memcmp(order, "NB", 2) == 0);
	order_len = 0;
	failsafe_on_fatal(0, NULL, &(struct failsafe_hooks){hook_neutral, hook_record, NULL});
	assert(order_len == 2 && memcmp(order, "NR", 2) == 0 && rec_info.pc == 0);
	failsafe_on_fatal(0, NULL, NULL); /* must not crash */
}

/* ── Single-feeder watchdog ────────────────────────────────────────────── */
static struct k_thread control_thread_obj, wifi_thread_obj;

static void single_feeder(void)
{
	assert(failsafe_feed_allowed(&control_thread_obj, &control_thread_obj));
	assert(!failsafe_feed_allowed(&wifi_thread_obj, &control_thread_obj));
	assert(!failsafe_feed_allowed(NULL, NULL));

	/* Before start nobody may feed. */
	fake_current_thread = &control_thread_obj;
	assert(!wdt_feed_from_control() && feeds == 0 && failsafe_wdt_refusals() == 1);

	assert(failsafe_wdt_start() == 0);
	assert(installs == 1 && setups == 1);
	assert(installed.window.min == 0 && installed.window.max == CONFIG_APP_WDT_TIMEOUT_MS);
	assert(installed.flags == WDT_FLAG_RESET_SOC);
	assert(wdt_feed_from_control() && feeds == 1);

	/* Any other thread is refused and counted. */
	fake_current_thread = &wifi_thread_obj;
	assert(!wdt_feed_from_control() && feeds == 1 && failsafe_wdt_refusals() == 2);
	/* A second start from another thread cannot steal ownership. */
	assert(failsafe_wdt_start() == -EPERM && installs == 1);
	assert(!wdt_feed_from_control());
	fake_current_thread = &control_thread_obj;
	assert(wdt_feed_from_control() && feeds == 2);
	/* Restart from the owner is a no-op. */
	assert(failsafe_wdt_start() == 0 && installs == 1);
}

/* Long LMS: the control thread still feeds well inside the window. */
static void sliced_sleep(void)
{
	fake_current_thread = &control_thread_obj;
	feeds = 0;
	fake_now_ms = 1000;
	int64_t now = failsafe_sleep_until(2000); /* $SET:LMS=1000 */
	assert(now == 2000);
	assert(feeds >= 3);
	int64_t last = 1000;
	for (int i = 0; i < feeds; i++) {
		assert(feed_at[i] - last <= CONFIG_APP_WDT_TIMEOUT_MS / 2);
		last = feed_at[i];
	}
	assert(2000 - last <= CONFIG_APP_WDT_TIMEOUT_MS / 2);
	/* Normal 40 ms period: one sleep, no extra feed (feed is at tick end). */
	feeds = 0;
	assert(failsafe_sleep_until(2040) == 2040 && feeds == 0);
	/* Deadline already passed: no sleep. */
	assert(failsafe_sleep_until(100) == 2040 && feeds == 0);
}

/* ── Reset cause ───────────────────────────────────────────────────────── */
static void reset_cause_mapping(void)
{
	static const char *const names[FS_RESET_COUNT] = {
		[FS_RESET_OTHER] = "other",       [FS_RESET_POR] = "por",
		[FS_RESET_PIN] = "pin",           [FS_RESET_SOFTWARE] = "software",
		[FS_RESET_WATCHDOG] = "watchdog", [FS_RESET_BROWNOUT] = "brownout",
		[FS_RESET_DEBUG] = "debug",
	};
	for (int i = 0; i < FS_RESET_COUNT; i++)
		assert(strcmp(failsafe_reset_cause_name((enum fs_reset_cause)i), names[i]) == 0);
	assert(strcmp(failsafe_reset_cause_name(FS_RESET_COUNT), "other") == 0);
	assert(strcmp(failsafe_reset_cause_name((enum fs_reset_cause)-1), "other") == 0);

	assert(failsafe_classify_reset(0, false, false) == FS_RESET_OTHER);
	assert(failsafe_classify_reset(RESET_POR, false, false) == FS_RESET_POR);
	assert(failsafe_classify_reset(RESET_PIN, false, false) == FS_RESET_PIN);
	assert(failsafe_classify_reset(RESET_BROWNOUT, false, false) == FS_RESET_BROWNOUT);
	assert(failsafe_classify_reset(RESET_DEBUG, false, false) == FS_RESET_DEBUG);
	assert(failsafe_classify_reset(RESET_SOFTWARE, false, false) == FS_RESET_SOFTWARE);
	assert(failsafe_classify_reset(RESET_WATCHDOG, false, false) == FS_RESET_WATCHDOG);
	assert(failsafe_classify_reset(RESET_SECURITY, false, false) == FS_RESET_OTHER);
	/* RP2350: a watchdog reset leaves the older POR/RUN bit in CHIP_RESET. */
	assert(failsafe_classify_reset(RESET_POR, false, true) == FS_RESET_WATCHDOG);
	assert(failsafe_classify_reset(RESET_PIN | RESET_WATCHDOG, false, false) ==
	       FS_RESET_WATCHDOG);
	/* SYSRESETREQ is invisible to RP2350 hwinfo: the marker wins, also over a
	 * stale watchdog reason from an earlier reset. */
	assert(failsafe_classify_reset(RESET_POR, true, true) == FS_RESET_SOFTWARE);
	assert(failsafe_classify_reset(RESET_BROWNOUT | RESET_PIN, false, false) ==
	       FS_RESET_BROWNOUT);
}

static void boot_flow(void)
{
	hw_flags = RESET_POR;
	sw_marker = true;
	frozen_fault = true;
	failsafe_boot();
	assert(booted_cause == FS_RESET_SOFTWARE && failsafe_reset_cause() == FS_RESET_SOFTWARE);
	assert(failsafe_prev_fault() && hw_cleared == 1);
	hw_flags = RESET_PIN;
	frozen_fault = false;
	failsafe_boot();
	assert(failsafe_reset_cause() == FS_RESET_PIN && !failsafe_prev_fault());
}

int main(void)
{
	fatal_policy();
	single_feeder();
	sliced_sleep();
	reset_cause_mapping();
	boot_flow();
	puts("PASS production failsafe: neutral->record->reboot order, single-feeder watchdog, "
	     "sliced long-period sleep, reset-cause mapping and boot flow");
}
