/* Real black-box core, glue and $BBOX dump; transport and getters faked. */
#define CONFIG_APP_BLACKBOX 1
#include <fake_zephyr.h>
#include <stdarg.h>
#include "../src/blackbox.c"
#include "../src/failsafe.c" /* reset-cause names */

/* ── Fakes for the getters used by blackbox_tick() and the dump ────────── */
static char tx_log[16384];
static size_t tx_len;
static uint32_t drops;
static uint32_t drop_after_lines; /* simulate TX drops once N lines were sent */
static uint32_t lines_sent;
static int sleeps;
static struct car_pid_debug pid_dbg;
static int ranges[6];
static int online = 6;
static bool test_active;

void wifi_cmd_send(const char *s)
{
	size_t n = strlen(s);
	lines_sent++;
	if (drop_after_lines && lines_sent > drop_after_lines) {
		drops++;
		return;
	}
	assert(tx_len + n < sizeof(tx_log));
	memcpy(tx_log + tx_len, s, n + 1);
	tx_len += n;
}
uint32_t wifi_cmd_tx_drops(void)
{
	return drops;
}
void car_pid_get_debug(struct car_pid_debug *out)
{
	*out = pid_dbg;
}
float taho_peek_speed(void)
{
	return 9.99f; /* count/EMA estimate: must NOT be what the black box records */
}
float taho_peek_control_speed(void)
{
	return 1.234f; /* the estimate the speed PID uses */
}
float imu_get_yaw_rate(void)
{
	return -12.34f;
}
void sensors_get_distances(int out[6])
{
	memcpy(out, ranges, sizeof(ranges));
}
int sensors_online_count(void)
{
	return online;
}
bool tests_is_active(void)
{
	return test_active;
}
static void count_sleep(int64_t ms)
{
	sleeps++;
	fake_now_ms += ms;
}
static void clear_log(void)
{
	tx_len = 0;
	tx_log[0] = '\0';
	lines_sent = 0;
	drop_after_lines = 0;
}
static int count_of(const char *needle)
{
	int n = 0;
	for (const char *p = strstr(tx_log, needle); p; p = strstr(p + 1, needle))
		n++;
	return n;
}
static struct bbox_entry entry(uint32_t ms)
{
	return bbox_make_entry(ms, DBG_MODE_RUN, 3, -250, 1580, 1.5f, 420, 33.3f, 812, 0);
}

static struct bbox_store st;

/* Power-on: random RAM must be rejected and initialized. */
static void init_on_bad_magic(void)
{
	memset(&st, 0xA5, sizeof(st));
	assert(!bbox_header_valid(&st));
	assert(!bbox_boot(&st, FS_RESET_POR));
	assert(bbox_header_valid(&st));
	assert(st.hdr.boot_count == 1 && bbox_count(&st) == 0 && !st.hdr.frozen);
	assert(!bbox_fault_valid(&st.fault) && st.sw_reboot == 0);
	/* Wrong version/entry size/capacity are invalid even with a good CRC. */
	st.hdr.version = BBOX_VERSION + 1;
	st.hdr.crc = bbox_crc32(&st.hdr, offsetof(struct bbox_header, crc));
	assert(!bbox_header_valid(&st));
	bbox_reset(&st, 1, FS_RESET_POR);
	st.hdr.capacity = CONFIG_APP_BLACKBOX_ENTRIES + 1;
	st.hdr.crc = bbox_crc32(&st.hdr, offsetof(struct bbox_header, crc));
	assert(!bbox_header_valid(&st));
}

static void append_and_wrap_order(void)
{
	bbox_reset(&st, 1, FS_RESET_POR);
	struct bbox_entry e;
	assert(!bbox_get(&st, 0, &e));
	for (uint32_t i = 0; i < 3; i++)
		bbox_append(&st, &(struct bbox_entry){.ms = i});
	assert(bbox_count(&st) == 3);
	assert(bbox_get(&st, 0, &e) && e.ms == 0);
	assert(bbox_get(&st, 2, &e) && e.ms == 2);
	assert(!bbox_get(&st, 3, &e));
	/* Wrap: capacity + 7 appends keep the newest capacity entries. */
	bbox_reset(&st, 1, FS_RESET_POR);
	const uint32_t total = CONFIG_APP_BLACKBOX_ENTRIES + 7;
	for (uint32_t i = 0; i < total; i++)
		bbox_append(&st, &(struct bbox_entry){.ms = i});
	assert(bbox_count(&st) == CONFIG_APP_BLACKBOX_ENTRIES);
	for (size_t i = 0; i < CONFIG_APP_BLACKBOX_ENTRIES; i++)
		assert(bbox_get(&st, i, &e) && e.ms == 7 + i);
	assert(bbox_header_valid(&st));
}

static void header_crc_detects_corruption(void)
{
	bbox_reset(&st, 4, FS_RESET_POR);
	bbox_append(&st, &(struct bbox_entry){.ms = 1});
	assert(bbox_header_valid(&st));
	st.hdr.head ^= 1; /* single-bit flip */
	assert(!bbox_header_valid(&st));
	st.hdr.head ^= 1;
	assert(bbox_header_valid(&st));
	st.hdr.boot_count++;
	assert(!bbox_header_valid(&st));
	/* Corrupt header at boot: fresh store, no stale evidence reported. */
	assert(!bbox_boot(&st, FS_RESET_WATCHDOG));
	assert(st.hdr.boot_count == 1 && bbox_count(&st) == 0);
	/* Head/count out of range with a matching CRC are rejected too. */
	st.hdr.count = CONFIG_APP_BLACKBOX_ENTRIES + 1;
	st.hdr.crc = bbox_crc32(&st.hdr, offsetof(struct bbox_header, crc));
	assert(!bbox_header_valid(&st));
	/* Known CRC-32 (IEEE) check value. */
	assert(bbox_crc32("123456789", 9) == 0xCBF43926u);
}

static void freeze_on_reboot(void)
{
	/* Pin reset: valid store, new session, boot counter advances. */
	bbox_reset(&st, 1, FS_RESET_POR);
	bbox_append(&st, &(struct bbox_entry){.ms = 10});
	assert(!bbox_boot(&st, FS_RESET_PIN));
	assert(st.hdr.boot_count == 2 && bbox_count(&st) == 0 && st.hdr.cause == FS_RESET_PIN);

	/* Watchdog: previous ring frozen, appends ignored until released. */
	bbox_append(&st, &(struct bbox_entry){.ms = 20});
	bbox_append(&st, &(struct bbox_entry){.ms = 21});
	assert(bbox_boot(&st, FS_RESET_WATCHDOG));
	assert(st.hdr.frozen && st.hdr.cause == FS_RESET_WATCHDOG && st.hdr.boot_count == 3);
	bbox_append(&st, &(struct bbox_entry){.ms = 99});
	struct bbox_entry e;
	assert(bbox_count(&st) == 2 && bbox_get(&st, 1, &e) && e.ms == 21);

	/* Any later reset keeps the frozen evidence and its original cause. */
	assert(bbox_boot(&st, FS_RESET_PIN));
	assert(st.hdr.cause == FS_RESET_WATCHDOG && st.hdr.boot_count == 4 && bbox_count(&st) == 2);

	/* Release after dump: new session, recording resumes. */
	bbox_release(&st, FS_RESET_PIN);
	assert(!st.hdr.frozen && bbox_count(&st) == 0 && st.hdr.boot_count == 4);
	bbox_append(&st, &(struct bbox_entry){.ms = 30});
	assert(bbox_count(&st) == 1 && bbox_header_valid(&st));

	/* Software reset (fail-safe) and a stored fault both freeze. */
	assert(bbox_boot(&st, FS_RESET_SOFTWARE));
	bbox_release(&st, FS_RESET_PIN);
	bbox_store_fault(&st, 3, &(struct failsafe_fault_info){.pc = 1});
	assert(bbox_boot(&st, FS_RESET_OTHER));
	assert(st.hdr.frozen && bbox_fault_valid(&st.fault));
	bbox_release(&st, FS_RESET_PIN);
	assert(!bbox_fault_valid(&st.fault));

	/* Reboot marker is one-shot. */
	st.sw_reboot = BBOX_SWRST_MAGIC;
	assert(bbox_take_sw_marker(&st));
	assert(!bbox_take_sw_marker(&st));
}

static void fault_round_trip(void)
{
	bbox_reset(&st, 1, FS_RESET_POR);
	struct failsafe_fault_info info = {
		.pc = 0x10001234, .lr = 0x10005679, .xpsr = 0x61000000, .cfsr = 0x8200,
		.hfsr = 0x40000000, .mmfar = 0xE000ED34, .bfar = 0x20080000,
		.uptime_ms = 123456, .thread = "control_thread_name_too_long"};
	bbox_store_fault(&st, 4, &info);
	assert(bbox_fault_valid(&st.fault));
	assert(st.fault.reason == 4 && st.fault.pc == 0x10001234 && st.fault.lr == 0x10005679);
	assert(st.fault.cfsr == 0x8200 && st.fault.hfsr == 0x40000000);
	assert(st.fault.bfar == 0x20080000 && st.fault.uptime_ms == 123456);
	assert(strcmp(st.fault.thread, "control_thread_") == 0); /* truncated, NUL kept */
	/* Survives a reset (same RAM) and is reported with the frozen ring. */
	assert(bbox_boot(&st, FS_RESET_SOFTWARE) && bbox_fault_valid(&st.fault));
	/* A second fault while frozen keeps the first evidence. */
	bbox_store_fault(&st, 0, &(struct failsafe_fault_info){.pc = 0xdead});
	assert(st.fault.pc == 0x10001234);
	/* Corruption is detected. */
	st.fault.pc ^= 0x10;
	assert(!bbox_fault_valid(&st.fault));
	/* NULL thread name and NULL info are tolerated. */
	bbox_reset(&st, 1, FS_RESET_POR);
	bbox_store_fault(&st, 1, &(struct failsafe_fault_info){.thread = NULL});
	assert(bbox_fault_valid(&st.fault) && st.fault.thread[0] == '\0');
	bbox_reset(&st, 1, FS_RESET_POR);
	bbox_store_fault(&st, 2, NULL);
	assert(bbox_fault_valid(&st.fault) && st.fault.reason == 2 && st.fault.pc == 0);
}

static void entry_scaling_and_format(void)
{
	char buf[BBOX_LINE_MAX];
	struct bbox_entry e = entry(4242);
	assert(sizeof(struct bbox_entry) <= 24);
	assert(e.speed_cm_s == 150 && e.yaw_dps_x10 == 333 && e.min_tof_mm == 420);
	assert(bbox_fmt_entry(buf, sizeof(buf), &e) > 0);
	assert(strcmp(buf, "$BB:4242,2,3,-250,1580,150,420,333,812,0\n") == 0);
	/* Saturation. */
	e = bbox_make_entry(1, 0, 0, -5000, 99999, -400.0f, -3, 1e9f, 1000000, 0x1F);
	assert(e.steer == -1000 && e.esc_us == 65535 && e.speed_cm_s == -32768);
	assert(e.min_tof_mm == 0 && e.yaw_dps_x10 == 32767 && e.tick_us == 65535);
	e = bbox_make_entry(1, 0, 0, 0, -1, 0.0f / 0.0f, 70000, -1e9f, 0, 0);
	assert(e.esc_us == 0 && e.speed_cm_s == 0 && e.min_tof_mm == 65535);
	assert(e.yaw_dps_x10 == -32768);

	bbox_reset(&st, 7, FS_RESET_WATCHDOG);
	bbox_append(&st, &e);
	assert(bbox_fmt_header(buf, sizeof(buf), &st) > 0);
	assert(strcmp(buf, "$BBH:boot=7,cause=watchdog,entries=1,fault=0,frozen=0\n") == 0);
	bbox_store_fault(&st, 3,
			 &(struct failsafe_fault_info){.pc = 0x10000abc, .lr = 0xfffffff9,
						       .xpsr = 0x01000003, .cfsr = 0x400,
						       .uptime_ms = 99, .thread = "wi,fi\n"});
	assert(bbox_fmt_fault(buf, sizeof(buf), &st.fault) > 0);
	assert(strcmp(buf, "$BBF:reason=3,pc=0x10000abc,lr=0xfffffff9,xpsr=0x01000003,"
			   "cfsr=0x00000400,hfsr=0x00000000,mmfar=0x00000000,"
			   "bfar=0x00000000,thread=wi_fi_,ms=99\n") == 0);
	/* Worst case widths still fit the dump line buffer. */
	struct bbox_fault big;
	memset(&big, 0xFF, sizeof(big));
	memset(big.thread, 'x', sizeof(big.thread) - 1);
	big.thread[sizeof(big.thread) - 1] = '\0';
	int len = bbox_fmt_fault(buf, sizeof(buf), &big);
	assert(len > 0 && len < (int)sizeof(buf) && buf[len - 1] == '\n');
	struct bbox_entry wide = bbox_make_entry(UINT32_MAX, 255, 255, -1000, 65535, -400.0f,
						 65535, -1e9f, UINT32_MAX, 0xFF);
	len = bbox_fmt_entry(buf, sizeof(buf), &wide);
	assert(len == 65); /* widest possible $BB line */
}

static void tick_dump_and_release(void)
{
	fake_sleep_hook = count_sleep;
	/* Glue boot from random RAM. */
	memset(&bbox, 0x5A, sizeof(bbox));
	assert(!blackbox_take_sw_marker());
	assert(!blackbox_boot(FS_RESET_POR));
	assert(!blackbox_has_fault());

	pid_dbg = (struct car_pid_debug){.esc_us = 1600, .steer = 300};
	for (int i = 0; i < 6; i++)
		ranges[i] = 900 - i * 10;
	online = 5;
	test_active = true;
	fake_now_ms = 5000;
	fake_cycles = 0;
	blackbox_tick_begin();
	fake_cycles = 150 * 1234; /* 1234 us at the fake 150 MHz */
	blackbox_tick(&(struct dbg_tick_info){.mode = DBG_MODE_RECOVERY, .mnv_phase = 4,
					     .cutoff = true, .drv = true});
	struct bbox_entry e;
	assert(bbox_count(&bbox) == 1 && bbox_get(&bbox, 0, &e));
	assert(e.ms == 5000 && e.mode == DBG_MODE_RECOVERY && e.phase == 4);
	assert(e.steer == 300 && e.esc_us == 1600 && e.speed_cm_s == 123);
	assert(e.min_tof_mm == 850 && e.yaw_dps_x10 == -123 && e.tick_us == 1234);
	assert(e.flags == (BBOX_F_CUTOFF | BBOX_F_RECOVERY | BBOX_F_DRV | BBOX_F_TEST |
			   BBOX_F_SNS_LOST));

	/* Fill past one chunk, then crash: watchdog reset freezes the ring. */
	test_active = false;
	online = 6;
	for (int i = 0; i < 20; i++) {
		fake_now_ms += 40;
		blackbox_tick_begin();
		blackbox_tick(&(struct dbg_tick_info){.mode = DBG_MODE_RUN});
	}
	blackbox_record_fault(3, &(struct failsafe_fault_info){.pc = 0x1000, .thread = "control"});
	blackbox_mark_sw_reboot();
	assert(blackbox_take_sw_marker());
	assert(blackbox_boot(FS_RESET_SOFTWARE));
	assert(blackbox_has_fault());
	/* Frozen: new ticks are not recorded. */
	blackbox_tick_begin();
	blackbox_tick(&(struct dbg_tick_info){.mode = DBG_MODE_IDLE});
	assert(bbox_count(&bbox) == 21);

	/* Dump with TX drops: evidence stays frozen for another attempt. */
	clear_log();
	drop_after_lines = 5;
	sleeps = 0;
	blackbox_cmd_dump();
	assert(bbox.hdr.frozen && drops > 0);

	/* Clean dump: header, fault, 21 entries oldest first, end; paced; released. */
	clear_log();
	sleeps = 0;
	blackbox_cmd_dump();
	assert(count_of("$BBH:boot=2,cause=software,entries=21,fault=1,frozen=1\n") == 1);
	assert(count_of("$BBF:reason=3,pc=0x00001000,") == 1 && count_of(",thread=control,") == 1);
	assert(count_of("$BB:") == 21 && count_of("$BBEND\n") == 1);
	assert(strstr(tx_log, "$BB:5000,5,4,300,1600,123,850,-123,1234,31\n") <
	       strstr(tx_log, "$BB:5040,"));
	assert(strstr(tx_log, "$BBEND\n") == tx_log + tx_len - 7);
	assert(sleeps == (21 + 2) / BBOX_DUMP_CHUNK_LINES);
	assert(!bbox.hdr.frozen && bbox_count(&bbox) == 0 && !blackbox_has_fault());

	/* Recording resumes after release; a live dump does not reset the ring. */
	blackbox_tick_begin();
	blackbox_tick(&(struct dbg_tick_info){.mode = DBG_MODE_IDLE});
	clear_log();
	blackbox_cmd_dump();
	assert(count_of("entries=1,fault=0,frozen=0\n") == 1 && count_of("$BBF:") == 0);
	assert(bbox_count(&bbox) == 1);
	fake_sleep_hook = NULL;
}

int main(void)
{
	init_on_bad_magic();
	append_and_wrap_order();
	header_crc_detects_corruption();
	freeze_on_reboot();
	fault_round_trip();
	entry_scaling_and_format();
	tick_dump_and_release();
	puts("PASS production black box: bad magic init, wrap order, header CRC, freeze/release, "
	     "fault record, scaling, $BBOX format and pacing");
}
