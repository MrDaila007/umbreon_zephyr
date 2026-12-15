/* Real debug trace, tachometer and TX ring code; transport/actuators faked. */
#include <fake_zephyr.h>
#include <stdarg.h>
#include "../src/debug_trace.c"
#include "../src/tachometer.c"
#include "../src/tx_ring.c"

static char tx_log[4096];
static size_t tx_len;
static struct car_settings config;
static struct car_pid_debug pid_dbg;
static struct sensors_snapshot snap;
static uint32_t drops;

void settings_get_copy(struct car_settings *out)
{
	*out = config;
}
void wifi_cmd_send(const char *s)
{
	size_t n = strlen(s);
	assert(tx_len + n < sizeof(tx_log));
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
	return drops;
}
void car_pid_get_debug(struct car_pid_debug *out)
{
	*out = pid_dbg;
}
float imu_get_yaw_rate(void)
{
	return 12.5f;
}
void sensors_get_snapshot(struct sensors_snapshot *out)
{
	*out = snap;
}
static void clear_log(void)
{
	tx_len = 0;
	tx_log[0] = '\0';
}
static int count_char(const char *s, char c)
{
	int n = 0;
	for (; *s && *s != '\n'; s++)
		n += *s == c;
	return n;
}

static void event_format_cases(void)
{
	fake_now_ms = 1234;
	clear_log();
	dbg_ev("STOP", "src=%s", "wifi");
	assert(strcmp(tx_log, "$EV:1234,STOP,src=wifi\n") == 0);
	clear_log();
	dbg_ev("BOOT", NULL);
	assert(strcmp(tx_log, "$EV:1234,BOOT\n") == 0);
	/* Oversized payload is truncated but the line stays terminated. */
	char big[400];
	memset(big, 'x', sizeof(big) - 1);
	big[sizeof(big) - 1] = '\0';
	clear_log();
	dbg_ev("BIG", "v=%s", big);
	assert(tx_len == DBG_EV_BUF_SIZE - 1);
	assert(tx_log[tx_len - 1] == '\n' && strchr(tx_log, '\n') == tx_log + tx_len - 1);
	/* Mode/maneuver events only on transitions. */
	clear_log();
	dbg_mode(DBG_MODE_RUN);
	dbg_mode(DBG_MODE_RUN);
	assert(strcmp(tx_log, "$EV:1234,MODE,from=IDLE,to=RUN\n") == 0);
	clear_log();
	pid_dbg.steer = -600;
	pid_dbg.esc_us = 1350;
	dbg_mnv(MNV_BACK_REVERSE);
	assert(strcmp(tx_log, "$EV:1234,MNV,phase=BACK_REVERSE,steer=-600,esc=1350\n") == 0);
	assert(strcmp(dbg_mnv_name(MNV_BURST_FORWARD), "BURST_FORWARD") == 0);
	assert(strcmp(dbg_mnv_name(999), "?") == 0);
	dbg_mode(DBG_MODE_IDLE);
}

static void expect_cmd(const char *arg, const char *reply)
{
	clear_log();
	dbg_cmd(arg);
	if (strcmp(tx_log, reply) != 0) {
		fprintf(stderr, "dbg_cmd(%s): got '%s' want '%s'\n", arg, tx_log, reply);
		assert(0);
	}
}

static void level_cmd_cases(void)
{
	expect_cmd("?", "$DBG:0\n");
	expect_cmd(":0", "$ACK\n");
	expect_cmd(":1", "$ACK\n");
	expect_cmd("?", "$DBG:1\n");
	expect_cmd(":2", "$ACK\n");
	expect_cmd("?", "$DBG:2\n");
	static const char *const bad[] = {":3", ":-1", ":", ":1x", ": 1", ":+1",
					  ":99999999999", ":0x1", "", "?1", "x"};
	for (size_t i = 0; i < sizeof(bad) / sizeof(bad[0]); i++)
		expect_cmd(bad[i], "$NAK:bad_value\n");
	expect_cmd("?", "$DBG:2\n"); /* rejected values keep the level */
	expect_cmd(":0", "$ACK\n");
	assert(dbg_level_get() == 0);
}

static void tick_cases(void)
{
	struct dbg_tick_info info = {
		.mode = DBG_MODE_RUN, .mnv_phase = MNV_NONE, .turns = 3.5f,
	};
	pid_dbg = (struct car_pid_debug){.ref_applied = 1.25f, .p = 10, .i = 2, .d = -1,
					 .esc_us = 1620, .steer = 300};
	drops = 7;
	fake_now_ms = 5000;
	for (int i = 0; i < SENSOR_COUNT; i++) {
		snap.sample[i].available = i != 4;
		snap.sample[i].last_read_ms = 4990 - i;
		snap.sample[i].range_status = i == 2 ? 4 : 0;
	}
	snap.online = 5;
	/* Level 0: no extended telemetry at all. */
	clear_log();
	dbg_tick_begin();
	dbg_tick(&info);
	assert(tx_len == 0);
	/* Level 1: only $D1, only for RUN/MANUAL/MONITOR. */
	dbg_cmd(":1");
	clear_log();
	dbg_tick_begin();
	dbg_tick(&info);
	assert(strncmp(tx_log, "$D1:5000,RUN,NONE,300,1620,", 27) == 0);
	assert(count_char(tx_log, ',') == 14);
	assert(strstr(tx_log, ",7\n") && !strstr(tx_log, "$D2"));
	info.mode = DBG_MODE_IDLE;
	clear_log();
	dbg_tick(&info);
	assert(tx_len == 0);
	/* Level 2 adds per-sensor age/status and online count. */
	dbg_cmd(":2");
	info.mode = DBG_MODE_MANUAL;
	clear_log();
	dbg_tick_begin();
	dbg_tick(&info);
	const char *d2 = strstr(tx_log, "$D2:");
	assert(strncmp(tx_log, "$D1:5000,MANUAL,", 16) == 0 && d2);
	assert(strcmp(d2, "$D2:5000,10,11,12,13,-1,15,0,0,4,0,-1,0,5\n") == 0);
	dbg_cmd(":0");
}

static void peek_has_no_side_effects(void)
{
	settings_defaults(&config);
	config.encoder_holes = 2;
	for (int pass = 0; pass < 2; pass++) {
		fake_now_ms = 1000;
		fake_cycles = 0;
		taho_reset();
		(void)taho_get_speed();
		float before = taho_peek_speed();
		for (int t = 1; t <= 10; t++) {
			fake_now_ms = 1000 + t * 30;
			fake_cycles = (uint32_t)(t * 30 * 150);
			atomic_set(&taho_last_cyc, (atomic_val_t)fake_cycles);
			atomic_set(&taho_count, t);
			if (pass == 1) /* observers must not advance the window */
				assert(taho_peek_speed() == before);
		}
		static float result[2];
		result[pass] = taho_get_speed();
		assert(result[pass] > 0.0f);
		assert(taho_peek_speed() == result[pass]);
		if (pass == 1)
			assert(result[0] == result[1]);
	}
}

static void fill(struct tx_ring *r, size_t n)
{
	static const uint8_t junk[2048];
	assert(tx_ring_put(r, junk, n));
}

static void tx_ring_cases(void)
{
	uint8_t mb[16], ob[8];
	struct tx_ring m = {mb, sizeof(mb), 0, 0};
	struct tx_ring o = {ob, sizeof(ob), 0, 0};
	assert(tx_ring_free(&m) == 15 && tx_ring_free(&o) == 7);
	/* Spill across main and overflow keeps one contiguous FIFO line. */
	assert(tx_ring_enqueue_all(&m, &o, (const uint8_t *)"0123456789ABCDEFGHI", 19));
	assert(tx_ring_free(&m) == 0 && tx_ring_free(&o) == 3);
	assert(memcmp(mb, "0123456789ABCDE", 15) == 0 && memcmp(ob, "FGHI", 4) == 0);
	/* Does not fit: nothing partial is enqueued. */
	uint16_t mh = m.head, oh = o.head;
	assert(!tx_ring_enqueue_all(&m, &o, (const uint8_t *)"$EV:1,STOP\n", 11));
	assert(m.head == mh && o.head == oh);
	/* Pending overflow forces FIFO into overflow even when main drained. */
	m.tail = m.head;
	assert(!tx_ring_enqueue_all(&m, &o, (const uint8_t *)"abcd", 4));
	assert(tx_ring_enqueue_all(&m, &o, (const uint8_t *)"abc", 3));
	assert(m.head == mh && tx_ring_free(&o) == 0);
	/* Wrapped free-space arithmetic. */
	struct tx_ring w = {mb, sizeof(mb), 3, 10};
	assert(tx_ring_free(&w) == 6);
	fill(&w, 6);
	assert(tx_ring_free(&w) == 0 && !tx_ring_put(&w, mb, 1));
	/* Exact fit in an empty pair, then a zero-length message. */
	m = (struct tx_ring){mb, sizeof(mb), 5, 5};
	o = (struct tx_ring){ob, sizeof(ob), 2, 2};
	fill(&m, 0);
	assert(tx_ring_enqueue_all(&m, &o, (const uint8_t *)"0123456789ABCDEFGHIJK", 22));
	assert(tx_ring_free(&m) == 0 && tx_ring_free(&o) == 0);
	assert(tx_ring_enqueue_all(&m, &o, (const uint8_t *)"", 0));
}

/* $D1 field 6 is the speed the PID sees (UMB-4 bench 2026-12-10: the count
 * EMA read 0.00 in MANUAL because only CSV telemetry advances it), field 7
 * the count/EMA estimate. Reading them must not advance the EMA window. */
static void d1_reports_control_speed(void)
{
	settings_defaults(&config);
	config.encoder_holes = 2;
	config.wheel_diam_m = 0.06f;
	fake_now_ms = 7000;
	fake_cycles = 1000000;
	taho_reset();                                   /* EMA = 0, window at 7000 ms */
	atomic_set(&taho_interval, 100000);              /* one pulse per 100 ms */
	atomic_set(&taho_last_cyc, (atomic_val_t)fake_cycles);
	atomic_set(&taho_count, 5);
	/* pi * 0.06 m / 2 holes / 0.1 s = 0.942 m/s */
	assert(fabsf(taho_peek_control_speed() - 0.9425f) < 0.001f);
	assert(taho_peek_control_speed() == taho_peek_instant_speed());
	assert(taho_peek_speed() == 0.0f);

	struct dbg_tick_info info = {.mode = DBG_MODE_MANUAL, .mnv_phase = MNV_NONE};
	pid_dbg = (struct car_pid_debug){.esc_us = 1560, .steer = 0};
	dbg_cmd(":1");
	clear_log();
	dbg_tick_begin();
	dbg_tick(&info);
	dbg_cmd(":0");
	if (strncmp(tx_log, "$D1:7000,MANUAL,NONE,0,1560,0.94,0.00,", 38) != 0) {
		fprintf(stderr, "D1 got '%s'\n", tx_log);
		assert(0);
	}
	assert(taho_peek_speed() == 0.0f);               /* observers did not advance it */
	assert(atomic_get(&taho_count) == 5);
}

int main(void)
{
	event_format_cases();
	level_cmd_cases();
	tick_cases();
	peek_has_no_side_effects();
	d1_reports_control_speed();
	tx_ring_cases();
	puts("PASS production debug trace: $EV format, $DBG parse, $D1/$D2 levels, "
	     "tachometer peek, $D1 control speed, atomic TX ring");
}
