/* Production wifi_cmd.c: UART1 ISR -> RX ring -> thread line assembly ->
 * dispatch (UMB-9 framing, UMB-10 $ESC/$SRV/$BEEP validation). The UART is
 * scripted (fakes/zephyr/drivers/uart.h); k_poll returns once and then leaves
 * the thread loop, so every feed() runs exactly one real thread wake-up.
 * Collaborators outside the tested paths are recorded or inert stubs below. */
#include <fake_zephyr.h>
#include <setjmp.h>
#include <stdarg.h>
#include <zephyr/drivers/uart.h>
#define CONFIG_APP_WIFI_CMD_STACK_SIZE 2048
#define CONFIG_APP_WIFI_ASYNC_STACK_SIZE 2048
#define CONFIG_APP_WIFI_CMD_PRIORITY 5
#define CONFIG_APP_WIFI_ASYNC_PRIORITY 6
#define CONFIG_APP_DEBUG_UART_CMD 0
#define CONFIG_APP_WIFI_DEBUG_UART_MIRROR 0
#ifndef TEST_SERVO_CAL_OFF
#define CONFIG_APP_SERVO_CAL 1 /* bench default; test_wifi_cmd_off.c: race (n) */
#endif
#define FAKE_NODE_uart1 1
#include "../src/wifi_cmd.c"
#include "../src/tx_ring.c"
#include "../src/line_rx.c"
#include "../src/cmd_parse.c"

struct fake_uart fake_uart;
K_MSGQ_DEFINE(menu_cmd_q, sizeof(uint8_t), 4, 4);
static int failures;
#define CHECK(name, cond, ...)                                                       \
	do {                                                                         \
		if (!(cond)) {                                                       \
			failures++;                                                  \
			printf("  FAIL  %s: ", name);                                \
			printf(__VA_ARGS__);                                         \
			printf("\n");                                                \
		}                                                                    \
	} while (0)

/* ── Thread driver ── */
static jmp_buf loop_exit;
static int poll_calls;
int k_poll(struct k_poll_event *e, int n, int64_t t)
{
	ARG_UNUSED(e);
	ARG_UNUSED(n);
	ARG_UNUSED(t);
	if (poll_calls++ > 0)
		longjmp(loop_exit, 1);
	return 0;
}
static void run_thread_once(void)
{
	poll_calls = 0;
	if (!setjmp(loop_exit))
		wifi_cmd_thread(NULL, NULL, NULL);
}
/* One ISR invocation over `n` bytes (TX drained too), no thread wake-up. */
static void isr_bytes(const char *bytes, size_t n)
{
	fake_uart.rx = (const uint8_t *)bytes;
	fake_uart.rx_pos = 0;
	fake_uart.rx_len = n;
	uart_isr(uart_dev, NULL);
	while (fake_uart.tx_irq && (tx_head != tx_tail || ovf_head != ovf_tail))
		uart_isr(uart_dev, NULL);
}
static void flush_tx(void)
{
	fake_uart.rx_len = fake_uart.rx_pos = 0;
	while (fake_uart.tx_irq && (tx_head != tx_tail || ovf_head != ovf_tail))
		uart_isr(uart_dev, NULL);
}
/* Realistic UART pacing: 32-byte FIFO bursts, the thread runs between bursts. */
static void feed(const char *bytes, size_t n)
{
	for (size_t off = 0; off < n; off += 32) {
		isr_bytes(bytes + off, MIN((size_t)32, n - off));
		run_thread_once();
	}
	flush_tx();
}
static void feeds(const char *s)
{
	feed(s, strlen(s));
}

/* ── Recorded collaborators ── */
static char applied[1024];
static int applies, esc_calls, esc_val, srv_calls, srv_val, stops, beeps;
static int cal_calls, cal_val;
static int beep_freq, beep_ms, status_lines;
static bool bench_ok = true;
static bool ready = true;
bool control_is_ready(void)
{
	return ready;
}
static struct car_settings test_cfg;
bool settings_apply(const char *a)
{
	applies++;
	snprintf(applied, sizeof(applied), "%s", a);
	return true;
}
void settings_get_copy(struct car_settings *out)
{
	*out = test_cfg;
}
bool control_bench_esc(int v)
{
	esc_calls++;
	esc_val = v;
	return bench_ok;
}
bool control_bench_servo(int v)
{
	srv_calls++;
	srv_val = v;
	return bench_ok;
}
bool control_bench_servo_cal(int v)
{
	cal_calls++;
	cal_val = v;
	return bench_ok;
}
void control_cmd_stop(const char *src)
{
	ARG_UNUSED(src);
	stops++;
}
bool control_set_manual(int s, float v)
{
	ARG_UNUSED(s);
	ARG_UNUSED(v);
	return true;
}
void wifi_status_update(const char *l)
{
	ARG_UNUSED(l);
	status_lines++;
}
void buzzer_beep(unsigned int f, unsigned int ms)
{
	beeps++;
	beep_freq = (int)f;
	beep_ms = (int)ms;
}
void buzzer_play(enum buzzer_event e)
{
	ARG_UNUSED(e);
	beeps++;
}
bool async_cmd_run_next(bool wait)
{
	ARG_UNUSED(wait);
	return false;
}
/* Inert collaborators: commands not exercised here. */
bool async_cmd_queue_start(void) { return false; }
int async_cmd_request_test(const char *n) { ARG_UNUSED(n); return -EBUSY; }
float battery_get_min_voltage(void) { return 0; }
float battery_get_raw_voltage(void) { return 0; }
float battery_get_voltage(void) { return 0; }
void blackbox_cmd_dump(void) {}
int car_get_esc_us(void) { return NEUTRAL_SPEED; }
void control_cancel_start_request(void) {}
void control_cmd_monitor(void) {}
bool control_is_busy(void) { return false; }
bool control_is_countdown(void) { return false; }
bool control_is_idle(void) { return true; }
bool control_is_monitor(void) { return false; }
bool control_is_running(void) { return false; }
bool control_request_recovery(void) { return false; }
bool control_request_start(void) { return false; }
bool control_set_drv_enabled(bool e) { ARG_UNUSED(e); return false; }
void dbg_cmd(const char *a) { ARG_UNUSED(a); }
uint32_t display_hal_error_count(void) { return 0; }
bool display_hal_is_present(void) { return false; }
void display_notify_test_state(bool a) { ARG_UNUSED(a); }
bool encoder_get_debug(int *clk, int *dt, int *sw, int *rot, int *tr, int *inv, int *same,
		       int *synth, int *accum, int states[4])
{
	ARG_UNUSED(clk); ARG_UNUSED(dt); ARG_UNUSED(sw); ARG_UNUSED(rot); ARG_UNUSED(tr);
	ARG_UNUSED(inv); ARG_UNUSED(same); ARG_UNUSED(synth); ARG_UNUSED(accum);
	ARG_UNUSED(states);
	return false;
}
bool failsafe_prev_fault(void) { return false; }
enum fs_reset_cause failsafe_reset_cause(void) { return FS_RESET_OTHER; }
const char *failsafe_reset_cause_name(enum fs_reset_cause c) { ARG_UNUSED(c); return "?"; }
uint32_t failsafe_wdt_refusals(void) { return 0; }
float imu_get_heading(void) { return 0; }
float imu_get_yaw_rate(void) { return 0; }
bool imu_is_ok(void) { return false; }
void sensors_get_distances(int out[6]) { memset(out, 0, 6 * sizeof(int)); }
void sensors_get_snapshot(struct sensors_snapshot *o) { memset(o, 0, sizeof(*o)); }
int sensors_i2c_scan_count(void) { return 0; }
uint8_t sensors_i2c_scan_mask(void) { return 0; }
static uint8_t i2c_scan_mask_result;
static int i2c_scan_rc;
int sensors_i2c_scan(uint8_t *m)
{
	*m = i2c_scan_mask_result;
	return i2c_scan_rc;
}
int sensors_online_count(void) { return 0; }
uint32_t sensors_restart_count(void) { return 0; }
bool settings_load(void) { return false; }
void settings_reset(void) {}
bool settings_save(void) { return false; }
uint32_t taho_get_count(void) { return 0; }
float taho_peek_speed(void) { return 0; }
float taho_peek_control_speed(void) { return 0; }
bool tests_is_active(void) { return false; }

static void reset_io(void)
{
	applies = esc_calls = srv_calls = stops = beeps = status_lines = cal_calls = 0;
	esc_val = srv_val = beep_freq = beep_ms = cal_val = -1;
	applied[0] = '\0';
	fake_uart.tx_len = 0;
	fake_uart.tx[0] = '\0';
	bench_ok = true;
	settings_defaults(&test_cfg);
}
static int count(const char *needle)
{
	int n = 0;
	for (const char *p = fake_uart.tx; (p = strstr(p, needle)); p++)
		n++;
	return n;
}

/* ── UMB-9: RX framing through the real ISR and thread ── */
static void framing_cases(void)
{
	static char big[1200];

	/* (A) 514-byte $SET ... KP=4999 then $PING: no truncated apply, PING answered. */
	reset_io();
	strcpy(big, "$SET:");
	while (strlen(big) < 514 - strlen(",KP=4999\n"))
		strcat(big, "FOD=100,");
	big[514 - strlen("KP=4999\n")] = '\0';
	strcat(big, "KP=4999\n");
	CHECK("A setup", strlen(big) == 514, "len=%zu", strlen(big));
	strcat(big, "$PING\n");
	feeds(big);
	CHECK("A over-long $SET not applied", applies == 0, "applied tail '%s'",
	      strrchr(applied, ',') ? strrchr(applied, ',') : applied);
	CHECK("A $NAK:overflow once", count("$NAK:overflow") == 1, "tx='%s'", fake_uart.tx);
	CHECK("A $PING after overflow answered", count("$PONG") == 1, "tx='%s'", fake_uart.tx);
	CHECK("A no $ACK for truncated line", count("$ACK") == 0, "tx='%s'", fake_uart.tx);

	/* (B) 600 bytes without \n, then $STOP, then $PING: the overflowed junk
	 * resyncs at '$' (line_rx garbage resync), so $STOP and $PING both run. */
	reset_io();
	memset(big, 'x', 600);
	strcpy(big + 600, "$STOP\n$PING\n");
	feeds(big);
	CHECK("B $NAK:overflow once", count("$NAK:overflow") == 1, "tx='%s'", fake_uart.tx);
	CHECK("B $PING answered", count("$PONG") == 1, "tx='%s'", fake_uart.tx);
	CHECK("B $STOP after junk dispatched", stops == 1, "stops=%d", stops);

	/* ESP boot noise (non-printable, shorter than the buffer) then $STOP. */
	reset_io();
	feeds("\x8f\xf3\x01r\xa9\x1b ets Jan\x92$STOP\n");
	CHECK("noise then $STOP dispatched", stops == 1, "stops=%d", stops);
	CHECK("noise is silent (no NAK)", count("$NAK") == 0, "tx='%s'", fake_uart.tx);

	/* Over-long line terminated, then $STOP: $STOP dispatched. */
	reset_io();
	memset(big, 'y', 700);
	strcpy(big + 700, "\n$STOP\n");
	feeds(big);
	CHECK("overflow then $STOP dispatched", stops == 1 && count("$NAK:overflow") == 1,
	      "stops=%d tx='%s'", stops, fake_uart.tx);

	/* Exact limits: 511 payload bytes OK, 512 discarded. */
	reset_io();
	strcpy(big, "$SET:");
	while (strlen(big) < 511)
		strcat(big, "A");
	big[511] = '\0';
	strcat(big, "\n");
	feeds(big);
	CHECK("511-byte line dispatched", applies == 1 && strlen(applied) == 506,
	      "applies=%d len=%zu", applies, strlen(applied));
	reset_io();
	big[511] = 'A';
	big[512] = '\n';
	big[513] = '\0';
	feeds(big);
	CHECK("512-byte line discarded", applies == 0 && count("$NAK:overflow") == 1,
	      "applies=%d tx='%s'", applies, fake_uart.tx);

	/* Ring overrun: thread starved while 600 bytes arrive in one ISR burst. */
	reset_io();
	memset(big, 'z', 600);
	strcpy(big + 600, "\n");
	isr_bytes("$PING\n", 6);
	isr_bytes(big, strlen(big));
	isr_bytes("$STOP\n", 6);
	run_thread_once();
	flush_tx();
	run_thread_once();
	flush_tx();
	CHECK("ring overrun: line before gap dispatched", count("$PONG") == 1, "tx='%s'",
	      fake_uart.tx);
	CHECK("ring overrun reported once", count("$NAK:overflow") == 1, "tx='%s'",
	      fake_uart.tx);
	CHECK("ring overrun: $STOP received during the gap dropped", stops == 0, "stops=%d",
	      stops);
	feeds("$STOP\n");
	CHECK("ring overrun: later $STOP dispatched", stops == 1, "stops=%d", stops);

	/* CRLF, lone CR, back-to-back lines in one burst, split over many feeds. */
	reset_io();
	feeds("$STOP\r\n");
	CHECK("CRLF dispatched once", stops == 1, "stops=%d", stops);
	reset_io();
	feeds("$PING\r$PING\r\n$PING\n");
	CHECK("lone CR + back-to-back", count("$PONG") == 3, "tx='%s'", fake_uart.tx);
	reset_io();
	const char *split = "$PI|NG|\r|\n|$ST|O|P|\n";
	for (const char *p = split; *p; p++) {
		if (*p != '|')
			feed(p, 1);
	}
	CHECK("split across feeds", count("$PONG") == 1 && stops == 1, "stops=%d tx='%s'",
	      stops, fake_uart.tx);

	/* Embedded NUL: line discarded, next line fine. */
	reset_io();
	feed("$ST\0OP\n$PING\n", 13);
	CHECK("NUL line discarded", stops == 0 && count("$PONG") == 1, "stops=%d tx='%s'",
	      stops, fake_uart.tx);

	/* ESP status lines still reach wifi_status_update. */
	reset_io();
	feeds("# WIFI:1\n");
	CHECK("status line routed", status_lines == 1, "status_lines=%d", status_lines);
}

/* ── UMB-10: $ESC / $SRV / $BEEP strict values ── */
static void raw_cmd_cases(void)
{
	static const char *const bad_esc[] = {
	    "$ESC:", "$ESC:abc", "$ESC:1500x", "$ESC: 1500", "$ESC:+1500", "$ESC:-1500",
	    "$ESC:0x5DC", "$ESC:99999999999", "$ESC:1500 ", "$ESC:1459", "$ESC:1601",
	    "$ESC:1000", "$ESC:2000"};
	char line[64];
	for (size_t i = 0; i < ARRAY_SIZE(bad_esc); i++) {
		reset_io();
		snprintf(line, sizeof(line), "%s\n", bad_esc[i]);
		feeds(line);
		CHECK(bad_esc[i], esc_calls == 0 && count("$NAK:bad_value") == 1,
		      "esc_calls=%d val=%d tx='%s'", esc_calls, esc_val, fake_uart.tx);
	}
	static const int good_esc[] = {1460, 1500, 1600};
	for (size_t i = 0; i < ARRAY_SIZE(good_esc); i++) {
		reset_io();
		snprintf(line, sizeof(line), "$ESC:%d\n", good_esc[i]);
		feeds(line);
		CHECK("valid $ESC -> $ACK", esc_calls == 1 && esc_val == good_esc[i] &&
						    count("$ACK") == 1,
		      "value=%d esc_calls=%d tx='%s'", good_esc[i], esc_calls, fake_uart.tx);
	}
	static const char *const bad_srv[] = {"$SRV:", "$SRV:abc", "$SRV:59", "$SRV:121",
					      "$SRV:+90", "$SRV:90.0", "$SRV:-0"};
	for (size_t i = 0; i < ARRAY_SIZE(bad_srv); i++) {
		reset_io();
		snprintf(line, sizeof(line), "%s\n", bad_srv[i]);
		feeds(line);
		CHECK(bad_srv[i], srv_calls == 0 && count("$NAK:bad_value") == 1,
		      "srv_calls=%d val=%d tx='%s'", srv_calls, srv_val, fake_uart.tx);
	}
	static const int good_srv[] = {60, 90, 120};
	for (size_t i = 0; i < ARRAY_SIZE(good_srv); i++) {
		reset_io();
		snprintf(line, sizeof(line), "$SRV:%d\n", good_srv[i]);
		feeds(line);
		CHECK("valid $SRV -> $ACK", srv_calls == 1 && srv_val == good_srv[i] &&
						    count("$ACK") == 1,
		      "value=%d tx='%s'", good_srv[i], fake_uart.tx);
	}
	/* Envelope follows live settings (BSP..XSP, MNP..XNP). */
	reset_io();
	test_cfg.min_bspeed = 1300;
	test_cfg.max_speed = 1700;
	test_cfg.min_point = 10;
	test_cfg.max_point = 170;
	feeds("$ESC:1300\n$ESC:1700\n$SRV:10\n$SRV:170\n");
	CHECK("envelope from settings", esc_calls == 2 && srv_calls == 2 && count("$ACK") == 4,
	      "esc=%d srv=%d tx='%s'", esc_calls, srv_calls, fake_uart.tx);
	/* Not idle: control refuses -> $NAK:busy, no $ACK. */
	reset_io();
	bench_ok = false;
	feeds("$ESC:1500\n$SRV:90\n");
	CHECK("busy -> $NAK:busy", count("$NAK:busy") == 2 && count("$ACK") == 0, "tx='%s'",
	      fake_uart.tx);
	/* $BEEP strict parser. */
	static const char *const bad_beep[] = {"$BEEP:", "$BEEP:1000", "$BEEP:1000,",
					       "$BEEP:1000,50x", "$BEEP: 1000,50",
					       "$BEEP:1000,+50", "$BEEP:0x10,50",
					       "$BEEP:99,50", "$BEEP:1000,2001",
					       "$BEEP:1000,50,1"};
	for (size_t i = 0; i < ARRAY_SIZE(bad_beep); i++) {
		reset_io();
		snprintf(line, sizeof(line), "%s\n", bad_beep[i]);
		feeds(line);
		CHECK(bad_beep[i], beeps == 0 && count("$NAK:bad_beep") == 1, "beeps=%d tx='%s'",
		      beeps, fake_uart.tx);
	}
	reset_io();
	feeds("$BEEP:1000,50\n");
	CHECK("valid $BEEP", beeps == 1 && beep_freq == 1000 && beep_ms == 50 &&
				     count("$ACK") == 1,
	      "beeps=%d f=%d ms=%d", beeps, beep_freq, beep_ms);
}

/* $SRVCAL:<0..180> (servo calibration, owner decision 2026-12-10): full
 * mechanical range regardless of MNP..XNP, strict decimal, idle only (control
 * refuses -> busy), and $NAK:disabled in race builds (CONFIG_APP_SERVO_CAL=n)
 * without touching the servo. $SRV stays inside MNP..XNP. */
static void servo_cal_cases(void)
{
	char line[64];
#ifdef TEST_SERVO_CAL_OFF
	reset_io();
	feeds("$SRVCAL:90\n$SRVCAL:abc\n");
	CHECK("race build: $SRVCAL disabled", cal_calls == 0 && srv_calls == 0 &&
						     count("$NAK:disabled") == 2 && count("$ACK") == 0,
	      "cal=%d tx='%s'", cal_calls, fake_uart.tx);
	(void)line;
#else
	static const int good[] = {0, 1, 30, 90, 150, 180};
	for (size_t i = 0; i < ARRAY_SIZE(good); i++) {
		reset_io(); /* defaults MNP=60, XNP=120: 0/30/150/180 are outside */
		snprintf(line, sizeof(line), "$SRVCAL:%d\n", good[i]);
		feeds(line);
		CHECK("valid $SRVCAL -> $ACK", cal_calls == 1 && cal_val == good[i] &&
						       srv_calls == 0 && count("$ACK") == 1,
		      "value=%d cal=%d tx='%s'", good[i], cal_calls, fake_uart.tx);
	}
	static const char *const bad[] = {"$SRVCAL:", "$SRVCAL:abc", "$SRVCAL:181",
					  "$SRVCAL:-1", "$SRVCAL:+90", "$SRVCAL:90.0",
					  "$SRVCAL: 90", "$SRVCAL:90 ", "$SRVCAL:0x5A",
					  "$SRVCAL:99999999999", "$SRVCAL"};
	for (size_t i = 0; i < ARRAY_SIZE(bad); i++) {
		reset_io();
		snprintf(line, sizeof(line), "%s\n", bad[i]);
		feeds(line);
		bool want_nak = strcmp(bad[i], "$SRVCAL") != 0; /* bare word: unknown, ignored */
		CHECK(bad[i], cal_calls == 0 && srv_calls == 0 &&
				      count("$NAK:bad_value") == (want_nak ? 1 : 0) && count("$ACK") == 0,
		      "cal=%d tx='%s'", cal_calls, fake_uart.tx);
	}
	reset_io();
	bench_ok = false;
	feeds("$SRVCAL:90\n");
	CHECK("$SRVCAL not idle -> busy", cal_calls == 1 && count("$NAK:busy") == 1 &&
						 count("$ACK") == 0,
	      "tx='%s'", fake_uart.tx);
	/* $SRV is unchanged: still MNP..XNP. */
	reset_io();
	feeds("$SRV:30\n");
	CHECK("$SRV still strict", srv_calls == 0 && cal_calls == 0 &&
					   count("$NAK:bad_value") == 1,
	      "tx='%s'", fake_uart.tx);
#endif
}

/* $CFG -> $SET round trip (ESP audit 2026-12-10: SPD1 printed %.1f, so a web
 * UI Read->Write silently turned 0.48 into 0.5). Every float key must come
 * back bit-identical for values a user would type. */
static void cfg_float_round_trip(void)
{
	reset_io();
	test_cfg.pid_kp = 66.4f;
	test_cfg.pid_ki = 243.5f;
	test_cfg.pid_kd = 0.125f;
	test_cfg.wheel_diam_m = 0.0635f;
	test_cfg.spd_clear = 0.48f;
	test_cfg.spd_blocked = 0.25f;
	test_cfg.spd_slew = 0.875f;
	test_cfg.kick_pct = 18.75f;
	test_cfg.coe_clear = 1.125f;
	test_cfg.coe_blocked = 0.375f;
	test_cfg.wrong_dir_deg = 122.5f;
	test_cfg.wrong_sensor_thresh = -12.25f;
	test_cfg.long_forward_speed_cap = 0.125f;
	test_cfg.burst_forward_speed = 0.625f;
	test_cfg.bat_multiplier = 3.21875f;
	test_cfg.bat_low = 6.85f;
	assert(settings_validate(&test_cfg));
	feeds("$GET\n");
	const char *cfg = strstr(fake_uart.tx, "$CFG:");
	CHECK("$GET -> $CFG", cfg != NULL, "tx='%s'", fake_uart.tx);
	if (!cfg)
		return;
	/* ESP8266 bridge forwards UART lines up to 511 bytes: keep a margin.
	 * The host build has FW "(nogit) dev"; a real one is at most 8 bytes
	 * longer (7-char hash, "+dirty"), so 496 here stays below 511. */
	size_t cfg_len = strcspn(cfg, "\n") + 1;
	CHECK("$CFG fits the 511-byte ESP line", cfg_len <= 496, "len=%zu", cfg_len);
	CHECK("$CFG carries channel and dirty flag",
	      strstr(cfg, ",CH=dev,DIRTY=0\n") != NULL, "tx='%s'", cfg);
	static const char *const keys[] = {"KP", "KI", "KD", "WDM", "SPD1", "SPD2", "SLW",
					   "KOP", "COE1", "COE2", "WDD", "WST", "LFS", "BFS",
					   "BML", "BLV"};
	struct car_settings back = test_cfg;
	for (size_t i = 0; i < ARRAY_SIZE(keys); i++) {
		char pat[16], set[64];
		snprintf(pat, sizeof(pat), ",%s=", keys[i]);
		const char *v = strstr(cfg, pat);
		CHECK(keys[i], v != NULL, "missing in '%s'", cfg);
		if (!v)
			continue;
		v += strlen(pat);
		size_t n = strcspn(v, ",\n");
		snprintf(set, sizeof(set), "%s=%.*s", keys[i], (int)n, v);
		struct car_settings one = back;
		CHECK(set, settings_parse(&one, set), "parse failed");
		back = one;
	}
	CHECK("float keys round-trip bit-identical", memcmp(&back, &test_cfg, sizeof(back)) == 0,
	      "SPD1 %.9g/%.9g SLW %.9g/%.9g KOP %.9g/%.9g WST %.9g/%.9g BLV %.9g/%.9g BML %.9g/%.9g",
	      (double)back.spd_clear, (double)test_cfg.spd_clear, (double)back.spd_slew,
	      (double)test_cfg.spd_slew, (double)back.kick_pct, (double)test_cfg.kick_pct,
	      (double)back.wrong_sensor_thresh, (double)test_cfg.wrong_sensor_thresh,
	      (double)back.bat_low, (double)test_cfg.bat_low, (double)back.bat_multiplier,
	      (double)test_cfg.bat_multiplier);
}

/* Until the control thread runs (before $BOOT:READY) nothing may move the
 * car: no thread would release a raw hold, and first-boot ESC calibration
 * may be running (UMB-39). Stop and read-only commands still work. */
static void not_ready_cases(void)
{
	static const char *const motion[] = {"$ESC:1500", "$SRV:90",  "$SRVCAL:90",
					     "$DRV:0,1.0", "$DRVEN",  "$START",
					     "$MONITOR",  "$TEST:esc", "$TEST:lidar"};
	for (size_t i = 0; i < ARRAY_SIZE(motion); i++) {
		char line[32];
		reset_io();
		ready = false;
		snprintf(line, sizeof(line), "%s\n", motion[i]);
		feeds(line);
		CHECK(motion[i], count("$NAK:not_ready") == 1 && count("$ACK") == 0 &&
					 esc_calls == 0 && srv_calls == 0 && cal_calls == 0,
		      "tx='%s'", fake_uart.tx);
	}
	/* Recovery and the OLED menu paths (START, SNS-recover, tests) answer
	 * through the same readiness check as the WiFi commands. */
	{
		static const uint8_t menu[] = {MCMD_START, MCMD_SNS_RECOVER, MCMD_TEST_BASE,
					       MCMD_TEST_BASE + 7};
		reset_io();
		ready = false;
		feeds("$RECOVER\n");
		CHECK("$RECOVER before ready", count("$NAK:not_ready") == 1 &&
						       count("$NAK:busy") == 0,
		      "tx='%s'", fake_uart.tx);
		for (size_t i = 0; i < ARRAY_SIZE(menu); i++) {
			reset_io();
			ready = false;
			uint8_t m = menu[i];
			k_msgq_put(&menu_cmd_q, &m, K_NO_WAIT);
			run_thread_once();
			flush_tx();
			CHECK("menu before ready", count("$NAK:not_ready") == 1 &&
							   count("$NAK:already_starting") == 0 &&
							   count("$NAK:busy") == 0 &&
							   count("$ACK") == 0,
			      "cmd=%u tx='%s'", (unsigned)m, fake_uart.tx);
		}
	}
	reset_io();
	ready = false;
	feeds("$STOP\n$PING\n$DRVOFF\n");
	CHECK("stop/read-only before ready", stops == 1 && count("$PONG") == 1 &&
						   count("$NAK:not_ready") == 0,
	      "stops=%d tx='%s'", stops, fake_uart.tx);
	ready = true;
}

/* UMB-44: a stuck bus must not look like absent sensors. */
static void i2c_scan_cases(void)
{
	reset_io();
	i2c_scan_mask_result = 0x3f;
	i2c_scan_rc = 0;
	feeds("$I2C\n");
	CHECK("$I2C ok", count("$I2C:VL53=6,MASK=3F,ADDRS=30-35,DEF29=0,STUCK=0\n") == 1,
	      "tx='%s'", fake_uart.tx);
	reset_io();
	i2c_scan_mask_result = 0x01;
	i2c_scan_rc = -EBUSY;
	feeds("$I2C\n");
	CHECK("$I2C stuck bus reported", count(",STUCK=1\n") == 1, "tx='%s'", fake_uart.tx);
	i2c_scan_mask_result = 0;
	i2c_scan_rc = 0;
}

int main(void)
{
	uart_dev = &fake_devices[1];
	i2c_scan_cases();
	not_ready_cases();
	framing_cases();
	raw_cmd_cases();
	servo_cal_cases();
	cfg_float_round_trip();
	if (failures) {
		printf("FAIL production wifi_cmd: %d check(s) failed\n", failures);
		return 1;
	}
#ifdef TEST_SERVO_CAL_OFF
	puts("PASS production wifi_cmd (race build): $SRVCAL -> $NAK:disabled, servo untouched");
#else
	puts("PASS production wifi_cmd: ISR->ring->line framing (overflow, ring overrun, "
	     "CRLF/CR, NUL, split, exact limit), $ESC/$SRV/$BEEP strict values + envelope, "
	     "$SRVCAL 0..180/strict/busy");
#endif
	return 0;
}
