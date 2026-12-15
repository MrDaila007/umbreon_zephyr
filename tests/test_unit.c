/*
 * test_unit.c — Host unit tests for umbreon_zephyr pure logic
 *
 * Build:  make -C tests
 * Run:    ./tests/test_unit
 *
 * Tests extracted static functions via copy-paste of their bodies.
 * When source changes — update these copies or expose via #ifdef UNIT_TEST.
 */

#include "zephyr_stubs.h"
#include "test_runner.h"

/* wifi_cipher.h is a header-only library of static inline helpers */
#include "../src/wifi_cipher.h"

/* ═══════════════════════════════════════════════════════════════════════════
 * Extracted functions under test (copies of static inlines from src/)
 * ═══════════════════════════════════════════════════════════════════════════ */

/* From tachometer.c:37-41 */
static inline uint32_t cyc_delta_us(uint32_t from_cyc, uint32_t to_cyc)
{
	uint32_t delta_cyc = to_cyc - from_cyc;
	return (uint32_t)k_cyc_to_us_floor64(delta_cyc);
}

/* From car.c:49-52 */
static inline int map_val(int x, int in_min, int in_max, int out_min, int out_max)
{
	return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}

static float speed_formula(float wheel_diam_m, int encoder_holes, uint32_t elapsed_us)
{
	if (elapsed_us == 0 || elapsed_us > 500000 || encoder_holes <= 0) {
		return 0.0f;
	}
	return ((float)M_PI * wheel_diam_m) /
	       ((float)encoder_holes * ((float)elapsed_us / 1e6f));
}

/* From tachometer.c: clamp + ISR threshold check */
static bool tach_pulse_is_valid(uint32_t delta_us, uint32_t filter_us)
{
	if (filter_us < 1U) {
		filter_us = 1U;
	}
	if (filter_us > 500U) {
		filter_us = 500U;
	}
	return delta_us >= filter_us;
}

/* ═══════════════════════════════════════════════════════════════════════════
 * Tests: cyc_delta_us()
 * ═══════════════════════════════════════════════════════════════════════════ */

TEST(test_cyc_delta_normal)
{
	/* 150 cycles at 150 MHz = 1 µs */
	uint32_t us = cyc_delta_us(0, 150);
	ASSERT_EQ(us, 1);
}

TEST(test_cyc_delta_larger)
{
	/* 15000 cycles = 100 µs */
	uint32_t us = cyc_delta_us(1000, 16000);
	ASSERT_EQ(us, 100);
}

TEST(test_cyc_delta_wraparound)
{
	/* Simulates cycle counter wrap: from near-max to near-zero */
	uint32_t from = 0xFFFFFFF0U;
	uint32_t to   = 0x00000096U;  /* 0x96 = 150 past wrap */
	/* delta_cyc = 0x96 - 0xFFFFFFF0 = 0xA6 = 166 cycles */
	uint32_t expected_cyc = to - from;  /* = 166 */
	uint32_t expected_us = (uint32_t)(expected_cyc / 150);
	uint32_t us = cyc_delta_us(from, to);
	ASSERT_EQ(us, expected_us);
}

TEST(test_cyc_delta_wraparound_large)
{
	/* Wrap with ~1 ms of cycles past wrap point */
	uint32_t from = 0xFFFF0000U;
	uint32_t to   = 0x00024B00U;  /* 150000 cycles past wrap + some */
	uint32_t delta_cyc = to - from;
	uint32_t expected_us = (uint32_t)(delta_cyc / 150);
	uint32_t us = cyc_delta_us(from, to);
	ASSERT_EQ(us, expected_us);
}

TEST(test_cyc_delta_zero)
{
	ASSERT_EQ(cyc_delta_us(5000, 5000), 0);
}

TEST(test_cyc_delta_one_ms)
{
	/* 150000 cycles = 1000 µs = 1 ms */
	ASSERT_EQ(cyc_delta_us(0, 150000), 1000);
}

/* ═══════════════════════════════════════════════════════════════════════════
 * Tests: map_val()
 * ═══════════════════════════════════════════════════════════════════════════ */

TEST(test_map_midpoint)
{
	ASSERT_EQ(map_val(5, 0, 10, 0, 100), 50);
}

TEST(test_map_min_boundary)
{
	ASSERT_EQ(map_val(0, 0, 10, 0, 100), 0);
}

TEST(test_map_max_boundary)
{
	ASSERT_EQ(map_val(10, 0, 10, 0, 100), 100);
}

TEST(test_map_reverse_output)
{
	/* Output range is inverted */
	ASSERT_EQ(map_val(5, 0, 10, 100, 0), 50);
}

TEST(test_map_negative_input)
{
	/* Input: [-1000, 1000] → output: [0, 180] */
	ASSERT_EQ(map_val(0, -1000, 1000, 0, 180), 90);
}

TEST(test_map_servo_realistic)
{
	/* Typical servo mapping: steer [-1000..1000] → [30..150] degrees */
	ASSERT_EQ(map_val(-1000, -1000, 1000, 30, 150), 30);
	ASSERT_EQ(map_val(0, -1000, 1000, 30, 150), 90);
	ASSERT_EQ(map_val(1000, -1000, 1000, 30, 150), 150);
}

TEST(test_map_esc_forward)
{
	/* ESC mapping: speed [0..1000] → [1500..1800] µs */
	ASSERT_EQ(map_val(0, 0, 1000, 1500, 1800), 1500);
	ASSERT_EQ(map_val(500, 0, 1000, 1500, 1800), 1650);
	ASSERT_EQ(map_val(1000, 0, 1000, 1500, 1800), 1800);
}

/* ═══════════════════════════════════════════════════════════════════════════
 * Tests: parse_set_pair()
 * ═══════════════════════════════════════════════════════════════════════════ */



















/* ═══════════════════════════════════════════════════════════════════════════
 * Tests: speed_formula (taho_get_speed core math)
 * ═══════════════════════════════════════════════════════════════════════════ */

TEST(test_speed_stationary)
{
	/* elapsed > 500ms → wheel stopped */
	ASSERT_FLOAT_EQ(speed_formula(0.065f, 62, 600000), 0.0f, 0.001f);
}

TEST(test_speed_zero_interval)
{
	ASSERT_FLOAT_EQ(speed_formula(0.065f, 62, 0), 0.0f, 0.001f);
}

TEST(test_speed_zero_encoder_holes)
{
	ASSERT_FLOAT_EQ(speed_formula(0.065f, 0, 1000), 0.0f, 0.001f);
}

TEST(test_speed_negative_encoder_holes)
{
	ASSERT_FLOAT_EQ(speed_formula(0.065f, -1, 1000), 0.0f, 0.001f);
}

TEST(test_speed_known_value)
{
	/* wheel_diam=0.065m, encoder_holes=62, elapsed=3300µs
	 * speed = π×0.065 / (62 × 0.0033) = 0.2042 / 0.2046 ≈ 0.998 m/s */
	float spd = speed_formula(0.065f, 62, 3300);
	ASSERT_FLOAT_EQ(spd, 0.998f, 0.01f);
}

TEST(test_speed_fast)
{
	/* 3 m/s → elapsed ≈ 1100 µs */
	/* speed = π×0.065 / (62 × 0.0011) = 0.2042 / 0.0682 ≈ 2.994 */
	float spd = speed_formula(0.065f, 62, 1100);
	ASSERT_FLOAT_EQ(spd, 2.994f, 0.01f);
}

TEST(test_speed_very_slow)
{
	/* elapsed = 490000 µs (just under 500ms cutoff) */
	float spd = speed_formula(0.065f, 62, 490000);
	ASSERT_TRUE(spd > 0.0f);  /* should still give a reading */
	ASSERT_TRUE(spd < 0.01f); /* but very slow */
}

/* ═══════════════════════════════════════════════════════════════════════════
 * Tests: tach pulse glitch filter
 * ═══════════════════════════════════════════════════════════════════════════ */

TEST(test_tach_filter_rejects_below_threshold)
{
	ASSERT_FALSE(tach_pulse_is_valid(34, 35));
}

TEST(test_tach_filter_accepts_at_threshold)
{
	ASSERT_TRUE(tach_pulse_is_valid(35, 35));
}

TEST(test_tach_filter_accepts_above_threshold)
{
	ASSERT_TRUE(tach_pulse_is_valid(60, 35));
}

TEST(test_tach_filter_clamp_low)
{
	ASSERT_FALSE(tach_pulse_is_valid(0, 0));
	ASSERT_TRUE(tach_pulse_is_valid(1, 0));
}

TEST(test_tach_filter_clamp_high)
{
	ASSERT_FALSE(tach_pulse_is_valid(499, 999));
	ASSERT_TRUE(tach_pulse_is_valid(500, 999));
}

/* ═══════════════════════════════════════════════════════════════════════════
 * Tests: RUN start-state machine invariants
 * ═══════════════════════════════════════════════════════════════════════════ */

struct detect_result {
	int stuck_time;
	int stall_time;
	bool trigger;
};

static struct detect_result stuck_stall_detect(
	int prev_stuck, int prev_stall,
	bool c_fl, bool c_fr, bool low_speed,
	float spd, int stuck_thresh, int stall_thresh)
{
	struct detect_result r = { .trigger = false };
	bool blocked = c_fl || c_fr;

	/* Path 1: sensor-confirmed wall hit */
	r.stuck_time = blocked ? prev_stuck + 1 : 0;
	if (r.stuck_time > stuck_thresh) {
		r.trigger = true;
		r.stall_time = prev_stall;
		return r;
	}

	/* Path 2: motor stall */
	r.stall_time = (stall_thresh > 0 && low_speed && spd > 0.05f)
			? prev_stall + 1 : 0;
	if (r.stall_time > stall_thresh) {
		r.stall_time = 0;
		r.trigger = true;
	}
	return r;
}

TEST(test_stall_no_trigger_when_moving)
{
	/* Speed OK, no wall → both counters stay 0 */
	struct detect_result r = stuck_stall_detect(
		0, 0,		/* prev_stuck, prev_stall */
		false, false,	/* c_fl, c_fr */
		false,		/* low_speed = false (moving) */
		0.48f,		/* spd (commanded) */
		25, 50);	/* stuck_thresh, stall_thresh */
	ASSERT_EQ(r.stuck_time, 0);
	ASSERT_EQ(r.stall_time, 0);
	ASSERT_FALSE(r.trigger);
}

TEST(test_wall_hit_increments_even_with_tach_noise)
{
	/* Front close should not rely on low_speed; tach noise may report motion. */
	struct detect_result r = stuck_stall_detect(
		10, 0,
		true, false,	/* wall detected */
		false,		/* tachometer still reports moving */
		0.48f, 25, 50);
	ASSERT_EQ(r.stuck_time, 11);
	ASSERT_EQ(r.stall_time, 0);
	ASSERT_FALSE(r.trigger);
}

TEST(test_wall_hit_triggers_even_with_tach_noise)
{
	/* Regression: wall-hit recovery must fire even if low_speed is false. */
	struct detect_result r = stuck_stall_detect(
		25, 0,
		false, true,	/* one front sensor is enough */
		false,		/* noisy tachometer */
		0.48f, 25, 50);
	ASSERT_TRUE(r.trigger);
	ASSERT_EQ(r.stuck_time, 26);
}

TEST(test_stall_no_trigger_not_commanded)
{
	/* Motor not spinning but speed not commanded → stall should NOT fire */
	struct detect_result r = stuck_stall_detect(
		0, 0, false, false,
		true,		/* low_speed */
		0.0f,		/* spd = 0 (not commanded) */
		25, 50);
	ASSERT_EQ(r.stall_time, 0);
	ASSERT_FALSE(r.trigger);
}

TEST(test_stall_increments_without_wall)
{
	/* Motor stalled, speed commanded, no wall → stall_time increments */
	struct detect_result r = stuck_stall_detect(
		0, 10, false, false,
		true,		/* low_speed */
		0.48f,		/* spd commanded */
		25, 50);
	ASSERT_EQ(r.stuck_time, 0);  /* no wall → stuck stays 0 */
	ASSERT_EQ(r.stall_time, 11); /* incremented from 10 */
	ASSERT_FALSE(r.trigger);
}

TEST(test_stall_triggers_at_threshold)
{
	/* stall_time reaches stall_thresh+1 → trigger, counter resets */
	struct detect_result r = stuck_stall_detect(
		0, 50, false, false,
		true, 0.48f, 25, 50);
	ASSERT_TRUE(r.trigger);
	ASSERT_EQ(r.stall_time, 0);  /* reset after trigger */
}

TEST(test_stuck_triggers_before_stall)
{
	/* Both conditions met → stuck_time triggers first (lower thresh) */
	struct detect_result r = stuck_stall_detect(
		25, 20,		/* prev_stuck at threshold, prev_stall below */
		true, false,	/* wall detected */
		true, 0.48f, 25, 50);
	ASSERT_TRUE(r.trigger);
	ASSERT_EQ(r.stuck_time, 26);  /* exceeded stuck_thresh */
}

TEST(test_stall_disabled_when_zero)
{
	/* stall_thresh = 0 → stall path disabled */
	struct detect_result r = stuck_stall_detect(
		0, 99, false, false,
		true, 0.48f, 25, 0);
	ASSERT_EQ(r.stall_time, 0);
	ASSERT_FALSE(r.trigger);
}

TEST(test_stall_resets_on_speed_recovery)
{
	/* Was stalling, motor starts spinning → stall_time resets */
	struct detect_result r = stuck_stall_detect(
		0, 30, false, false,
		false,		/* low_speed = false (recovered) */
		0.48f, 25, 50);
	ASSERT_EQ(r.stall_time, 0);
	ASSERT_FALSE(r.trigger);
}

TEST(test_stuck_sensor_confirmed_still_works)
{
	/* Regression: wall + low_speed still triggers at stuck_thresh */
	struct detect_result r = stuck_stall_detect(
		25, 0,
		true, true,	/* both front sensors see wall */
		true, 0.48f, 25, 50);
	ASSERT_TRUE(r.trigger);
	ASSERT_EQ(r.stuck_time, 26);
}

/* ═══════════════════════════════════════════════════════════════════════════
 * Tests: parse_wifi_status_line (copy from wifi_cmd.c)
 * ═══════════════════════════════════════════════════════════════════════════ */

static volatile bool test_ws_ready;
static volatile bool test_ws_is_ap;
static volatile int  test_ws_rssi;
static char          test_ws_ssid[33];
static char          test_ws_ip[16];

static void test_parse_wifi_status_line(const char *line)
{
	const char *rest = line + 2;
	if (strncmp(rest, "Mode:", 5) == 0) {
		const char *val = rest + 5;
		while (*val == ' ') val++;
		test_ws_is_ap = (strncmp(val, "AP", 2) == 0);
	} else if (strncmp(rest, "RSSI:", 5) == 0) {
		const char *val = rest + 5;
		while (*val == ' ') val++;
		test_ws_rssi = atoi(val);
	} else if (strncmp(rest, "Status:", 7) == 0) {
		const char *val = rest + 7;
		while (*val == ' ') val++;
		test_ws_ready = (strncmp(val, "ready", 5) == 0);
	} else if (strncmp(rest, "SSID:", 5) == 0) {
		const char *val = rest + 5;
		while (*val == ' ') val++;
		uint8_t enc[33], plain[33];
		int n = cfg_from_hex(val, enc, sizeof(enc) - 1);
		if (n > 0) {
			cfg_xor(enc, plain, (size_t)n);
			plain[n] = '\0';
			memcpy(test_ws_ssid, plain, (size_t)n + 1);
		}
	} else if (strncmp(rest, "IP:", 3) == 0) {
		const char *val = rest + 3;
		while (*val == ' ') val++;
		strncpy(test_ws_ip, val, sizeof(test_ws_ip) - 1);
		test_ws_ip[sizeof(test_ws_ip) - 1] = '\0';
	}
}

/* From screen_dashboard.c — copy of rssi_to_bars */
static int test_rssi_to_bars(int rssi)
{
	if (rssi >= -60) return 4;
	if (rssi >= -70) return 3;
	if (rssi >= -80) return 2;
	if (rssi >= -90) return 1;
	return 0;
}

TEST(test_wifi_parse_mode_sta)
{
	test_ws_is_ap = true;
	test_parse_wifi_status_line("# Mode:  STA");
	ASSERT_FALSE(test_ws_is_ap);
}

TEST(test_wifi_parse_mode_ap)
{
	test_ws_is_ap = false;
	test_parse_wifi_status_line("# Mode:  AP");
	ASSERT_TRUE(test_ws_is_ap);
}

TEST(test_wifi_parse_rssi_negative)
{
	test_ws_rssi = 0;
	test_parse_wifi_status_line("# RSSI:  -65");
	ASSERT_EQ(test_ws_rssi, -65);
}

TEST(test_wifi_parse_rssi_strong)
{
	test_ws_rssi = 0;
	test_parse_wifi_status_line("# RSSI:  -42");
	ASSERT_EQ(test_ws_rssi, -42);
}

TEST(test_wifi_parse_status_ready)
{
	test_ws_ready = false;
	test_parse_wifi_status_line("# Status: ready");
	ASSERT_TRUE(test_ws_ready);
}

TEST(test_wifi_parse_status_other)
{
	test_ws_ready = true;
	test_parse_wifi_status_line("# Status: other");
	ASSERT_FALSE(test_ws_ready);
}

TEST(test_wifi_parse_unknown_key_ignored)
{
	test_ws_ready = false;
	test_ws_rssi  = -55;
	test_ws_is_ap = true;
	/* UNKNOWN: is a key that doesn't match any handler — state unchanged */
	test_parse_wifi_status_line("# UNKNOWN: whatever");
	ASSERT_FALSE(test_ws_ready);
	ASSERT_EQ(test_ws_rssi, -55);
	ASSERT_TRUE(test_ws_is_ap);
}

TEST(test_rssi_bars_excellent)
{
	ASSERT_EQ(test_rssi_to_bars(-55), 4);
	ASSERT_EQ(test_rssi_to_bars(-60), 4);
}

TEST(test_rssi_bars_good)
{
	ASSERT_EQ(test_rssi_to_bars(-61), 3);
	ASSERT_EQ(test_rssi_to_bars(-70), 3);
}

TEST(test_rssi_bars_fair)
{
	ASSERT_EQ(test_rssi_to_bars(-71), 2);
	ASSERT_EQ(test_rssi_to_bars(-80), 2);
}

TEST(test_rssi_bars_poor)
{
	ASSERT_EQ(test_rssi_to_bars(-81), 1);
	ASSERT_EQ(test_rssi_to_bars(-90), 1);
}

TEST(test_rssi_bars_none)
{
	ASSERT_EQ(test_rssi_to_bars(-91), 0);
	ASSERT_EQ(test_rssi_to_bars(-100), 0);
}

/* ═══════════════════════════════════════════════════════════════════════════
 * Tests: wifi_cipher (cfg_xor / cfg_to_hex / cfg_from_hex)
 * ═══════════════════════════════════════════════════════════════════════════ */

TEST(test_cipher_xor_roundtrip)
{
	const char *plain = "MySSID\tMyPassword";
	size_t n = strlen(plain);
	uint8_t enc[64], dec[64];
	cfg_xor((const uint8_t *)plain, enc, n);
	cfg_xor(enc, dec, n);
	dec[n] = '\0';
	ASSERT_TRUE(memcmp(dec, plain, n) == 0);
}

TEST(test_cipher_hex_encode_decode_roundtrip)
{
	const uint8_t data[] = {0xA3, 0x00, 0xFF, 0x7F, 0x01};
	char hex[16];
	cfg_to_hex(data, sizeof(data), hex, sizeof(hex));
	uint8_t out[5];
	int n = cfg_from_hex(hex, out, sizeof(out));
	ASSERT_EQ(n, 5);
	ASSERT_TRUE(memcmp(out, data, 5) == 0);
}

TEST(test_cipher_full_cycle)
{
	/* Encode ssid+pass → hex, then decode → compare original */
	const char *ssid = "RoboNet";
	const char *pass  = "secret42";
	char plain[100];
	int n = snprintf(plain, sizeof(plain), "%s\t%s", ssid, pass);
	uint8_t enc[100];
	cfg_xor((const uint8_t *)plain, enc, (size_t)n);
	char hex[200];
	cfg_to_hex(enc, (size_t)n, hex, sizeof(hex));

	/* Decode */
	uint8_t enc2[100], plain2[101];
	int m = cfg_from_hex(hex, enc2, sizeof(enc2));
	ASSERT_EQ(m, n);
	cfg_xor(enc2, plain2, (size_t)m);
	plain2[m] = '\0';
	ASSERT_TRUE(strcmp((char *)plain2, plain) == 0);
}

/* ═══════════════════════════════════════════════════════════════════════════
 * IMU accessor logic (extracted static state + functions from imu.c)
 * ═══════════════════════════════════════════════════════════════════════════ */

static float _gyro_bias_test;
static float _accel_bias_test[3];

static float extracted_get_gyro_bias(void) { return _gyro_bias_test; }
static void  extracted_get_accel_bias(float *x, float *y, float *z)
{
	*x = _accel_bias_test[0];
	*y = _accel_bias_test[1];
	*z = _accel_bias_test[2];
}

TEST(test_imu_gyro_bias_zero) {
	_gyro_bias_test = 0.0f;
	ASSERT_FLOAT_EQ(extracted_get_gyro_bias(), 0.0f, 1e-6f);
}

TEST(test_imu_gyro_bias_negative) {
	_gyro_bias_test = -0.12f;
	ASSERT_FLOAT_EQ(extracted_get_gyro_bias(), -0.12f, 1e-5f);
}

TEST(test_imu_accel_bias_zero) {
	_accel_bias_test[0] = 0.0f;
	_accel_bias_test[1] = 0.0f;
	_accel_bias_test[2] = 0.0f;
	float x, y, z;
	extracted_get_accel_bias(&x, &y, &z);
	ASSERT_FLOAT_EQ(x, 0.0f, 1e-6f);
	ASSERT_FLOAT_EQ(y, 0.0f, 1e-6f);
	ASSERT_FLOAT_EQ(z, 0.0f, 1e-6f);
}

TEST(test_imu_accel_bias_values) {
	_accel_bias_test[0] =  0.10f;
	_accel_bias_test[1] = -0.20f;
	_accel_bias_test[2] =  9.81f;
	float x, y, z;
	extracted_get_accel_bias(&x, &y, &z);
	ASSERT_FLOAT_EQ(x,  0.10f, 1e-5f);
	ASSERT_FLOAT_EQ(y, -0.20f, 1e-5f);
	ASSERT_FLOAT_EQ(z,  9.81f, 1e-4f);
}

/* ═══════════════════════════════════════════════════════════════════════════
 * Tests: parse_wifi_status_line — SSID cipher decode and IP
 * ═══════════════════════════════════════════════════════════════════════════ */

TEST(test_wifi_parse_ssid_cipher_roundtrip)
{
	/* Encrypt "HomeNet", hex-encode it, put it in a status line */
	const char *ssid = "HomeNet";
	size_t n = strlen(ssid);
	uint8_t enc[33];
	char hex[67];
	cfg_xor((const uint8_t *)ssid, enc, n);
	cfg_to_hex(enc, n, hex, sizeof(hex));

	char line[128];
	snprintf(line, sizeof(line), "# SSID: %s", hex);

	memset(test_ws_ssid, 0, sizeof(test_ws_ssid));
	test_parse_wifi_status_line(line);
	ASSERT_TRUE(strcmp(test_ws_ssid, ssid) == 0);
}

TEST(test_wifi_parse_ip)
{
	memset(test_ws_ip, 0, sizeof(test_ws_ip));
	test_parse_wifi_status_line("# IP: 192.168.1.42");
	ASSERT_TRUE(strcmp(test_ws_ip, "192.168.1.42") == 0);
}

TEST(test_wifi_parse_ip_zeroes)
{
	memset(test_ws_ip, 0, sizeof(test_ws_ip));
	test_parse_wifi_status_line("# IP: 0.0.0.0");
	ASSERT_TRUE(strcmp(test_ws_ip, "0.0.0.0") == 0);
}

/* ═══════════════════════════════════════════════════════════════════════════
 * Main
 * ═══════════════════════════════════════════════════════════════════════════ */

int main(void)
{
	RUN_TEST(test_cyc_delta_normal);
	RUN_TEST(test_cyc_delta_larger);
	RUN_TEST(test_cyc_delta_wraparound);
	RUN_TEST(test_cyc_delta_wraparound_large);
	RUN_TEST(test_cyc_delta_zero);
	RUN_TEST(test_cyc_delta_one_ms);
	RUN_TEST(test_map_midpoint);
	RUN_TEST(test_map_min_boundary);
	RUN_TEST(test_map_max_boundary);
	RUN_TEST(test_map_reverse_output);
	RUN_TEST(test_map_negative_input);
	RUN_TEST(test_map_servo_realistic);
	RUN_TEST(test_map_esc_forward);
	RUN_TEST(test_speed_stationary);
	RUN_TEST(test_speed_zero_interval);
	RUN_TEST(test_speed_zero_encoder_holes);
	RUN_TEST(test_speed_negative_encoder_holes);
	RUN_TEST(test_speed_known_value);
	RUN_TEST(test_speed_fast);
	RUN_TEST(test_speed_very_slow);
	RUN_TEST(test_tach_filter_rejects_below_threshold);
	RUN_TEST(test_tach_filter_accepts_at_threshold);
	RUN_TEST(test_tach_filter_accepts_above_threshold);
	RUN_TEST(test_tach_filter_clamp_low);
	RUN_TEST(test_tach_filter_clamp_high);
	RUN_TEST(test_stall_no_trigger_when_moving);
	RUN_TEST(test_wall_hit_increments_even_with_tach_noise);
	RUN_TEST(test_wall_hit_triggers_even_with_tach_noise);
	RUN_TEST(test_stall_no_trigger_not_commanded);
	RUN_TEST(test_stall_increments_without_wall);
	RUN_TEST(test_stall_triggers_at_threshold);
	RUN_TEST(test_stuck_triggers_before_stall);
	RUN_TEST(test_stall_disabled_when_zero);
	RUN_TEST(test_stall_resets_on_speed_recovery);
	RUN_TEST(test_stuck_sensor_confirmed_still_works);
	RUN_TEST(test_wifi_parse_mode_sta);
	RUN_TEST(test_wifi_parse_mode_ap);
	RUN_TEST(test_wifi_parse_rssi_negative);
	RUN_TEST(test_wifi_parse_rssi_strong);
	RUN_TEST(test_wifi_parse_status_ready);
	RUN_TEST(test_wifi_parse_status_other);
	RUN_TEST(test_wifi_parse_unknown_key_ignored);
	RUN_TEST(test_rssi_bars_excellent);
	RUN_TEST(test_rssi_bars_good);
	RUN_TEST(test_rssi_bars_fair);
	RUN_TEST(test_rssi_bars_poor);
	RUN_TEST(test_rssi_bars_none);
	RUN_TEST(test_cipher_xor_roundtrip);
	RUN_TEST(test_cipher_hex_encode_decode_roundtrip);
	RUN_TEST(test_cipher_full_cycle);
	RUN_TEST(test_imu_gyro_bias_zero);
	RUN_TEST(test_imu_gyro_bias_negative);
	RUN_TEST(test_imu_accel_bias_zero);
	RUN_TEST(test_imu_accel_bias_values);
	RUN_TEST(test_wifi_parse_ssid_cipher_roundtrip);
	RUN_TEST(test_wifi_parse_ip);
	RUN_TEST(test_wifi_parse_ip_zeroes);
	TEST_SUMMARY();
}
