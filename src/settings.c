/*
 * settings.c — Persistent configuration via Zephyr NVS
 *
 * Stores runtime-configurable parameters to flash.
 * NVS key 1 = CarSettings blob + checksum.
 */

#include "settings.h"
#include "tachometer.h"
#include "timescale.h"

#include <zephyr/kernel.h>
#include <zephyr/drivers/flash.h>
#include <zephyr/storage/flash_map.h>
#include <zephyr/kvss/nvs.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>
#include <math.h>
#include <string.h>

LOG_MODULE_REGISTER(settings, LOG_LEVEL_INF);

/* ─── NVS setup ───────────────────────────────────────────────────────────── */
#define NVS_PARTITION      storage_partition
#define NVS_PARTITION_ID   PARTITION_ID(NVS_PARTITION)

#define NVS_KEY_SETTINGS   1
#define NVS_KEY_TRACK_HDR  2
#define NVS_KEY_TRACK_DATA 3

#define SETTINGS_MAGIC     0x554D4252  /* "UMBR" */
#define SETTINGS_VERSION   15
#define SETTINGS_VERSION_V14 14
#define SETTINGS_VERSION_V13 13
#define SETTINGS_VERSION_V12 12
#define SETTINGS_VERSION_V11 11
#define SETTINGS_VERSION_V10 10

static struct nvs_fs nvs;
static bool nvs_ready;

/* ─── NVS storage structure (packed for flash) ────────────────────────────── */
/* v14 stores the servo points (0..180) as uint8_t. v10..v13 declared them
 * int8_t, but every record holds the same byte, so all versions read them as
 * uint8_t: a v13 "150" (0x96) loads as 150, not -106 (UMB-8). v13 and v14
 * share this exact layout and differ only in the version byte. */
struct __attribute__((packed)) nvs_settings {
	uint32_t magic;
	uint8_t  version;
	int16_t  front_obstacle_dist;
	int16_t  side_open_dist;
	int16_t  all_close_dist;
	int16_t  close_front_dist;
	float    pid_kp;
	float    pid_ki;
	float    pid_kd;
	int16_t  min_speed;
	int16_t  max_speed;
	int16_t  min_bspeed;
	uint8_t  min_point;
	uint8_t  max_point;
	uint8_t  neutral_point;
	int16_t  encoder_holes;
	float    wheel_diam_m;
	int16_t  loop_ms;
	float    spd_clear;
	float    spd_blocked;
	float    spd_slew;
	float    kick_pct;
	int16_t  kick_ms;
	int16_t  corner_kick_us;
	float    coe_clear;
	float    coe_blocked;
	float    wrong_dir_deg;
	uint8_t  race_cw;
	int16_t  stuck_thresh;
	int16_t  stall_thresh;
	int16_t  reverse_brake_cmd;
	int16_t  reverse_drive_cmd;
	int16_t  reverse_brake_ms;
	int16_t  reverse_drive_ms;
	int16_t  long_reverse_brake_ms;
	int16_t  long_reverse_drive_ms;
	float    long_forward_speed_cap;
	int16_t  long_forward_ms;
	uint8_t  wrong_detect_mode;
	uint8_t  wrong_maneuver_mode;
	float    wrong_sensor_thresh;
	int16_t  burst_stop_ms;
	int16_t  burst_pre_steer_ms;
	float    burst_forward_speed;
	int16_t  burst_forward_ms;
	uint8_t  imu_rotate;
	uint8_t  servo_reverse;
	uint8_t  calibrated;
	uint8_t  bat_enabled;
	float    bat_multiplier;
	float    bat_low;
	int16_t  tach_glitch_filter_us;
	uint8_t  checksum;
};

struct __attribute__((packed)) nvs_settings_v12 {
	uint32_t magic;
	uint8_t  version;
	int16_t  front_obstacle_dist;
	int16_t  side_open_dist;
	int16_t  all_close_dist;
	int16_t  close_front_dist;
	float    pid_kp;
	float    pid_ki;
	float    pid_kd;
	int16_t  min_speed;
	int16_t  max_speed;
	int16_t  min_bspeed;
	uint8_t  min_point;
	uint8_t  max_point;
	uint8_t  neutral_point;
	int16_t  encoder_holes;
	float    wheel_diam_m;
	int16_t  loop_ms;
	float    spd_clear;
	float    spd_blocked;
	float    spd_slew;
	float    kick_pct;
	int16_t  kick_ms;
	int16_t  corner_kick_us;
	float    coe_clear;
	float    coe_blocked;
	float    wrong_dir_deg;
	uint8_t  race_cw;
	int16_t  stuck_thresh;
	int16_t  stall_thresh;
	int16_t  reverse_brake_cmd;
	int16_t  reverse_drive_cmd;
	int16_t  reverse_brake_ms;
	int16_t  reverse_drive_ms;
	int16_t  long_reverse_brake_ms;
	int16_t  long_reverse_drive_ms;
	float    long_forward_speed_cap;
	int16_t  long_forward_ms;
	uint8_t  imu_rotate;
	uint8_t  servo_reverse;
	uint8_t  calibrated;
	uint8_t  bat_enabled;
	float    bat_multiplier;
	float    bat_low;
	int16_t  tach_glitch_filter_us;
	uint8_t  checksum;
};

struct __attribute__((packed)) nvs_settings_v11 {
	uint32_t magic;
	uint8_t  version;
	int16_t  front_obstacle_dist;
	int16_t  side_open_dist;
	int16_t  all_close_dist;
	int16_t  close_front_dist;
	float    pid_kp;
	float    pid_ki;
	float    pid_kd;
	int16_t  min_speed;
	int16_t  max_speed;
	int16_t  min_bspeed;
	uint8_t  min_point;
	uint8_t  max_point;
	uint8_t  neutral_point;
	int16_t  encoder_holes;
	float    wheel_diam_m;
	int16_t  loop_ms;
	float    spd_clear;
	float    spd_blocked;
	float    spd_slew;
	float    kick_pct;
	int16_t  kick_ms;
	int16_t  corner_kick_us;
	float    coe_clear;
	float    coe_blocked;
	float    wrong_dir_deg;
	uint8_t  race_cw;
	int16_t  stuck_thresh;
	int16_t  stall_thresh;
	int16_t  reverse_brake_cmd;
	int16_t  reverse_drive_cmd;
	int16_t  reverse_brake_ms;
	int16_t  reverse_drive_ms;
	int16_t  long_reverse_brake_ms;
	int16_t  long_reverse_drive_ms;
	uint8_t  imu_rotate;
	uint8_t  servo_reverse;
	uint8_t  calibrated;
	uint8_t  bat_enabled;
	float    bat_multiplier;
	float    bat_low;
	int16_t  tach_glitch_filter_us;
	uint8_t  checksum;
};

struct __attribute__((packed)) nvs_settings_v10 {
	uint32_t magic;
	uint8_t  version;
	int16_t  front_obstacle_dist;
	int16_t  side_open_dist;
	int16_t  all_close_dist;
	int16_t  close_front_dist;
	float    pid_kp;
	float    pid_ki;
	float    pid_kd;
	int16_t  min_speed;
	int16_t  max_speed;
	int16_t  min_bspeed;
	uint8_t  min_point;
	uint8_t  max_point;
	uint8_t  neutral_point;
	int16_t  encoder_holes;
	float    wheel_diam_m;
	int16_t  loop_ms;
	float    spd_clear;
	float    spd_blocked;
	float    spd_slew;
	float    kick_pct;
	int16_t  kick_ms;
	float    coe_clear;
	float    coe_blocked;
	float    wrong_dir_deg;
	uint8_t  race_cw;
	int16_t  stuck_thresh;
	int16_t  stall_thresh;
	uint8_t  imu_rotate;
	uint8_t  servo_reverse;
	uint8_t  calibrated;
	uint8_t  bat_enabled;
	float    bat_multiplier;
	float    bat_low;
	int16_t  tach_glitch_filter_us;
	uint8_t  checksum;
};

/* ─── Global configuration ────────────────────────────────────────────────── */
static struct car_settings cfg;
static K_MUTEX_DEFINE(cfg_mutex);

/* UMB-64: STK/STL are ms (schema v15). Records of schema <= v14 hold control
 * ticks; convert once with the LMS stored in the same record. The record
 * stays old until the next $SAVE stamps v15, so the conversion never runs
 * on an already converted value. Old firmware reading a v15 record would
 * take ms as ticks (downgrade is out of scope). */
#define STUCK_THRESH_MAX_MS 10000
#define STALL_THRESH_MAX_MS 20000

/* Nonzero thresholds are at least one control period (cross-field rule in
 * settings_validate), so a loaded value can never put cfg in a rejected
 * state. Runs after the tick -> ms migration (which needs the raw value). */
static void enforce_min_thresholds(void)
{
	if (cfg.stuck_thresh != 0) {
		cfg.stuck_thresh = MAX(cfg.stuck_thresh, cfg.loop_ms);
	}
	if (cfg.stall_thresh != 0) {
		cfg.stall_thresh = MAX(cfg.stall_thresh, cfg.loop_ms);
	}
}

static void migrate_thresholds_ticks_to_ms(void)
{
	/* old range was 0..1000 ticks */
	cfg.stuck_thresh = ts_migrate_ticks_to_ms(CLAMP(cfg.stuck_thresh, 0, 1000),
						  cfg.loop_ms, STUCK_THRESH_MAX_MS);
	cfg.stall_thresh = ts_migrate_ticks_to_ms(CLAMP(cfg.stall_thresh, 0, 1000),
						  cfg.loop_ms, STALL_THRESH_MAX_MS);
}

/* ─── Defaults ────────────────────────────────────────────────────────────── */
static void sanitize_cfg(void)
{
	cfg.front_obstacle_dist = CLAMP(cfg.front_obstacle_dist, 10, MAX_SENSOR_RANGE);
	cfg.side_open_dist = CLAMP(cfg.side_open_dist, 10, MAX_SENSOR_RANGE);
	cfg.all_close_dist = CLAMP(cfg.all_close_dist, 10, MAX_SENSOR_RANGE);
	cfg.close_front_dist = CLAMP(cfg.close_front_dist, 10, MAX_SENSOR_RANGE);

	cfg.min_speed = CLAMP(cfg.min_speed, 1500, 2000);
	cfg.max_speed = CLAMP(cfg.max_speed, 1500, 2000);
	cfg.min_bspeed = CLAMP(cfg.min_bspeed, 1000, 1500);
	if (cfg.max_speed < cfg.min_speed) {
		cfg.max_speed = cfg.min_speed;
	}

	cfg.min_point = CLAMP(cfg.min_point, 0, 180);
	cfg.max_point = CLAMP(cfg.max_point, 0, 180);
	cfg.max_point = MAX(cfg.max_point, cfg.min_point);
	cfg.neutral_point = CLAMP(cfg.neutral_point, cfg.min_point, cfg.max_point);

	cfg.encoder_holes = CLAMP(cfg.encoder_holes, 1, 2000);
	cfg.loop_ms = CLAMP(cfg.loop_ms, 10, 1000);
	cfg.kick_ms = CLAMP(cfg.kick_ms, 0, 5000);
	cfg.stuck_thresh = CLAMP(cfg.stuck_thresh, 0, STUCK_THRESH_MAX_MS);
	cfg.stall_thresh = CLAMP(cfg.stall_thresh, 0, STALL_THRESH_MAX_MS);
	cfg.corner_kick_us = CLAMP(cfg.corner_kick_us, 0, 120);
	cfg.reverse_brake_cmd = CLAMP(cfg.reverse_brake_cmd, -1000, 0);
	cfg.reverse_drive_cmd = CLAMP(cfg.reverse_drive_cmd, -1000, 0);
	cfg.reverse_brake_ms = CLAMP(cfg.reverse_brake_ms, 0, 5000);
	cfg.reverse_drive_ms = CLAMP(cfg.reverse_drive_ms, 0, 5000);
	cfg.long_reverse_brake_ms = CLAMP(cfg.long_reverse_brake_ms, 0, 5000);
	cfg.long_reverse_drive_ms = CLAMP(cfg.long_reverse_drive_ms, 0, 5000);
	cfg.long_forward_ms = CLAMP(cfg.long_forward_ms, 0, 5000);
	cfg.tach_glitch_filter_us = CLAMP(cfg.tach_glitch_filter_us, 1, 500);

	cfg.pid_kp = CLAMP(cfg.pid_kp, 0.0f, 5000.0f);
	cfg.pid_ki = CLAMP(cfg.pid_ki, 0.0f, 10000.0f);
	cfg.pid_kd = CLAMP(cfg.pid_kd, 0.0f, 2000.0f);
	cfg.wheel_diam_m = CLAMP(cfg.wheel_diam_m, 0.01f, 1.0f);
	cfg.spd_clear = CLAMP(cfg.spd_clear, 0.0f, 5.0f);
	cfg.spd_blocked = CLAMP(cfg.spd_blocked, 0.0f, 5.0f);
	cfg.spd_slew = CLAMP(cfg.spd_slew, 0.0f, 20.0f);
	cfg.kick_pct = CLAMP(cfg.kick_pct, 0.0f, 80.0f);
	cfg.coe_clear = CLAMP(cfg.coe_clear, 0.0f, 5.0f);
	cfg.coe_blocked = CLAMP(cfg.coe_blocked, 0.0f, 5.0f);
	cfg.long_forward_speed_cap = CLAMP(cfg.long_forward_speed_cap, 0.0f, 2.0f);
	cfg.wrong_dir_deg = CLAMP(cfg.wrong_dir_deg, 1.0f, 360.0f);
	cfg.wrong_detect_mode = CLAMP(cfg.wrong_detect_mode, 0, 1);
	cfg.wrong_maneuver_mode = CLAMP(cfg.wrong_maneuver_mode, 0, 1);
	cfg.wrong_sensor_thresh = CLAMP(cfg.wrong_sensor_thresh, -10000.0f, 10000.0f);
	cfg.burst_stop_ms = CLAMP(cfg.burst_stop_ms, 0, 5000);
	cfg.burst_pre_steer_ms = CLAMP(cfg.burst_pre_steer_ms, 0, 5000);
	cfg.burst_forward_ms = CLAMP(cfg.burst_forward_ms, 0, 5000);
	cfg.burst_forward_speed = CLAMP(cfg.burst_forward_speed, 0.0f, 5.0f);
	cfg.bat_multiplier = CLAMP(cfg.bat_multiplier, 0.1f, 20.0f);
	cfg.bat_low = CLAMP(cfg.bat_low, 0.1f, 20.0f);

	if (!isfinite(cfg.pid_kp)) cfg.pid_kp = 0.0f;
	if (!isfinite(cfg.pid_ki)) cfg.pid_ki = 0.0f;
	if (!isfinite(cfg.pid_kd)) cfg.pid_kd = 0.0f;
	if (!isfinite(cfg.wheel_diam_m)) cfg.wheel_diam_m = 0.06f;
	if (!isfinite(cfg.spd_clear)) cfg.spd_clear = 0.0f;
	if (!isfinite(cfg.spd_blocked)) cfg.spd_blocked = 0.0f;
	if (!isfinite(cfg.spd_slew)) cfg.spd_slew = 0.0f;
	if (!isfinite(cfg.kick_pct)) cfg.kick_pct = 0.0f;
	if (!isfinite(cfg.coe_clear)) cfg.coe_clear = 0.0f;
	if (!isfinite(cfg.coe_blocked)) cfg.coe_blocked = 0.0f;
	if (!isfinite(cfg.long_forward_speed_cap)) cfg.long_forward_speed_cap = 0.18f;
	if (!isfinite(cfg.wrong_dir_deg)) cfg.wrong_dir_deg = 120.0f;
	if (!isfinite(cfg.wrong_sensor_thresh)) cfg.wrong_sensor_thresh = -20.0f;
	if (!isfinite(cfg.burst_forward_speed)) cfg.burst_forward_speed = 2.5f;
	if (!isfinite(cfg.bat_multiplier)) cfg.bat_multiplier = 4.85f;
	if (!isfinite(cfg.bat_low)) cfg.bat_low = 6.0f;
}

/* ─── Checksum ────────────────────────────────────────────────────────────── */
static uint8_t compute_checksum(const struct nvs_settings *s)
{
	uint8_t sum = 0;
	const uint8_t *p = (const uint8_t *)s;
	size_t len = sizeof(*s) - 1;  /* exclude checksum byte */
	for (size_t i = 0; i < len; i++) {
		sum += p[i];
	}
	return sum;
}

static uint8_t compute_checksum_v10(const struct nvs_settings_v10 *s)
{
	uint8_t sum = 0;
	const uint8_t *p = (const uint8_t *)s;
	size_t len = sizeof(*s) - 1;  /* exclude checksum byte */
	for (size_t i = 0; i < len; i++) {
		sum += p[i];
	}
	return sum;
}

static uint8_t compute_checksum_v11(const struct nvs_settings_v11 *s)
{
	uint8_t sum = 0;
	const uint8_t *p = (const uint8_t *)s;
	size_t len = sizeof(*s) - 1;  /* exclude checksum byte */
	for (size_t i = 0; i < len; i++) {
		sum += p[i];
	}
	return sum;
}

static uint8_t compute_checksum_v12(const struct nvs_settings_v12 *s)
{
	uint8_t sum = 0;
	const uint8_t *p = (const uint8_t *)s;
	size_t len = sizeof(*s) - 1;

	for (size_t i = 0; i < len; i++) {
		sum += p[i];
	}
	return sum;
}

/* ─── Pack cfg → nvs_settings ─────────────────────────────────────────────── */
static void populate_nvs(struct nvs_settings *s)
{
	s->magic   = SETTINGS_MAGIC;
	s->version = SETTINGS_VERSION;
	s->front_obstacle_dist = (int16_t)cfg.front_obstacle_dist;
	s->side_open_dist      = (int16_t)cfg.side_open_dist;
	s->all_close_dist      = (int16_t)cfg.all_close_dist;
	s->close_front_dist    = (int16_t)cfg.close_front_dist;
	s->pid_kp       = cfg.pid_kp;
	s->pid_ki       = cfg.pid_ki;
	s->pid_kd       = cfg.pid_kd;
	s->min_speed    = (int16_t)cfg.min_speed;
	s->max_speed    = (int16_t)cfg.max_speed;
	s->min_bspeed   = (int16_t)cfg.min_bspeed;
	s->min_point    = (uint8_t)cfg.min_point;
	s->max_point    = (uint8_t)cfg.max_point;
	s->neutral_point = (uint8_t)cfg.neutral_point;
	s->encoder_holes = (int16_t)cfg.encoder_holes;
	s->wheel_diam_m  = cfg.wheel_diam_m;
	s->loop_ms       = (int16_t)cfg.loop_ms;
	s->spd_clear     = cfg.spd_clear;
	s->spd_blocked   = cfg.spd_blocked;
	s->spd_slew      = cfg.spd_slew;
	s->kick_pct      = cfg.kick_pct;
	s->kick_ms       = (int16_t)cfg.kick_ms;
	s->corner_kick_us = (int16_t)cfg.corner_kick_us;
	s->coe_clear     = cfg.coe_clear;
	s->coe_blocked   = cfg.coe_blocked;
	s->wrong_dir_deg = cfg.wrong_dir_deg;
	s->race_cw       = cfg.race_cw ? 1 : 0;
	s->stuck_thresh  = (int16_t)cfg.stuck_thresh;
	s->stall_thresh  = (int16_t)cfg.stall_thresh;
	s->reverse_brake_cmd = (int16_t)cfg.reverse_brake_cmd;
	s->reverse_drive_cmd = (int16_t)cfg.reverse_drive_cmd;
	s->reverse_brake_ms = (int16_t)cfg.reverse_brake_ms;
	s->reverse_drive_ms = (int16_t)cfg.reverse_drive_ms;
	s->long_reverse_brake_ms = (int16_t)cfg.long_reverse_brake_ms;
	s->long_reverse_drive_ms = (int16_t)cfg.long_reverse_drive_ms;
	s->long_forward_speed_cap = cfg.long_forward_speed_cap;
	s->long_forward_ms = (int16_t)cfg.long_forward_ms;
	s->wrong_detect_mode = cfg.wrong_detect_mode;
	s->wrong_maneuver_mode = cfg.wrong_maneuver_mode;
	s->wrong_sensor_thresh = cfg.wrong_sensor_thresh;
	s->burst_stop_ms = (int16_t)cfg.burst_stop_ms;
	s->burst_pre_steer_ms = (int16_t)cfg.burst_pre_steer_ms;
	s->burst_forward_speed = cfg.burst_forward_speed;
	s->burst_forward_ms = (int16_t)cfg.burst_forward_ms;
	s->imu_rotate    = cfg.imu_rotate ? 1 : 0;
	s->servo_reverse = cfg.servo_reverse ? 1 : 0;
	s->calibrated    = cfg.calibrated ? 1 : 0;
	s->bat_enabled   = cfg.bat_enabled ? 1 : 0;
	s->bat_multiplier = cfg.bat_multiplier;
	s->bat_low       = cfg.bat_low;
	s->tach_glitch_filter_us = (int16_t)cfg.tach_glitch_filter_us;
	s->checksum      = compute_checksum(s);
}

/* ─── Unpack nvs_settings → cfg ───────────────────────────────────────────── */
static void apply_nvs(const struct nvs_settings *s)
{
	cfg.front_obstacle_dist = s->front_obstacle_dist;
	cfg.side_open_dist      = s->side_open_dist;
	cfg.all_close_dist      = s->all_close_dist;
	cfg.close_front_dist    = s->close_front_dist;
	cfg.pid_kp       = s->pid_kp;
	cfg.pid_ki       = s->pid_ki;
	cfg.pid_kd       = s->pid_kd;
	cfg.min_speed    = s->min_speed;
	cfg.max_speed    = s->max_speed;
	cfg.min_bspeed   = s->min_bspeed;
	cfg.min_point    = s->min_point;
	cfg.max_point    = s->max_point;
	cfg.neutral_point = s->neutral_point;
	cfg.encoder_holes = s->encoder_holes;
	cfg.wheel_diam_m  = s->wheel_diam_m;
	cfg.loop_ms       = s->loop_ms;
	cfg.spd_clear     = s->spd_clear;
	cfg.spd_blocked   = s->spd_blocked;
	cfg.spd_slew      = s->spd_slew;
	cfg.kick_pct      = s->kick_pct;
	cfg.kick_ms       = s->kick_ms;
	cfg.corner_kick_us = s->corner_kick_us;
	cfg.coe_clear     = s->coe_clear;
	cfg.coe_blocked   = s->coe_blocked;
	cfg.wrong_dir_deg = s->wrong_dir_deg;
	cfg.race_cw       = s->race_cw != 0;
	cfg.stuck_thresh  = s->stuck_thresh;
	cfg.stall_thresh  = s->stall_thresh;
	cfg.reverse_brake_cmd = s->reverse_brake_cmd;
	cfg.reverse_drive_cmd = s->reverse_drive_cmd;
	cfg.reverse_brake_ms = s->reverse_brake_ms;
	cfg.reverse_drive_ms = s->reverse_drive_ms;
	cfg.long_reverse_brake_ms = s->long_reverse_brake_ms;
	cfg.long_reverse_drive_ms = s->long_reverse_drive_ms;
	cfg.long_forward_speed_cap = s->long_forward_speed_cap;
	cfg.long_forward_ms = s->long_forward_ms;
	cfg.wrong_detect_mode = s->wrong_detect_mode;
	cfg.wrong_maneuver_mode = s->wrong_maneuver_mode;
	cfg.wrong_sensor_thresh = s->wrong_sensor_thresh;
	cfg.burst_stop_ms = s->burst_stop_ms;
	cfg.burst_pre_steer_ms = s->burst_pre_steer_ms;
	cfg.burst_forward_speed = s->burst_forward_speed;
	cfg.burst_forward_ms = s->burst_forward_ms;
	cfg.imu_rotate    = s->imu_rotate != 0;
	cfg.servo_reverse = s->servo_reverse != 0;
	cfg.calibrated    = s->calibrated != 0;
	cfg.bat_enabled   = s->bat_enabled != 0;
	cfg.bat_multiplier = s->bat_multiplier;
	cfg.bat_low       = s->bat_low;
	cfg.tach_glitch_filter_us = s->tach_glitch_filter_us;
	sanitize_cfg();
}

static void apply_nvs_v12(const struct nvs_settings_v12 *s)
{
	cfg.front_obstacle_dist = s->front_obstacle_dist;
	cfg.side_open_dist      = s->side_open_dist;
	cfg.all_close_dist      = s->all_close_dist;
	cfg.close_front_dist    = s->close_front_dist;
	cfg.pid_kp       = s->pid_kp;
	cfg.pid_ki       = s->pid_ki;
	cfg.pid_kd       = s->pid_kd;
	cfg.min_speed    = s->min_speed;
	cfg.max_speed    = s->max_speed;
	cfg.min_bspeed   = s->min_bspeed;
	cfg.min_point    = s->min_point;
	cfg.max_point    = s->max_point;
	cfg.neutral_point = s->neutral_point;
	cfg.encoder_holes = s->encoder_holes;
	cfg.wheel_diam_m  = s->wheel_diam_m;
	cfg.loop_ms       = s->loop_ms;
	cfg.spd_clear     = s->spd_clear;
	cfg.spd_blocked   = s->spd_blocked;
	cfg.spd_slew      = s->spd_slew;
	cfg.kick_pct      = s->kick_pct;
	cfg.kick_ms       = s->kick_ms;
	cfg.corner_kick_us = s->corner_kick_us;
	cfg.coe_clear     = s->coe_clear;
	cfg.coe_blocked   = s->coe_blocked;
	cfg.wrong_dir_deg = s->wrong_dir_deg;
	cfg.race_cw       = s->race_cw != 0;
	cfg.stuck_thresh  = s->stuck_thresh;
	cfg.stall_thresh  = s->stall_thresh;
	cfg.reverse_brake_cmd = s->reverse_brake_cmd;
	cfg.reverse_drive_cmd = s->reverse_drive_cmd;
	cfg.reverse_brake_ms = s->reverse_brake_ms;
	cfg.reverse_drive_ms = s->reverse_drive_ms;
	cfg.long_reverse_brake_ms = s->long_reverse_brake_ms;
	cfg.long_reverse_drive_ms = s->long_reverse_drive_ms;
	cfg.long_forward_speed_cap = s->long_forward_speed_cap;
	cfg.long_forward_ms = s->long_forward_ms;
	cfg.imu_rotate    = s->imu_rotate != 0;
	cfg.servo_reverse = s->servo_reverse != 0;
	cfg.calibrated    = s->calibrated != 0;
	cfg.bat_enabled   = s->bat_enabled != 0;
	cfg.bat_multiplier = s->bat_multiplier;
	cfg.bat_low       = s->bat_low;
	cfg.tach_glitch_filter_us = s->tach_glitch_filter_us;
	cfg.wrong_detect_mode = WRONG_DETECT_IMU;
	cfg.wrong_maneuver_mode = WRONG_MANEUVER_LONG;
	cfg.wrong_sensor_thresh = -20.0f;
	cfg.burst_stop_ms = 100;
	cfg.burst_pre_steer_ms = 20;
	cfg.burst_forward_speed = 2.5f;
	cfg.burst_forward_ms = 900;
	sanitize_cfg();
}

static void apply_nvs_v10(const struct nvs_settings_v10 *s)
{
	cfg.front_obstacle_dist = s->front_obstacle_dist;
	cfg.side_open_dist      = s->side_open_dist;
	cfg.all_close_dist      = s->all_close_dist;
	cfg.close_front_dist    = s->close_front_dist;
	cfg.pid_kp       = s->pid_kp;
	cfg.pid_ki       = s->pid_ki;
	cfg.pid_kd       = s->pid_kd;
	cfg.min_speed    = s->min_speed;
	cfg.max_speed    = s->max_speed;
	cfg.min_bspeed   = s->min_bspeed;
	cfg.min_point    = s->min_point;
	cfg.max_point    = s->max_point;
	cfg.neutral_point = s->neutral_point;
	cfg.encoder_holes = s->encoder_holes;
	cfg.wheel_diam_m  = s->wheel_diam_m;
	cfg.loop_ms       = s->loop_ms;
	cfg.spd_clear     = s->spd_clear;
	cfg.spd_blocked   = s->spd_blocked;
	cfg.spd_slew      = s->spd_slew;
	cfg.kick_pct      = s->kick_pct;
	cfg.kick_ms       = s->kick_ms;
	cfg.coe_clear     = s->coe_clear;
	cfg.coe_blocked   = s->coe_blocked;
	cfg.wrong_dir_deg = s->wrong_dir_deg;
	cfg.race_cw       = s->race_cw != 0;
	cfg.stuck_thresh  = s->stuck_thresh;
	cfg.stall_thresh  = s->stall_thresh;
	cfg.imu_rotate    = s->imu_rotate != 0;
	cfg.servo_reverse = s->servo_reverse != 0;
	cfg.calibrated    = s->calibrated != 0;
	cfg.bat_enabled   = s->bat_enabled != 0;
	cfg.bat_multiplier = s->bat_multiplier;
	cfg.bat_low       = s->bat_low;
	cfg.tach_glitch_filter_us = s->tach_glitch_filter_us;
	sanitize_cfg();
}

static void apply_nvs_v11(const struct nvs_settings_v11 *s)
{
	cfg.front_obstacle_dist = s->front_obstacle_dist;
	cfg.side_open_dist      = s->side_open_dist;
	cfg.all_close_dist      = s->all_close_dist;
	cfg.close_front_dist    = s->close_front_dist;
	cfg.pid_kp       = s->pid_kp;
	cfg.pid_ki       = s->pid_ki;
	cfg.pid_kd       = s->pid_kd;
	cfg.min_speed    = s->min_speed;
	cfg.max_speed    = s->max_speed;
	cfg.min_bspeed   = s->min_bspeed;
	cfg.min_point    = s->min_point;
	cfg.max_point    = s->max_point;
	cfg.neutral_point = s->neutral_point;
	cfg.encoder_holes = s->encoder_holes;
	cfg.wheel_diam_m  = s->wheel_diam_m;
	cfg.loop_ms       = s->loop_ms;
	cfg.spd_clear     = s->spd_clear;
	cfg.spd_blocked   = s->spd_blocked;
	cfg.spd_slew      = s->spd_slew;
	cfg.kick_pct      = s->kick_pct;
	cfg.kick_ms       = s->kick_ms;
	cfg.corner_kick_us = s->corner_kick_us;
	cfg.coe_clear     = s->coe_clear;
	cfg.coe_blocked   = s->coe_blocked;
	cfg.wrong_dir_deg = s->wrong_dir_deg;
	cfg.race_cw       = s->race_cw != 0;
	cfg.stuck_thresh  = s->stuck_thresh;
	cfg.stall_thresh  = s->stall_thresh;
	cfg.reverse_brake_cmd = s->reverse_brake_cmd;
	cfg.reverse_drive_cmd = s->reverse_drive_cmd;
	cfg.reverse_brake_ms = s->reverse_brake_ms;
	cfg.reverse_drive_ms = s->reverse_drive_ms;
	cfg.long_reverse_brake_ms = s->long_reverse_brake_ms;
	cfg.long_reverse_drive_ms = s->long_reverse_drive_ms;
	cfg.imu_rotate    = s->imu_rotate != 0;
	cfg.servo_reverse = s->servo_reverse != 0;
	cfg.calibrated    = s->calibrated != 0;
	cfg.bat_enabled   = s->bat_enabled != 0;
	cfg.bat_multiplier = s->bat_multiplier;
	cfg.bat_low       = s->bat_low;
	cfg.tach_glitch_filter_us = s->tach_glitch_filter_us;
	sanitize_cfg();
}

/* ─── Public API ──────────────────────────────────────────────────────────── */

void settings_init(void)
{
	k_mutex_lock(&cfg_mutex, K_FOREVER);
	settings_defaults(&cfg);
	sanitize_cfg();
	taho_set_glitch_filter_us((uint32_t)cfg.tach_glitch_filter_us);
	k_mutex_unlock(&cfg_mutex);

	const struct flash_area *fa;
	int rc = flash_area_open(NVS_PARTITION_ID, &fa);
	if (rc) {
		LOG_ERR("Flash area open failed: %d", rc);
		return;
	}

	nvs.flash_device = fa->fa_dev;
	nvs.offset = fa->fa_off;
	nvs.sector_size = 4096;
	nvs.sector_count = fa->fa_size / nvs.sector_size;
	flash_area_close(fa);

	rc = nvs_mount(&nvs);
	if (rc) {
		LOG_ERR("NVS mount failed: %d", rc);
		return;
	}

	nvs_ready = true;
	LOG_INF("NVS ready (%u sectors)", nvs.sector_count);
}

bool settings_load(void)
{
	if (!nvs_ready) {
		return false;
	}

	uint8_t buf[sizeof(struct nvs_settings)];
	ssize_t len = nvs_read(&nvs, NVS_KEY_SETTINGS, buf, sizeof(buf));
	if (len != sizeof(struct nvs_settings) &&
	    len != sizeof(struct nvs_settings_v12) &&
	    len != sizeof(struct nvs_settings_v11) &&
	    len != sizeof(struct nvs_settings_v10)) {
		LOG_INF("No saved settings (len=%zd)", len);
		return false;
	}

	const struct nvs_settings *s = (const struct nvs_settings *)buf;
	if (s->magic != SETTINGS_MAGIC) {
		LOG_WRN("Settings magic/version mismatch");
		return false;
	}

	k_mutex_lock(&cfg_mutex, K_FOREVER);
	bool ticks_schema = s->version < SETTINGS_VERSION;

	if (len == sizeof(struct nvs_settings) &&
	    (s->version == SETTINGS_VERSION || s->version == SETTINGS_VERSION_V14 ||
	     s->version == SETTINGS_VERSION_V13)) {
		if (compute_checksum(s) != s->checksum) {
			k_mutex_unlock(&cfg_mutex);
			LOG_WRN("Settings checksum mismatch");
			return false;
		}
		apply_nvs(s);
	} else if (len == sizeof(struct nvs_settings_v12) &&
		   s->version == SETTINGS_VERSION_V12) {
		const struct nvs_settings_v12 *s12 = (const struct nvs_settings_v12 *)buf;
		if (compute_checksum_v12(s12) != s12->checksum) {
			k_mutex_unlock(&cfg_mutex);
			LOG_WRN("Settings v12 checksum mismatch");
			return false;
		}
		apply_nvs_v12(s12);
	} else if (len == sizeof(struct nvs_settings_v11) &&
		   s->version == SETTINGS_VERSION_V11) {
		const struct nvs_settings_v11 *s11 = (const struct nvs_settings_v11 *)buf;
		if (compute_checksum_v11(s11) != s11->checksum) {
			k_mutex_unlock(&cfg_mutex);
			LOG_WRN("Settings v11 checksum mismatch");
			return false;
		}
		apply_nvs_v11(s11);
	} else if (len == sizeof(struct nvs_settings_v10) &&
		   s->version == SETTINGS_VERSION_V10) {
		const struct nvs_settings_v10 *s10 = (const struct nvs_settings_v10 *)buf;
		if (compute_checksum_v10(s10) != s10->checksum) {
			k_mutex_unlock(&cfg_mutex);
			LOG_WRN("Settings v10 checksum mismatch");
			return false;
		}
		apply_nvs_v10(s10);
	} else {
		k_mutex_unlock(&cfg_mutex);
		LOG_WRN("Settings version mismatch");
		return false;
	}
	if (ticks_schema) {
		migrate_thresholds_ticks_to_ms();
		LOG_INF("Settings migrated: STK/STL ticks -> ms");
	}
	enforce_min_thresholds();
	taho_set_glitch_filter_us((uint32_t)cfg.tach_glitch_filter_us);
	k_mutex_unlock(&cfg_mutex);
	LOG_INF("Settings loaded from NVS");
	return true;
}

bool settings_save(void)
{
	if (!nvs_ready) {
		return false;
	}

	struct nvs_settings s;
	k_mutex_lock(&cfg_mutex, K_FOREVER);
	populate_nvs(&s);
	k_mutex_unlock(&cfg_mutex);

	ssize_t len = nvs_write(&nvs, NVS_KEY_SETTINGS, &s, sizeof(s));
	if (len < 0) {
		LOG_ERR("NVS write failed: %zd", len);
		return false;
	}

	LOG_INF("Settings saved to NVS (%zd bytes)", len);
	return true;
}

void settings_reset(void)
{
	k_mutex_lock(&cfg_mutex, K_FOREVER);
	settings_defaults(&cfg);
	sanitize_cfg();
	taho_set_glitch_filter_us((uint32_t)cfg.tach_glitch_filter_us);
	k_mutex_unlock(&cfg_mutex);
	LOG_INF("Settings reset to defaults");
}

/* Lock order: cfg -> tachometer atomic filter. Readers get whole copies. */
bool settings_apply(const char *args)
{
	k_mutex_lock(&cfg_mutex, K_FOREVER);
	struct car_settings candidate = cfg;
	bool ok = settings_parse(&candidate, args);
	if (ok) {
		cfg = candidate;
		taho_set_glitch_filter_us((uint32_t)cfg.tach_glitch_filter_us);
	}
	k_mutex_unlock(&cfg_mutex);
	return ok;
}

bool settings_edit(size_t offset, double value)
{
	k_mutex_lock(&cfg_mutex, K_FOREVER);
	struct car_settings candidate = cfg;
	bool ok = settings_candidate_edit(&candidate, offset, value);
	if (ok) {
		cfg = candidate;
		taho_set_glitch_filter_us((uint32_t)cfg.tach_glitch_filter_us);
	}
	k_mutex_unlock(&cfg_mutex);
	return ok;
}

void settings_get_copy(struct car_settings *out)
{
	if (!out) {
		return;
	}
	k_mutex_lock(&cfg_mutex, K_FOREVER);
	*out = cfg;
	k_mutex_unlock(&cfg_mutex);
}
