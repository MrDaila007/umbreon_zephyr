#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* ─── Runtime-configurable parameters ─────────────────────────────────────── */
struct car_settings {
	/* Obstacle thresholds (cm×10) */
	int front_obstacle_dist;
	int side_open_dist;
	int all_close_dist;
	int close_front_dist;

	/* PID coefficients */
	float pid_kp;
	float pid_ki;
	float pid_kd;

	/* ESC limits (µs, 1000–2000, neutral 1500) */
	int min_speed;
	int max_speed;
	int min_bspeed;

	/* Steering limits (servo degrees) */
	int min_point;
	int max_point;
	int neutral_point;

	/* Tachometer */
	int encoder_holes;
	float wheel_diam_m;

	/* Control loop */
	int loop_ms;

	/* Speed/steer coefficients */
	float spd_clear;
	float spd_blocked;
	/* Max rate of change of PID speed setpoint (m/s²); 0 = instant step */
	float spd_slew;
	/* Start boost: extra ESC µs = kick_pct% of forward ESC span for kick_ms */
	float kick_pct;
	int   kick_ms;
	int   corner_kick_us;
	float coe_clear;
	float coe_blocked;

	/* Navigation / wrong-direction */
	float wrong_dir_deg;
	bool race_cw;
	/* 0=IMU yaw (WDD), 1=sensor diff×speed (WST) */
	uint8_t wrong_detect_mode;
	/* 0=long reverse+slow fwd (LBM/LDM/LFS), 1=short back+burst (Danila) */
	uint8_t wrong_maneuver_mode;
	float wrong_sensor_thresh;
	int burst_stop_ms;
	int burst_pre_steer_ms;
	float burst_forward_speed;
	int burst_forward_ms;
	int stuck_thresh;
	int stall_thresh;
	int reverse_brake_cmd;
	int reverse_drive_cmd;
	int reverse_brake_ms;
	int reverse_drive_ms;
	int long_reverse_brake_ms;
	int long_reverse_drive_ms;
	float long_forward_speed_cap;
	int long_forward_ms;

	/* IMU */
	bool imu_rotate;

	/* Servo */
	bool servo_reverse;

	/* Calibration */
	bool calibrated;

	/* Battery */
	bool bat_enabled;
	float bat_multiplier;
	float bat_low;

	/* Tachometer glitch reject threshold (µs) */
	int tach_glitch_filter_us;
};

/* Live configuration is private to settings.c. */

/* ─── Sensor constants ────────────────────────────────────────────────────── */
#define SENSOR_COUNT        6
#define IDX_HARD_RIGHT      0
#define IDX_FRONT_RIGHT     1
#define IDX_RIGHT           2
#define IDX_LEFT            3
#define IDX_FRONT_LEFT      4
#define IDX_HARD_LEFT       5
#define MAX_SENSOR_RANGE    2000  /* cm×10 (200 cm) */

/* Setting defaults and limits live in shared/settings_params.def. */

#define WRONG_DETECT_IMU      0
#define WRONG_DETECT_SENSOR   1
#define WRONG_MANEUVER_LONG   0
#define WRONG_MANEUVER_BURST  1

/* ─── ESC constants ───────────────────────────────────────────────────────── */
#define NEUTRAL_SPEED       1500  /* µs — never changes */

/* ─── API ─────────────────────────────────────────────────────────────────── */
void settings_init(void);
bool settings_load(void);
bool settings_save(void);
void settings_reset(void);

/* Thread-safe config access */
void settings_defaults(struct car_settings *out);
bool settings_validate(const struct car_settings *candidate);
bool settings_parse(struct car_settings *candidate, const char *args);
/* Writes "KEY=value,..." for every settable key (floats as %.6g so the text
 * parses back bit-identical). Returns the length, or -1 if cap is too small
 * (out is still NUL-terminated when cap > 0). */
int settings_format_cfg(const struct car_settings *c, char *out, size_t cap);
bool settings_candidate_edit(struct car_settings *candidate, size_t offset, double value);
bool settings_apply(const char *args);
bool settings_edit(size_t offset, double value);
void settings_get_copy(struct car_settings *out);
