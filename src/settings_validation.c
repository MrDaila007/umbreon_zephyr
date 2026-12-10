/* Shared command/menu validation; no live configuration or hardware ownership. */
#include "settings.h"
#include <errno.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

void settings_defaults(struct car_settings *out)
{
	memset(out, 0, sizeof(*out));
	out->front_obstacle_dist = DEFAULT_FOD;
	out->side_open_dist = DEFAULT_SOD;
	out->all_close_dist = DEFAULT_ACD;
	out->close_front_dist = DEFAULT_CFD;
	/* PID from $TEST:pidtune logs (2026-03-26): runs 2–3 where best=1 had real τ;
	 * PI rows averaged (66.21/264.86 and 66.64/222.13); KD from run-3 IMC (4.16).
	 * Skipped run-1 best=2 (τ floor 0.05 s → unrealistic KI). Re-tune after hardware change. */
	out->pid_kp = 66.4f;
	out->pid_ki = 243.5f;
	out->pid_kd = 4.16f;
	out->min_speed = 1540;
	out->max_speed = 1600;
	out->min_bspeed = 1460;
	out->min_point = 60;
	out->max_point = 120;
	out->neutral_point = 90;
	out->encoder_holes = 2;
	out->wheel_diam_m = 0.060f;
	out->loop_ms = 40;
	/* Cruise targets (m/s): safe bench/track defaults, not race pace */
	out->spd_clear = 0.48f;
	out->spd_blocked = 0.32f;
	out->spd_slew = 0.85f;
	out->kick_pct = 18.0f;
	out->kick_ms = 300;
	out->corner_kick_us = 30;
	out->coe_clear = 0.28f;
	out->coe_blocked = 0.65f;
	out->wrong_dir_deg = 120.0f;
	out->race_cw = true;
	out->stuck_thresh = 8;
	out->stall_thresh = 50;
	out->reverse_brake_cmd = -250;
	out->reverse_drive_cmd = -380;
	out->reverse_brake_ms = 650;
	out->reverse_drive_ms = 2600;
	out->long_reverse_brake_ms = 1100;
	out->long_reverse_drive_ms = 2400;
	out->long_forward_speed_cap = 0.18f;
	out->long_forward_ms = 550;
	out->wrong_detect_mode = WRONG_DETECT_IMU;
	out->wrong_maneuver_mode = WRONG_MANEUVER_LONG;
	out->wrong_sensor_thresh = -20.0f;
	out->burst_stop_ms = 100;
	out->burst_pre_steer_ms = 20;
	out->burst_forward_speed = 2.5f;
	out->burst_forward_ms = 900;
	out->imu_rotate = true;
	out->servo_reverse = false;
	out->calibrated = false;
	out->bat_enabled = false;
	out->bat_multiplier = 4.85f;
	out->bat_low = 6.0f;
	out->tach_glitch_filter_us = 500;
}

enum field_type { FIELD_INT, FIELD_FLOAT, FIELD_BOOL, FIELD_UINT8_T };
struct setting_field {
	const char *key;
	size_t offset;
	enum field_type type;
	double low, high;
};
static const struct setting_field fields[] = {
    {"FOD", offsetof(struct car_settings, front_obstacle_dist), FIELD_INT, 10, MAX_SENSOR_RANGE},
    {"SOD", offsetof(struct car_settings, side_open_dist), FIELD_INT, 10, MAX_SENSOR_RANGE},
    {"ACD", offsetof(struct car_settings, all_close_dist), FIELD_INT, 10, MAX_SENSOR_RANGE},
    {"CFD", offsetof(struct car_settings, close_front_dist), FIELD_INT, 10, MAX_SENSOR_RANGE},
    {"KP", offsetof(struct car_settings, pid_kp), FIELD_FLOAT, 0.0f, 5000.0f},
    {"KI", offsetof(struct car_settings, pid_ki), FIELD_FLOAT, 0.0f, 10000.0f},
    {"KD", offsetof(struct car_settings, pid_kd), FIELD_FLOAT, 0.0f, 2000.0f},
    {"MSP", offsetof(struct car_settings, min_speed), FIELD_INT, 1500, 2000},
    {"XSP", offsetof(struct car_settings, max_speed), FIELD_INT, 1500, 2000},
    {"BSP", offsetof(struct car_settings, min_bspeed), FIELD_INT, 1000, 1500},
    {"MNP", offsetof(struct car_settings, min_point), FIELD_INT, 0, 180},
    {"XNP", offsetof(struct car_settings, max_point), FIELD_INT, 0, 180},
    {"NTP", offsetof(struct car_settings, neutral_point), FIELD_INT, 0, 180},
    {"ENH", offsetof(struct car_settings, encoder_holes), FIELD_INT, 1, 2000},
    {"WDM", offsetof(struct car_settings, wheel_diam_m), FIELD_FLOAT, 0.01f, 1.0f},
    {"LMS", offsetof(struct car_settings, loop_ms), FIELD_INT, 10, 1000},
    {"SPD1", offsetof(struct car_settings, spd_clear), FIELD_FLOAT, 0.0f, 5.0f},
    {"SPD2", offsetof(struct car_settings, spd_blocked), FIELD_FLOAT, 0.0f, 5.0f},
    {"SLW", offsetof(struct car_settings, spd_slew), FIELD_FLOAT, 0.0f, 20.0f},
    {"KOP", offsetof(struct car_settings, kick_pct), FIELD_FLOAT, 0.0f, 80.0f},
    {"KOM", offsetof(struct car_settings, kick_ms), FIELD_INT, 0, 5000},
    {"CKU", offsetof(struct car_settings, corner_kick_us), FIELD_INT, 0, 120},
    {"COE1", offsetof(struct car_settings, coe_clear), FIELD_FLOAT, 0.0f, 5.0f},
    {"COE2", offsetof(struct car_settings, coe_blocked), FIELD_FLOAT, 0.0f, 5.0f},
    {"WDD", offsetof(struct car_settings, wrong_dir_deg), FIELD_FLOAT, 1.0f, 360.0f},
    {"RCW", offsetof(struct car_settings, race_cw), FIELD_BOOL, 0, 1},
    {"WDT", offsetof(struct car_settings, wrong_detect_mode), FIELD_UINT8_T, 0, 1},
    {"WMT", offsetof(struct car_settings, wrong_maneuver_mode), FIELD_UINT8_T, 0, 1},
    {"WST", offsetof(struct car_settings, wrong_sensor_thresh), FIELD_FLOAT, -10000.0f, 10000.0f},
    {"STK", offsetof(struct car_settings, stuck_thresh), FIELD_INT, 0, 1000},
    {"STL", offsetof(struct car_settings, stall_thresh), FIELD_INT, 0, 1000},
    {"RBC", offsetof(struct car_settings, reverse_brake_cmd), FIELD_INT, -1000, 0},
    {"RDC", offsetof(struct car_settings, reverse_drive_cmd), FIELD_INT, -1000, 0},
    {"RBM", offsetof(struct car_settings, reverse_brake_ms), FIELD_INT, 0, 5000},
    {"RDM", offsetof(struct car_settings, reverse_drive_ms), FIELD_INT, 0, 5000},
    {"LBM", offsetof(struct car_settings, long_reverse_brake_ms), FIELD_INT, 0, 5000},
    {"LDM", offsetof(struct car_settings, long_reverse_drive_ms), FIELD_INT, 0, 5000},
    {"LFS", offsetof(struct car_settings, long_forward_speed_cap), FIELD_FLOAT, 0.0f, 2.0f},
    {"LFM", offsetof(struct car_settings, long_forward_ms), FIELD_INT, 0, 5000},
    {"BSM", offsetof(struct car_settings, burst_stop_ms), FIELD_INT, 0, 5000},
    {"BPS", offsetof(struct car_settings, burst_pre_steer_ms), FIELD_INT, 0, 5000},
    {"BFS", offsetof(struct car_settings, burst_forward_speed), FIELD_FLOAT, 0.0f, 5.0f},
    {"BFM", offsetof(struct car_settings, burst_forward_ms), FIELD_INT, 0, 5000},
    {"IMR", offsetof(struct car_settings, imu_rotate), FIELD_BOOL, 0, 1},
    {"SVR", offsetof(struct car_settings, servo_reverse), FIELD_BOOL, 0, 1},
    {"CAL", offsetof(struct car_settings, calibrated), FIELD_BOOL, 0, 1},
    {"BEN", offsetof(struct car_settings, bat_enabled), FIELD_BOOL, 0, 1},
    {"BML", offsetof(struct car_settings, bat_multiplier), FIELD_FLOAT, 0.1f, 20.0f},
    {"BLV", offsetof(struct car_settings, bat_low), FIELD_FLOAT, 0.1f, 20.0f},
    {"TGF", offsetof(struct car_settings, tach_glitch_filter_us), FIELD_INT, 1, 500},
};

static double field_value(const struct car_settings *c, const struct setting_field *f)
{
	const char *p = (const char *)c + f->offset;
	switch (f->type) {
	case FIELD_INT:
		return *(const int *)p;
	case FIELD_FLOAT:
		return *(const float *)p;
	case FIELD_BOOL:
		return *(const bool *)p;
	case FIELD_UINT8_T:
		return *(const uint8_t *)p;
	}
	return NAN;
}

static bool assign_value(struct car_settings *c, const struct setting_field *f, double v)
{
	if (!isfinite(v) || v < f->low || v > f->high || (f->type != FIELD_FLOAT && trunc(v) != v))
		return false;
	char *p = (char *)c + f->offset;
	switch (f->type) {
	case FIELD_INT:
		*(int *)p = (int)v;
		break;
	case FIELD_FLOAT:
		*(float *)p = (float)v;
		break;
	case FIELD_BOOL:
		*(bool *)p = v != 0;
		break;
	case FIELD_UINT8_T:
		*(uint8_t *)p = (uint8_t)v;
		break;
	}
	return true;
}

bool settings_validate(const struct car_settings *c)
{
	if (!c)
		return false;
	for (size_t i = 0; i < sizeof(fields) / sizeof(fields[0]); i++) {
		double v = field_value(c, &fields[i]);
		if (!isfinite(v) || v < fields[i].low || v > fields[i].high)
			return false;
	}
	return c->min_speed <= c->max_speed && c->min_point <= c->neutral_point &&
	       c->neutral_point <= c->max_point;
}

bool settings_candidate_edit(struct car_settings *c, size_t offset, double value)
{
	if (!c) return false;
	for (size_t i = 0; i < sizeof(fields) / sizeof(fields[0]); i++) {
		if (fields[i].offset == offset) {
			struct car_settings candidate = *c;
			if (!assign_value(&candidate, &fields[i], value) ||
			    !settings_validate(&candidate))
				return false;
			*c = candidate;
			return true;
		}
	}
	return false;
}

bool settings_parse(struct car_settings *c, const char *args)
{
	if (!c || !args || !*args)
		return false;
	struct car_settings candidate = *c;
	const char *p = args;
	do {
		const char *eq = strchr(p, '=');
		if (!eq)
			return false;
		const struct setting_field *f = NULL;
		for (size_t i = 0; i < sizeof(fields) / sizeof(fields[0]); i++) {
			if ((size_t)(eq - p) == strlen(fields[i].key) &&
			    !memcmp(p, fields[i].key, eq - p)) {
				f = &fields[i];
				break;
			}
		}
		if (!f)
			return false;
		p = eq + 1;
		/* Reject leading whitespace and non-numeric spellings; consume the entire token. */
		if (!(*p == '+' || *p == '-' || *p == '.' || (*p >= '0' && *p <= '9')))
			return false;
		char *end;
		errno = 0;
		double v =
		    f->type == FIELD_FLOAT ? (double)strtof(p, &end) : (double)strtol(p, &end, 10);
		if (errno || end == p || (*end != ',' && *end != '\0') ||
		    !assign_value(&candidate, f, v))
			return false;
		p = end;
		if (*p == ',' && !*++p)
			return false;
	} while (*p);
	if (!settings_validate(&candidate))
		return false;
	*c = candidate;
	return true;
}
