/* Shared command/menu validation; no live configuration or hardware ownership. */
#include "settings.h"
#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* Field storage types used by shared/settings_params.def. */
enum field_type { FIELD_INT, FIELD_FLOAT, FIELD_BOOL, FIELD_UINT8_T };
#define SETTINGS_FIELD_TYPE_INT   FIELD_INT
#define SETTINGS_FIELD_TYPE_FLOAT FIELD_FLOAT
#define SETTINGS_FIELD_TYPE_BOOL  FIELD_BOOL
#define SETTINGS_FIELD_TYPE_U8    FIELD_UINT8_T

/* Range checks run in double; going through float keeps the limits identical
 * to the float literals used before the table was shared. */
#define SETTINGS_LIMIT(x) ((double)(float)(x))

void settings_defaults(struct car_settings *out)
{
	memset(out, 0, sizeof(*out));
#define SETTINGS_DEFAULT_INT(f, v)   out->f = (int)(v);
#define SETTINGS_DEFAULT_FLOAT(f, v) out->f = (float)(v);
#define SETTINGS_DEFAULT_BOOL(f, v)  out->f = (v) != 0;
#define SETTINGS_DEFAULT_U8(f, v)    out->f = (uint8_t)(v);
#define SETTINGS_PARAM(key, field, type, lo, hi, def, ...) SETTINGS_DEFAULT_##type(field, def)
#include "../shared/settings_params.def"
#undef SETTINGS_DEFAULT_INT
#undef SETTINGS_DEFAULT_FLOAT
#undef SETTINGS_DEFAULT_BOOL
#undef SETTINGS_DEFAULT_U8
}

struct setting_field {
	const char *key;
	size_t offset;
	enum field_type type;
	double low, high;
};
static const struct setting_field fields[] = {
#define SETTINGS_PARAM(key, field, type, lo, hi, ...)                                     \
	{#key, offsetof(struct car_settings, field), SETTINGS_FIELD_TYPE_##type,          \
	 SETTINGS_LIMIT(lo), SETTINGS_LIMIT(hi)},
#include "../shared/settings_params.def"
};

/* The sensor-distance limits in the shared table are numeric literals. */
_Static_assert(MAX_SENSOR_RANGE == 2000, "update FOD/SOD/ACD/CFD limits in settings_params.def");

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

int settings_format_cfg(const struct car_settings *c, char *out, size_t cap)
{
	if (!c || !out || !cap)
		return -1;
	size_t len = 0;
	out[0] = '\0';
	for (size_t i = 0; i < sizeof(fields) / sizeof(fields[0]); i++) {
		const struct setting_field *f = &fields[i];
		const char *sep = i ? "," : "";
		double v = field_value(c, f);
		int n = f->type == FIELD_FLOAT
				? snprintf(out + len, cap - len, "%s%s=%.6g", sep, f->key, v)
				: snprintf(out + len, cap - len, "%s%s=%d", sep, f->key, (int)v);
		if (n < 0 || (size_t)n >= cap - len) {
			out[len] = '\0';
			return -1;
		}
		len += (size_t)n;
	}
	return (int)len;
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
	/* UMB-64: STK/STL are ms; a nonzero value below the control period would
	 * be a leftover tick count (e.g. STK=25), reject it. 0 keeps its meaning. */
	if ((c->stuck_thresh != 0 && c->stuck_thresh < c->loop_ms) ||
	    (c->stall_thresh != 0 && c->stall_thresh < c->loop_ms))
		return false;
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
