/* Characterization test: the settings tables expanded from
 * shared/settings_params.def must reproduce the hand-written tables they
 * replaced (tests/settings_golden.h) — same keys, storage, types, ranges and
 * factory defaults. */
#include <fake_zephyr.h>
#include <stdio.h>
#include "../src/settings_validation.c"
#include "../src/settings_menu.c"

static int failures;
#define CHECK(name, cond, ...)                                                   \
	do {                                                                         \
		if (!(cond)) {                                                       \
			failures++;                                                  \
			printf("FAIL %s: ", name);                                   \
			printf(__VA_ARGS__);                                         \
			printf("\n");                                                \
		}                                                                    \
	} while (0)

#include "settings_golden.h"

#define COUNT(a) (sizeof(a) / sizeof((a)[0]))

static const struct setting_field *find_field(const char *key)
{
	for (size_t i = 0; i < COUNT(fields); i++)
		if (!strcmp(fields[i].key, key))
			return &fields[i];
	return NULL;
}

static void field_table_matches_golden(void)
{
	CHECK("field count", COUNT(fields) == COUNT(golden_fields), "%zu != %zu",
	      COUNT(fields), COUNT(golden_fields));
	for (size_t i = 0; i < COUNT(golden_fields); i++) {
		const struct golden_field *g = &golden_fields[i];
		const struct setting_field *f = find_field(g->key);
		CHECK(g->key, f != NULL, "missing");
		if (!f)
			continue;
		CHECK(g->key, f->offset == g->offset, "offset %zu != %zu", f->offset, g->offset);
		CHECK(g->key, (int)f->type == g->type, "type %d != %d", f->type, g->type);
		CHECK(g->key, (float)f->low == (float)g->low, "low %.9g != %.9g", f->low, g->low);
		CHECK(g->key, (float)f->high == (float)g->high, "high %.9g != %.9g", f->high,
		      g->high);
	}
}

static void defaults_match_golden(void)
{
	struct car_settings c;
	settings_defaults(&c);
	CHECK("defaults valid", settings_validate(&c), "settings_validate failed");
	for (size_t i = 0; i < COUNT(golden_fields); i++) {
		const struct golden_field *g = &golden_fields[i];
		const struct setting_field *f = find_field(g->key);
		if (!f)
			continue;
		double v = field_value(&c, f);
		CHECK(g->key, (float)v == (float)g->def, "default %.9g != %.9g", v, g->def);
	}
}

/* settings_format_cfg() lists every key once, in table order, and its output
 * parses back into the identical struct ($GET -> $SET round trip). */
static void cfg_lists_every_key_and_round_trips(void)
{
	struct car_settings c;
	settings_defaults(&c);
	c.pid_kd = 0.125f;
	c.wheel_diam_m = 0.0635f;
	c.wrong_sensor_thresh = -12.25f;
	c.bat_low = 6.85f;
	c.race_cw = false;
	c.wrong_maneuver_mode = 1;
	char out[512];
	int n = settings_format_cfg(&c, out, sizeof(out));
	CHECK("cfg length", n > 0 && (size_t)n == strlen(out), "n=%d len=%zu", n, strlen(out));
	const char *p = out;
	for (size_t i = 0; i < COUNT(fields); i++) {
		size_t kl = strlen(fields[i].key);
		CHECK(fields[i].key, !strncmp(p, fields[i].key, kl) && p[kl] == '=',
		      "expected at '%.20s'", p);
		p = strchr(p, ',');
		if (!p)
			break;
		p++;
	}
	CHECK("cfg ends after last key", p == NULL, "trailing '%s'", p ? p : "");
	struct car_settings back;
	settings_defaults(&back);
	back.loop_ms = 999;
	CHECK("cfg parses", settings_parse(&back, out), "'%s'", out);
	CHECK("cfg round trip", !memcmp(&back, &c, sizeof(c)), "'%s'", out);
	CHECK("cfg spot values", strstr(out, ",KD=0.125,") && strstr(out, ",RCW=0,") &&
				  strstr(out, ",WMT=1,") && strstr(out, ",WDM=0.0635,"),
	      "'%s'", out);

	char small[64];
	CHECK("cfg truncation reported", settings_format_cfg(&c, small, sizeof(small)) < 0,
	      "expected <0");
	CHECK("cfg truncated output terminated", strlen(small) < sizeof(small), "unterminated");
}

/* The OLED menu table keeps the hand-written order, labels, steps, display
 * ranges (wire range * scale) and group layout. */
static void menu_table_matches_golden(void)
{
	CHECK("param count", PARAM_COUNT == COUNT(golden_params), "%d != %zu", PARAM_COUNT,
	      COUNT(golden_params));
	for (size_t i = 0; i < COUNT(golden_params) && i < PARAM_COUNT; i++) {
		const struct golden_param *g = &golden_params[i];
		const struct param_desc *p = &params[i];
		CHECK(g->key, !strcmp(p->key, g->key), "slot %zu holds %s", i, p->key);
		CHECK(g->key, !strcmp(p->label, g->label), "label '%s' != '%s'", p->label, g->label);
		CHECK(g->key, (int)p->type == g->type, "type %d != %d", p->type, g->type);
		CHECK(g->key, p->step == g->step && p->step_fast == g->step_fast,
		      "step %g/%g != %g/%g", (double)p->step, (double)p->step_fast,
		      (double)g->step, (double)g->step_fast);
		CHECK(g->key, p->lo == g->lo && p->hi == g->hi, "range %g..%g != %g..%g",
		      (double)p->lo, (double)p->hi, (double)g->lo, (double)g->hi);
		CHECK(g->key, p->offset == g->offset, "offset %zu != %zu", p->offset, g->offset);
		CHECK(g->key, p->scale == g->scale, "scale %g != %g", (double)p->scale,
		      (double)g->scale);
		CHECK(g->key, strlen(p->label) <= 10, "label '%s' too wide", p->label);
	}
	CHECK("group count", GROUP_COUNT == COUNT(golden_groups), "%d != %zu", GROUP_COUNT,
	      COUNT(golden_groups));
	for (size_t i = 0; i < COUNT(golden_groups) && i < GROUP_COUNT; i++) {
		const struct golden_group *g = &golden_groups[i];
		CHECK(g->name, !strcmp(groups[i].name, g->name), "name '%s'", groups[i].name);
		CHECK(g->name, groups[i].start == g->start && groups[i].count == g->count,
		      "start/count %d/%d != %d/%d", groups[i].start, groups[i].count, g->start,
		      g->count);
	}
}

int main(void)
{
	field_table_matches_golden();
	defaults_match_golden();
	cfg_lists_every_key_and_round_trips();
	menu_table_matches_golden();
	if (failures) {
		printf("test_settings_table: %d failure(s)\n", failures);
		return 1;
	}
	printf("PASS test_settings_table (%zu fields)\n", COUNT(golden_fields));
	return 0;
}
