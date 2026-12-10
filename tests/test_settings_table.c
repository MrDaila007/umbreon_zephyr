/* Characterization test: the settings tables expanded from
 * shared/settings_params.def must reproduce the hand-written tables they
 * replaced (tests/settings_golden.h) — same keys, storage, types, ranges and
 * factory defaults. */
#include <fake_zephyr.h>
#include <stdio.h>
#include "../src/settings_validation.c"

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

int main(void)
{
	field_table_matches_golden();
	defaults_match_golden();
	if (failures) {
		printf("test_settings_table: %d failure(s)\n", failures);
		return 1;
	}
	printf("PASS test_settings_table (%zu fields)\n", COUNT(golden_fields));
	return 0;
}
