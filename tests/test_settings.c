#include <fake_zephyr.h>
#include "../src/settings.c"
#include "../src/settings_validation.c"
#define CHECK(c) assert(c)
#include "settings_cases.h"
static uint32_t filter;
static int publications, writes;
static unsigned char stored[512];
static size_t stored_len;
void taho_set_glitch_filter_us(uint32_t v)
{
	filter = v;
	publications++;
}
ssize_t nvs_read(struct nvs_fs *fs, uint16_t key, void *out, size_t n)
{
	ARG_UNUSED(fs);
	ARG_UNUSED(key);
	memcpy(out, stored, MIN(n, stored_len));
	return stored_len;
}
ssize_t nvs_write(struct nvs_fs *fs, uint16_t key, const void *data, size_t n)
{
	ARG_UNUSED(fs);
	ARG_UNUSED(key);
	memcpy(stored, data, n);
	stored_len = n;
	writes++;
	return n;
}
static void transaction_cases(void)
{
	settings_reset();
	struct car_settings before, after;
	settings_get_copy(&before);
	int count = publications;
	CHECK(!settings_apply("KP=100,TGF=25,UNKNOWN=3"));
	settings_get_copy(&after);
	CHECK(!memcmp(&before, &after, sizeof(before)));
	CHECK(publications == count && filter == 500);
	CHECK(!settings_apply("TGF=25,KP=nan"));
	CHECK(filter == 500);
	CHECK(settings_apply("TGF=25,KP=100"));
	CHECK(filter == 25 && publications == count + 1);
	CHECK(settings_edit(offsetof(struct car_settings, tach_glitch_filter_us), 40));
	CHECK(filter == 40);
	CHECK(!settings_edit(offsetof(struct car_settings, tach_glitch_filter_us), 0));
	CHECK(filter == 40);
}
static void migration_cases(void)
{
	settings_reset();
	nvs_ready = true;
	CHECK(sizeof(struct nvs_settings) == 128); /* byte layout contract v13 */
	CHECK(sizeof(struct nvs_settings_v12) == 112);
	CHECK(sizeof(struct nvs_settings_v11) == 106);
	CHECK(sizeof(struct nvs_settings_v10) == 92);
	CHECK(settings_save());
	int saved_writes = writes;
	CHECK(settings_apply("KP=1"));
	CHECK(settings_load());
	CHECK(cfg.pid_kp == 66.4f);
	CHECK(writes == saved_writes);
	struct nvs_settings legacy;
	populate_nvs(&legacy);
	legacy.min_speed = 1000;
	legacy.max_speed = 1200;
	legacy.min_bspeed = 2000;
	legacy.min_point = 100;
	legacy.max_point = 50;
	legacy.neutral_point = 90;
	legacy.pid_kp = NAN;
	legacy.checksum = compute_checksum(&legacy);
	memcpy(stored, &legacy, sizeof(legacy));
	stored_len = sizeof(legacy);
	CHECK(settings_load());
	CHECK(settings_validate(&cfg));
	CHECK(cfg.min_speed == 1500 && cfg.max_speed == 1500 && cfg.min_bspeed == 1500);
	CHECK(cfg.min_point == 100 && cfg.max_point == 100 && cfg.neutral_point == 100);
	CHECK(writes == saved_writes);
	/* Each historic version is loaded through the actual length/version/checksum dispatcher. */
	struct nvs_settings_v12 v12 = {.magic = SETTINGS_MAGIC, .version = 12};
	v12.checksum = compute_checksum_v12(&v12);
	memcpy(stored, &v12, sizeof(v12));
	stored_len = sizeof(v12);
	CHECK(settings_load());
	CHECK(settings_validate(&cfg));
	CHECK(cfg.burst_forward_speed == 2.5f);
	settings_reset();
	struct nvs_settings_v11 v11 = {.magic = SETTINGS_MAGIC, .version = 11};
	v11.checksum = compute_checksum_v11(&v11);
	memcpy(stored, &v11, sizeof(v11));
	stored_len = sizeof(v11);
	CHECK(settings_load());
	CHECK(settings_validate(&cfg));
	CHECK(cfg.long_forward_speed_cap == 0.18f);
	settings_reset();
	struct nvs_settings_v10 v10 = {.magic = SETTINGS_MAGIC, .version = 10};
	v10.checksum = compute_checksum_v10(&v10);
	memcpy(stored, &v10, sizeof(v10));
	stored_len = sizeof(v10);
	CHECK(settings_load());
	CHECK(settings_validate(&cfg));
	CHECK(writes == saved_writes);
	stored[0] ^= 1;
	CHECK(!settings_load());
}
static void *writer(void *arg)
{
	ARG_UNUSED(arg);
	for (int i = 0; i < 5000; i++)
		CHECK(settings_apply(i % 2 ? "MSP=1600,XSP=1700" : "MSP=1800,XSP=1900"));
	return NULL;
}
static void *reader(void *arg)
{
	ARG_UNUSED(arg);
	for (int i = 0; i < 5000; i++) {
		struct car_settings c;
		settings_get_copy(&c);
		CHECK(settings_validate(&c));
	}
	return NULL;
}
int main(void)
{
	settings_invalid_cases();
	settings_valid_cases();
	settings_menu_cases();
	transaction_cases();
	migration_cases();
	settings_reset();
	pthread_t w, r;
	pthread_create(&w, NULL, writer, NULL);
	pthread_create(&r, NULL, reader, NULL);
	pthread_join(w, NULL);
	pthread_join(r, NULL);
	puts("PASS production settings: parsing, rollback, boundaries, menu, NVS v10-13, "
	     "concurrent snapshots");
}
