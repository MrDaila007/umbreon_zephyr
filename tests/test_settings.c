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
	CHECK(sizeof(struct nvs_settings) == 128); /* byte layout contract v13 == v14 */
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
/* UMB-8: servo limits 0..180 must survive $SAVE -> reboot -> load. */
static void store_record(const void *rec, size_t n)
{
	memcpy(stored, rec, n);
	stored_len = n;
}
static void servo_roundtrip_cases(void)
{
	static const int values[] = {0, 1, 127, 128, 179, 180};
	char args[64];
	nvs_ready = true;
	for (size_t i = 0; i < ARRAY_SIZE(values); i++) {
		int v = values[i];
		settings_reset();
		snprintf(args, sizeof(args), "MNP=%d,NTP=%d,XNP=%d", v, v, v);
		CHECK(settings_apply(args));
		CHECK(settings_save());
		settings_reset();
		CHECK(settings_load());
		CHECK(cfg.min_point == v && cfg.neutral_point == v && cfg.max_point == v);
	}
	settings_reset();
	CHECK(settings_apply("MNP=0,NTP=128,XNP=180"));
	CHECK(settings_save());
	settings_reset();
	CHECK(settings_load());
	CHECK(cfg.min_point == 0 && cfg.neutral_point == 128 && cfg.max_point == 180);
	CHECK(((const struct nvs_settings *)stored)->version == SETTINGS_VERSION);
}
/* Records written by v10..v13 firmware hold the 0..180 values as raw int8
 * bit patterns (150 -> 0x96); migration must recover the true value. */
static void servo_migration_cases(void)
{
	const uint8_t raw135 = (uint8_t)(int8_t)-121, raw150 = (uint8_t)(int8_t)-106,
		      raw180 = (uint8_t)(int8_t)-76;
	nvs_ready = true;
	settings_reset();
	struct nvs_settings v13;
	populate_nvs(&v13);
	v13.version = 13;
	memcpy(&v13.min_point, &raw135, 1);
	memcpy(&v13.neutral_point, &raw150, 1);
	memcpy(&v13.max_point, &raw180, 1);
	v13.checksum = compute_checksum(&v13);
	store_record(&v13, sizeof(v13));
	settings_reset();
	CHECK(settings_load());
	CHECK(cfg.min_point == 135 && cfg.neutral_point == 150 && cfg.max_point == 180);
	CHECK(settings_validate(&cfg));
	struct nvs_settings_v12 v12 = {.magic = SETTINGS_MAGIC, .version = 12};
	memcpy(&v12.min_point, &raw135, 1);
	memcpy(&v12.neutral_point, &raw135, 1);
	memcpy(&v12.max_point, &raw150, 1);
	v12.checksum = compute_checksum_v12(&v12);
	store_record(&v12, sizeof(v12));
	settings_reset();
	CHECK(settings_load());
	CHECK(cfg.min_point == 135 && cfg.neutral_point == 135 && cfg.max_point == 150);
	struct nvs_settings_v11 v11 = {.magic = SETTINGS_MAGIC, .version = 11};
	memcpy(&v11.neutral_point, &raw150, 1);
	memcpy(&v11.max_point, &raw180, 1);
	v11.checksum = compute_checksum_v11(&v11);
	store_record(&v11, sizeof(v11));
	settings_reset();
	CHECK(settings_load());
	CHECK(cfg.min_point == 0 && cfg.neutral_point == 150 && cfg.max_point == 180);
	struct nvs_settings_v10 v10 = {.magic = SETTINGS_MAGIC, .version = 10};
	memcpy(&v10.min_point, &raw150, 1);
	memcpy(&v10.neutral_point, &raw150, 1);
	memcpy(&v10.max_point, &raw150, 1);
	v10.checksum = compute_checksum_v10(&v10);
	store_record(&v10, sizeof(v10));
	settings_reset();
	CHECK(settings_load());
	CHECK(cfg.min_point == 150 && cfg.neutral_point == 150 && cfg.max_point == 150);
	settings_reset();
}
/* UMB-64: STK/STL were ticks (schema <= 14), now ms. Migration: ms = ticks x
 * stored LMS, once (a v15 record is never converted again), then clamped. */
static void tick_to_ms_migration_cases(void)
{
	nvs_ready = true;
	settings_reset();
	struct nvs_settings old;
	populate_nvs(&old);
	old.version = 14;
	old.loop_ms = 80;
	old.stuck_thresh = 25;
	old.stall_thresh = 50;
	old.checksum = compute_checksum(&old);
	store_record(&old, sizeof(old));
	CHECK(settings_load());
	CHECK(cfg.loop_ms == 80 && cfg.stuck_thresh == 2000 && cfg.stall_thresh == 4000);
	old.loop_ms = 40;
	old.stuck_thresh = 8;
	old.stall_thresh = 50;
	old.version = 13;
	old.checksum = compute_checksum(&old);
	store_record(&old, sizeof(old));
	CHECK(settings_load());
	CHECK(cfg.stuck_thresh == 320 && cfg.stall_thresh == 2000);
	old.loop_ms = 1000;
	old.stuck_thresh = 1000;
	old.stall_thresh = 1000;
	old.version = 14;
	old.checksum = compute_checksum(&old);
	store_record(&old, sizeof(old));
	CHECK(settings_load());
	CHECK(cfg.stuck_thresh == 10000 && cfg.stall_thresh == 20000);
	CHECK(settings_validate(&cfg));
	/* v10..v12 records carry ticks as well */
	struct nvs_settings_v12 v12 = {.magic = SETTINGS_MAGIC, .version = 12,
				       .loop_ms = 80, .stuck_thresh = 25, .stall_thresh = 50};
	v12.checksum = compute_checksum_v12(&v12);
	store_record(&v12, sizeof(v12));
	CHECK(settings_load());
	CHECK(cfg.stuck_thresh == 2000 && cfg.stall_thresh == 4000);
	/* current schema: saved ms values load back unchanged (no second conversion) */
	settings_reset();
	CHECK(settings_apply("LMS=80,STK=1234,STL=3000"));
	CHECK(settings_save());
	CHECK(((const struct nvs_settings *)stored)->version == 15);
	settings_reset();
	CHECK(settings_load());
	CHECK(cfg.loop_ms == 80 && cfg.stuck_thresh == 1234 && cfg.stall_thresh == 3000);
	/* nonzero STK/STL below LMS are leftover tick counts: rejected; 0 allowed */
	settings_reset();
	CHECK(!settings_apply("STK=25"));
	CHECK(!settings_apply("STL=30"));
	CHECK(settings_apply("STK=0,STL=0"));
	CHECK(settings_apply("STK=40,STL=40"));
	CHECK(!settings_apply("LMS=80"));          /* would leave STK/STL < LMS */
	CHECK(settings_apply("LMS=80,STK=80,STL=2000"));
	settings_reset();
	CHECK(settings_validate(&cfg)); /* $RST defaults are valid */
	/* migrated record with a tiny tick count at a big LMS stays valid */
	old.loop_ms = 80;
	old.stuck_thresh = 1;
	old.stall_thresh = 0;
	old.version = 14;
	old.checksum = compute_checksum(&old);
	store_record(&old, sizeof(old));
	CHECK(settings_load());
	CHECK(cfg.stuck_thresh == 80 && cfg.stall_thresh == 0 && settings_validate(&cfg));
	/* a v15 record that predates the rule is raised to one period on load */
	settings_reset();
	CHECK(settings_apply("STK=40"));
	CHECK(settings_save());
	((struct nvs_settings *)stored)->loop_ms = 100;
	((struct nvs_settings *)stored)->checksum =
		compute_checksum((struct nvs_settings *)stored);
	CHECK(settings_load());
	CHECK(cfg.stuck_thresh == 100 && settings_validate(&cfg));
	/* defaults equal the old default behaviour at LMS 40 */
	settings_reset();
	CHECK(cfg.loop_ms == 40 && cfg.stuck_thresh == 320 && cfg.stall_thresh == 2000);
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
	servo_roundtrip_cases();
	servo_migration_cases();
	tick_to_ms_migration_cases();
	settings_reset();
	pthread_t w, r;
	pthread_create(&w, NULL, writer, NULL);
	pthread_create(&r, NULL, reader, NULL);
	pthread_join(w, NULL);
	pthread_join(r, NULL);
	puts("PASS production settings: parsing, rollback, boundaries, menu, NVS v10-14, "
	     "servo limits 0..180 round-trip + int8 migration, "
	     "concurrent snapshots");
}
