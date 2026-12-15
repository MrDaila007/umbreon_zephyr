#include <fake_zephyr.h>
#include "../src/wifi_status.c"
static void *writer(void *unused)
{
	ARG_UNUSED(unused);
	uint8_t encrypted[32];
	char hex[65], line[100];
	for (int i = 0; i < 5000; i++) {
		const char *name =
		    i % 2 ? "AAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAA" : "BBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBB";
		cfg_xor((const uint8_t *)name, encrypted, 32);
		cfg_to_hex(encrypted, 32, hex, sizeof(hex));
		snprintf(line, sizeof(line), "# SSID: %s", hex);
		wifi_status_update(line);
	}
	return NULL;
}
static void *reader(void *unused)
{
	ARG_UNUSED(unused);
	for (int i = 0; i < 5000; i++) {
		struct wifi_status copy;
		wifi_status_get_copy(&copy);
		assert(strlen(copy.ssid) == 32);
		for (int j = 1; j < 32; j++)
			assert(copy.ssid[j] == copy.ssid[0]);
	}
	return NULL;
}
int main(void)
{
	wifi_status_update("# Mode: AP");
	wifi_status_update("# Status: ready");
	wifi_status_update("# RSSI: -42");
	wifi_status_update("# IP: 192.168.4.1");
	wifi_status_update("");
	wifi_status_update("# RSSI: 9999999999999999999999999");
	struct wifi_status old;
	wifi_status_get_copy(&old);
	assert(old.ready && old.is_ap && old.rssi == -42);
	wifi_status_update("# IP: 10.0.0.1");
	assert(!strcmp(old.ip, "192.168.4.1"));
	/* UMB-68: the bridge adds "# ESP: <label>"; the car must ignore it. */
	struct wifi_status before, after;
	wifi_status_get_copy(&before);
	wifi_status_update("# ESP: 1.0.0 (abc1234) dev+dirty");
	wifi_status_update("# ESP: 1.0.0 (abc1234) dev");
	wifi_status_get_copy(&after);
	assert(memcmp(&before, &after, sizeof(before)) == 0);
	assert(after.ready && after.is_ap && after.rssi == -42);
	assert(!strcmp(after.ip, "10.0.0.1"));
	writer(NULL);
	pthread_t w, r;
	pthread_create(&w, NULL, writer, NULL);
	pthread_create(&r, NULL, reader, NULL);
	pthread_join(w, NULL);
	pthread_join(r, NULL);
	puts("PASS production WiFi decoded publication and concurrent caller-owned snapshots");
}
