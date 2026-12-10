#include <fake_zephyr.h>
/* Watchdog driver boundary; tests define the functions to observe feeds. */
#define WDT_FLAG_RESET_SOC 2
#define WDT_OPT_PAUSE_HALTED_BY_DBG 2
struct wdt_window {
	uint32_t min, max;
};
struct wdt_timeout_cfg {
	struct wdt_window window;
	void *callback;
	uint8_t flags;
};
int wdt_install_timeout(const struct device *d, const struct wdt_timeout_cfg *cfg);
int wdt_setup(const struct device *d, uint8_t options);
int wdt_feed(const struct device *d, int channel);
