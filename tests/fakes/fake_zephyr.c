#include "fake_zephyr.h"
_Atomic int64_t fake_now_ms;
_Atomic uint32_t fake_cycles;
void (*fake_sleep_hook)(int64_t);
void (*fake_wait_hook)(int64_t);
struct device fake_devices[8] = {{.id = 0}, {.id = 1}, {.id = 2}, {.id = 3}, {.id = 4}, {.id = 5}, {.id = 6}, {.id = 7}};
k_tid_t fake_current_thread;
pthread_mutex_t fake_spin_mutex = PTHREAD_MUTEX_INITIALIZER;

__attribute__((weak)) int gpio_pin_configure(const struct device *d, gpio_pin_t p, gpio_flags_t f)
{
	(void)d, (void)p, (void)f;
	return 0;
}
__attribute__((weak)) int gpio_pin_set_raw(const struct device *d, gpio_pin_t p, int v)
{
	(void)d, (void)p, (void)v;
	return 0;
}
__attribute__((weak)) int gpio_pin_get_raw(const struct device *d, gpio_pin_t p)
{
	(void)d, (void)p;
	return 1;
}
__attribute__((weak)) int pinctrl_apply_state(const struct pinctrl_dev_config *c, uint8_t s)
{
	(void)c, (void)s;
	return 0;
}
__attribute__((weak)) int reset_line_toggle_dt(const struct reset_dt_spec *r)
{
	(void)r;
	return 0;
}
__attribute__((weak)) int i2c_configure(const struct device *d, uint32_t c)
{
	(void)d, (void)c;
	return 0;
}
