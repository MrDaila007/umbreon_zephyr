/*
 * esp_ctl.c — GP20 (ESP RST) / GP21 (ESP D3 = GPIO0), open-drain emulation
 *
 * Zephyr's gpio_rpi_pico driver implements GPIO_OPEN_DRAIN by toggling the
 * pad output-enable (output data stays 0): logical active = OE on = pad low,
 * logical inactive = OE off. Configuring without GPIO_INPUT/GPIO_PULL_* also
 * leaves the pad input buffer disabled and both pulls off, i.e. a truly
 * floating pad. That matters for erratum RP2350-E9 (see docs/esp-flash-via-rp.md):
 * the leakage/latch-up problem needs the pad input buffer enabled, which is
 * never the case here.
 *
 * Context: init at POST_KERNEL; esp_reset()/esp_enter_bootloader() from one
 * thread at a time (serialized by a mutex); never from an ISR.
 */

#include "esp_ctl.h"
#include "esp_ctl_logic.h"

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/init.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(esp_ctl, LOG_LEVEL_INF);

static const struct gpio_dt_spec esp_rst = GPIO_DT_SPEC_GET(DT_PATH(zephyr_user), esp_rst_gpios);
static const struct gpio_dt_spec esp_boot = GPIO_DT_SPEC_GET(DT_PATH(zephyr_user), esp_boot_gpios);

static K_MUTEX_DEFINE(esp_ctl_mutex);
static bool esp_ctl_ready;

static void pin_set(const struct gpio_dt_spec *spec, bool low)
{
	/* Active level = drive low; inactive = release. Never drives high. */
	(void)gpio_pin_set_dt(spec, low ? 1 : 0);
}

static void io_set(void *ctx, bool rst_low, bool boot_low)
{
	ARG_UNUSED(ctx);
	pin_set(&esp_boot, boot_low); /* GPIO0 first so it is low before RST rises */
	pin_set(&esp_rst, rst_low);
}

static void io_sleep(void *ctx, uint32_t ms)
{
	ARG_UNUSED(ctx);
	k_msleep(ms);
}

int esp_ctl_init(void)
{
	if (!gpio_is_ready_dt(&esp_rst) || !gpio_is_ready_dt(&esp_boot)) {
		return -ENODEV;
	}
	/* Inactive + open-drain: output disabled, no pulls, input buffer off. */
	int rc = gpio_pin_configure_dt(&esp_boot, GPIO_OUTPUT_INACTIVE);
	int rc2 = gpio_pin_configure_dt(&esp_rst, GPIO_OUTPUT_INACTIVE);

	if (rc == 0) {
		rc = rc2;
	}
	esp_ctl_ready = rc == 0;
	return rc;
}

static int run(enum esp_ctl_op op)
{
	static const struct esp_ctl_io io = { NULL, io_set, io_sleep };
	int rc = 0;

	k_mutex_lock(&esp_ctl_mutex, K_FOREVER);
	if (!esp_ctl_ready) {
		rc = esp_ctl_init();
	}
	if (rc == 0 && !esp_ctl_execute(op, &io)) {
		rc = -EINVAL;
	}
	k_mutex_unlock(&esp_ctl_mutex);
	return rc;
}

int esp_reset(void)
{
	return run(ESP_CTL_RESET);
}

int esp_enter_bootloader(void)
{
	return run(ESP_CTL_BOOTLOADER);
}

static int esp_ctl_sys_init(void)
{
	/* A failure only means the optional wires cannot be used. */
	(void)esp_ctl_init();
	return 0;
}

SYS_INIT(esp_ctl_sys_init, POST_KERNEL, CONFIG_KERNEL_INIT_PRIORITY_DEFAULT);
