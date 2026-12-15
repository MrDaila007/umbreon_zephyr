/*
 * i2c_bus_recover.c — i2c1 bus recovery, see i2c_bus_recover.h
 *
 * Uses the Zephyr GPIO/pinctrl/reset drivers rather than the Pico SDK: the
 * GPIO driver already supports open-drain pins on RP2350 (direction toggles,
 * output latch stays low), pinctrl_apply_state() with the i2c1 node's own
 * pinctrl config restores exactly what the I2C driver set up at boot, and
 * reset_line_toggle_dt() is the call i2c_dw_initialize() uses for the IC.
 */

#include "i2c_bus_recover.h"

#include <errno.h>
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/drivers/reset.h>

#if CONFIG_DT_HAS_ST_VL53L0X_ENABLED

/* GP2 / GP3: keep in sync with &i2c1_default in boards/umbreon_rp2350.dtsi. */
#define I2C1_SDA_PIN 2
#define I2C1_SCL_PIN 3
#define I2C_RECOVER_MAX_CLOCKS 9
#define I2C_RECOVER_HALF_PERIOD_US 5 /* ~100 kHz */
#define I2C_RECOVER_STRETCH_POLLS 10 /* 1 us each, per clock */

PINCTRL_DT_DEFINE(DT_NODELABEL(i2c1));
static const struct reset_dt_spec i2c1_reset = RESET_DT_SPEC_GET(DT_NODELABEL(i2c1));

static void scl_set(const struct device *gpio, int level)
{
	(void)gpio_pin_set_raw(gpio, I2C1_SCL_PIN, level);
	k_busy_wait(I2C_RECOVER_HALF_PERIOD_US);
}

static void sda_set(const struct device *gpio, int level)
{
	(void)gpio_pin_set_raw(gpio, I2C1_SDA_PIN, level);
	k_busy_wait(I2C_RECOVER_HALF_PERIOD_US);
}

static bool sda_is_high(const struct device *gpio)
{
	return gpio_pin_get_raw(gpio, I2C1_SDA_PIN) == 1;
}

/* Release SCL and tolerate brief clock stretching by a slave. */
static void scl_release(const struct device *gpio)
{
	(void)gpio_pin_set_raw(gpio, I2C1_SCL_PIN, 1);
	for (int i = 0; i < I2C_RECOVER_STRETCH_POLLS &&
			gpio_pin_get_raw(gpio, I2C1_SCL_PIN) == 0; i++) {
		k_busy_wait(1);
	}
	k_busy_wait(I2C_RECOVER_HALF_PERIOD_US);
}

/* Pins are GPIOs here. Returns whether SDA ended high. */
static bool bit_bang_recover(const struct device *gpio)
{
	for (int n = 0; n < I2C_RECOVER_MAX_CLOCKS && !sda_is_high(gpio); n++) {
		scl_set(gpio, 0);
		scl_release(gpio);
	}
	/* STOP: SDA low while SCL low, SCL high, SDA high. */
	scl_set(gpio, 0);
	sda_set(gpio, 0);
	scl_release(gpio);
	sda_set(gpio, 1);
	return sda_is_high(gpio);
}

int i2c1_bus_recover(uint32_t i2c_config)
{
	const struct device *i2c1 = DEVICE_DT_GET(DT_NODELABEL(i2c1));
	const struct device *gpio = DEVICE_DT_GET(DT_NODELABEL(gpio0));
	const gpio_flags_t flags = GPIO_INPUT | GPIO_OUTPUT_HIGH | GPIO_OPEN_DRAIN | GPIO_PULL_UP;
	bool sda_high = false;

	if (!device_is_ready(i2c1) || !device_is_ready(gpio)) {
		return -ENODEV;
	}

	int rc = gpio_pin_configure(gpio, I2C1_SCL_PIN, flags);
	if (rc == 0) {
		rc = gpio_pin_configure(gpio, I2C1_SDA_PIN, flags);
	}
	if (rc == 0) {
		sda_high = bit_bang_recover(gpio);
	}

	/* Always hand the pins and the controller back, whatever happened. */
	int rc_restore = pinctrl_apply_state(PINCTRL_DT_DEV_CONFIG_GET(DT_NODELABEL(i2c1)),
					     PINCTRL_STATE_DEFAULT);
	/* All three steps run whatever the previous one returned; the first
	 * error is the one reported. */
	int rc_step = reset_line_toggle_dt(&i2c1_reset);
	if (rc_restore == 0) {
		rc_restore = rc_step;
	}
	rc_step = i2c_configure(i2c1, i2c_config);
	if (rc_restore == 0) {
		rc_restore = rc_step;
	}

	if (rc != 0) {
		return rc;
	}
	if (rc_restore != 0) {
		return rc_restore;
	}
	return sda_high ? 0 : -EBUSY;
}

#else

int i2c1_bus_recover(uint32_t i2c_config)
{
	(void)i2c_config;
	return -ENODEV;
}

#endif
