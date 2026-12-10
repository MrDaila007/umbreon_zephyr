/*
 * Umbreon Zephyr — Main entry point
 *
 * Initializes all subsystems and starts threads.
 */

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/logging/log.h>

#if defined(CONFIG_USB_DEVICE_STACK)
#include <zephyr/usb/usb_device.h>
#include <zephyr/drivers/uart.h>
#endif

#include "settings.h"
#include "car.h"
#include "tachometer.h"
#include "sensors.h"
#include "imu.h"
#include "wifi_cmd.h"
#include "control.h"
#include "battery.h"
#include "buzzer.h"
#include "tests.h"
#include "encoder.h"
#include "display.h"
#include "version.h"
#include "failsafe.h"

LOG_MODULE_REGISTER(main, LOG_LEVEL_INF);

/* ─── Watchdog ──────────────────────────────────────────────────────────────── */
/* Single-feeder rule (UMB-3, see failsafe.h): the hardware watchdog is started
 * by the control thread when it begins ticking (control_init() below) and is
 * fed only at the end of each control tick. Boot steps before that (sensor
 * probing, IMU calibration, first-boot ESC calibration, ESC arming delay) run
 * without a watchdog; outputs stay at the neutral pulses car_init() set. */

/* Legacy $BOOT RST= tokens (kept for existing log parsers). */
static const char *const legacy_rst[FS_RESET_COUNT] = {
	[FS_RESET_OTHER] = "UNK",    [FS_RESET_POR] = "POR",
	[FS_RESET_PIN] = "PIN",      [FS_RESET_SOFTWARE] = "SW",
	[FS_RESET_WATCHDOG] = "WDT", [FS_RESET_BROWNOUT] = "BROWNOUT",
	[FS_RESET_DEBUG] = "UNK",
};

/* ─── LED blink for startup indication ──────────────────────────────────────── */
/* Pico 2 has led0 on GP25. Pico 2W's LED is on the CYW43439, which this
 * build leaves off, so there is no led0 alias and startup blink is skipped. */
#if DT_HAS_ALIAS(led0)
static const struct gpio_dt_spec led = GPIO_DT_SPEC_GET(DT_ALIAS(led0), gpios);
#endif

static void blink_led(int count, int ms)
{
#if DT_HAS_ALIAS(led0)
	if (!gpio_is_ready_dt(&led)) {
		return;
	}
	gpio_pin_configure_dt(&led, GPIO_OUTPUT_ACTIVE);
	for (int i = 0; i < count; i++) {
		gpio_pin_set_dt(&led, 1);
		k_msleep(ms);
		gpio_pin_set_dt(&led, 0);
		k_msleep(ms);
	}
#else
	ARG_UNUSED(count);
	ARG_UNUSED(ms);
#endif
}

/* ─── USB console init (when USB_CONSOLE=ON) ───────────────────────────────── */
#if defined(CONFIG_USB_DEVICE_STACK)
static void usb_console_init(void)
{
	const struct device *dev = DEVICE_DT_GET(DT_CHOSEN(zephyr_console));

	if (!device_is_ready(dev)) {
		return;
	}

	usb_enable(NULL);

	/* Wait up to 3s for host to open serial port (DTR) */
	uint32_t dtr = 0;
	int64_t deadline = k_uptime_get() + 3000;

	while (!dtr && k_uptime_get() < deadline) {
		uart_line_ctrl_get(dev, UART_LINE_CTRL_DTR, &dtr);
		k_msleep(50);
	}
}
#endif

/* ─── Main ──────────────────────────────────────────────────────────────────── */
int main(void)
{
#if defined(CONFIG_USB_DEVICE_STACK)
	usb_console_init();
#endif

	printk("\n");
	printk("==============================\n");
	printk("  Umbreon Zephyr v%s\n", FW_VERSION_FULL);
	printk("==============================\n");

	/* Reset cause + black-box validation before anything appends to it;
	 * reported after WiFi is up. Nothing auto-starts after any reset:
	 * RUN is only entered via $START or the menu. */
	failsafe_boot();

	/* Load saved settings (falls back to compile-time defaults) */
	settings_init();
	settings_load();

	/* Initialize hardware subsystems */
	car_init();
	taho_init();
	sensors_init();      /* ~500 ms I2C probing */
	imu_init();
	imu_calibrate();     /* ~1 sec */
	battery_init();
	buzzer_init();
	wifi_cmd_init();
	encoder_init();
	display_init();

	/* Send boot status via WiFi */
	k_msleep(200); /* Let ESP boot */

	enum fs_reset_cause cause = failsafe_reset_cause();

	wifi_cmd_printf("$BOOT:SNS=%d,FW=%s,RST=%s,SUBJ=%s\n",
			sensors_online_count(), FW_VERSION_FULL, legacy_rst[cause],
			FW_COMMIT_SUBJECT);
	/* Sent directly (not dbg_ev) so race builds report it too. */
	wifi_cmd_printf("$EV:%lld,BOOT,cause=%s,prev_fault=%d\n", k_uptime_get(),
			failsafe_reset_cause_name(cause), failsafe_prev_fault() ? 1 : 0);

	/* ESC calibration on first boot */
	struct car_settings cfg;
	settings_get_copy(&cfg);
	if (!cfg.calibrated) {
		tests_run_boot_calibration(); /* ~7 s, cancellable, before the watchdog */
	} else {
		/* Allow ESC to arm and sensors to start */
		k_msleep(3700);
	}

	/* Start control thread (it starts and solely feeds the watchdog) */
	control_init();

	/* Signal startup complete */
	blink_led(3, 100);
	buzzer_play(BUZZER_BOOT_READY);

	wifi_cmd_printf("$BOOT:READY,UP=%lld\n", k_uptime_get());

	/* Main thread has nothing else to do — sleep forever.
	 * All work happens in dedicated threads. */
	while (1) {
		k_sleep(K_FOREVER);
	}

	return 0;
}
