/*
 * esp_ctl.h — optional RP2350 control of the ESP8266 RST and D3 (GPIO0) pins
 *
 * GP20 -> ESP RST, GP21 -> ESP D3/GPIO0 (devicetree zephyr,user, open-drain,
 * active low). Both are released (high impedance, no pull, input buffer off)
 * at boot in EVERY build, so with or without the wires soldered the ESP is
 * never reset or strapped by accident. Pins are only ever driven LOW.
 *
 * Calls block for ~100-250 ms (k_msleep). Thread context only.
 */
#pragma once

/* Release both pins. Runs automatically at POST_KERNEL; safe to repeat.
 * Returns 0, or a negative errno when the GPIO controller is not ready. */
int esp_ctl_init(void);

/* Normal reboot of the ESP: RST low ~100 ms, then release. GPIO0 released. */
int esp_reset(void);

/* Reboot into the ROM serial bootloader (UART download mode): GPIO0 and RST
 * low ~100 ms, release RST, keep GPIO0 low ~150 ms, release. The ESP stays
 * in the bootloader until it is reset again (esp_reset()). */
int esp_enter_bootloader(void);
