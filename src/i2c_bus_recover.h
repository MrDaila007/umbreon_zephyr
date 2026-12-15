/*
 * i2c_bus_recover.h — real recovery of the i2c1 (VL53L0X) bus
 *
 * i2c_recover_bus() is a no-op on this board: i2c_dw only calls a
 * recover_bus_cb that just the Realtek RTS5912 wrapper registers, and it then
 * returns 0 without touching the bus (UMB-44).
 */
#ifndef I2C_BUS_RECOVER_H
#define I2C_BUS_RECOVER_H

#include <stdint.h>

/* Frees a slave that holds SDA low, then re-arms the controller.
 *   1. GP2/GP3 become open-drain GPIO with pull-ups (pinmux leaves I2C).
 *   2. While SDA reads low, clock SCL (at most 9 times, ~100 kHz).
 *   3. STOP condition.
 *   4. Pinmux back to the i2c1 "default" pinctrl state, i2c1 peripheral
 *      reset (disables the IC, drops an aborted transfer), then
 *      i2c_configure(i2c_config).
 * Pinmux and controller are restored on every path.
 * Bounded: under 1 ms of busy-wait plus the pinctrl/reset/configure calls.
 * The caller must exclude every other i2c1 user (sensors.c: operation_mutex).
 * Returns 0 when SDA ended high, -EBUSY when a slave still holds it, -ENODEV
 * when the devices are not ready, else the first failing step's error. */
int i2c1_bus_recover(uint32_t i2c_config);

#endif
