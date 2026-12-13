/*
 * imu.c — MPU-6050 gyroscope Z-axis for heading determination
 *
 * Ported from luna_car.h: imu_init(), imu_calibrate(), imu_update()
 * Uses Zephyr's built-in invensense,mpu6050 driver.
 */

#include "imu.h"
#include "settings.h"
#include "timescale.h"
#include "debug_trace.h"
#include "fault_inject.h"

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/logging/log.h>
#include <math.h>
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

LOG_MODULE_REGISTER(imu, LOG_LEVEL_INF);

/* ─── Constants ───────────────────────────────────────────────────────────── */
#define IMU_EMA_ALPHA  0.3f   /* EMA smoothing per TS_REF_LOOP_MS (low = smooth, high = responsive) */
#define IMU_DEADZONE   0.4f   /* ignore rates below this (°/s) — kills drift */
#define CAL_SAMPLES    200
#define CAL_DELAY_MS   5

/* ─── State ───────────────────────────────────────────────────────────────── */
static const struct device *mpu_dev;
static bool mpu_ok;
static float gyro_bias;
static float accel_bias[3]; /* [0]=X, [1]=Y, [2]=Z — m/s² */
static float yaw_rate;
static float heading;
static int64_t prev_us;
static bool previous_sample_valid;
static bool sample_failing; /* last imu_update() fetch/read failed */
/* Serialize driver fetch/channel pairs, integration state and calibration.
 * No caller holds the control mode mutex across these operations. */
static K_MUTEX_DEFINE(imu_mutex);

/* ─── Init ────────────────────────────────────────────────────────────────── */

void imu_init(void)
{
	k_mutex_lock(&imu_mutex, K_FOREVER);
	previous_sample_valid = false;
	mpu_dev = DEVICE_DT_GET_OR_NULL(DT_NODELABEL(mpu6050));
	if (!mpu_dev || !device_is_ready(mpu_dev)) {
		LOG_WRN("MPU-6050 not ready");
		mpu_ok = false;
		k_mutex_unlock(&imu_mutex);
		return;
	}

	mpu_ok = true;
	prev_us = k_ticks_to_us_floor64(k_uptime_ticks());
	LOG_INF("MPU-6050 init OK");

	k_mutex_unlock(&imu_mutex);
}

/* ─── Calibrate ───────────────────────────────────────────────────────────── */
/* Port of Car::imu_calibrate() from luna_car.h:466-494
 *
 * imu_mutex is held only around each fetch/read pair, never across the
 * sleeps: the control thread's imu_update() keeps running (it is the sole
 * watchdog feeder, UMB-3). The new bias is swapped in under the mutex at the
 * end. Callers keep the car still (the menu only allows this while idle). */

/* One serialized fetch + channel read. */
static int cal_read(enum sensor_channel chan, struct sensor_value *val)
{
	k_mutex_lock(&imu_mutex, K_FOREVER);
	int rc = mpu_ok ? sensor_sample_fetch(mpu_dev) : -ENODEV;
	if (rc == 0) {
		rc = sensor_channel_get(mpu_dev, chan, val);
	}
	k_mutex_unlock(&imu_mutex);
	return rc;
}

void imu_calibrate(void)
{
	if (!imu_is_ok()) {
		return;
	}

	LOG_INF("IMU: calibrating gyro bias (~1s, keep still)...");

	float sum = 0.0f;
	int count = 0;

	for (int i = 0; i < CAL_SAMPLES; i++) {
		struct sensor_value val;

		if (cal_read(SENSOR_CHAN_GYRO_Z, &val) == 0) {
			/* Zephyr returns gyro in rad/s as sensor_value.
			 * Convert to °/s: val_rad * (180/π) */
			float rad_s = sensor_value_to_float(&val);
			sum += rad_s * (180.0f / (float)M_PI);
			count++;
		}
		k_msleep(CAL_DELAY_MS);
	}

	k_mutex_lock(&imu_mutex, K_FOREVER);
	if (count > 0) {
		gyro_bias = sum / count;
	}
	previous_sample_valid = false;
	float bias = gyro_bias;
	k_mutex_unlock(&imu_mutex);

	LOG_INF("IMU: bias = %.3f deg/s (%d samples)", (double)bias, count);
}

/* Measures average accel XYZ and stores to accel_bias[]. Currently informational
 * only — the bias is not applied in imu_update() since accel is not used in control. */
void imu_calibrate_accel(void)
{
	if (!imu_is_ok()) {
		return;
	}

	LOG_INF("IMU: calibrating accel bias (~1s, keep still)...");

	float sum[3] = {0};
	int count = 0;

	for (int i = 0; i < CAL_SAMPLES; i++) {
		struct sensor_value val[3];

		if (cal_read(SENSOR_CHAN_ACCEL_XYZ, val) == 0) {
			sum[0] += sensor_value_to_float(&val[0]);
			sum[1] += sensor_value_to_float(&val[1]);
			sum[2] += sensor_value_to_float(&val[2]);
			count++;
		}
		k_msleep(CAL_DELAY_MS);
	}

	if (count == 0) {
		LOG_WRN("IMU: accel cal failed — no samples, bias unchanged");
		return;
	}

	k_mutex_lock(&imu_mutex, K_FOREVER);
	accel_bias[0] = sum[0] / count;
	accel_bias[1] = sum[1] / count;
	accel_bias[2] = sum[2] / count;
	k_mutex_unlock(&imu_mutex);

	LOG_INF("IMU: accel bias = (%.3f, %.3f, %.3f) m/s² (%d samples)",
		(double)(sum[0] / count), (double)(sum[1] / count),
		(double)(sum[2] / count), count);
}

float imu_get_gyro_bias(void)
{
	k_mutex_lock(&imu_mutex, K_FOREVER);
	float value = gyro_bias;
	k_mutex_unlock(&imu_mutex);
	return value;
}

void imu_get_accel_bias(float *x, float *y, float *z)
{
	k_mutex_lock(&imu_mutex, K_FOREVER);
	*x = accel_bias[0];
	*y = accel_bias[1];
	*z = accel_bias[2];

	k_mutex_unlock(&imu_mutex);
}

/* ─── Update ──────────────────────────────────────────────────────────────── */
/* Port of Car::imu_update() from luna_car.h:499-525 */

/* Emit only ok<->failing transitions; called after imu_mutex is released. */
static void report_sample_result(bool changed, int rc)
{
	if (!changed) {
		return;
	}
	if (rc != 0) {
		dbg_ev("IMU", "state=fail,rc=%d", rc);
	} else {
		dbg_ev("IMU", "state=ok");
	}
}

/* Caller holds imu_mutex. Returns true when the ok/failing state changed. */
static bool note_sample_result(int rc)
{
	bool failing = rc != 0;
	bool changed = failing != sample_failing;

	sample_failing = failing;
	if (failing) {
		previous_sample_valid = false;
	}
	return changed;
}

void imu_update(void)
{
	k_mutex_lock(&imu_mutex, K_FOREVER);
	struct car_settings c;
	settings_get_copy(&c);

	if (!mpu_ok) {
		k_mutex_unlock(&imu_mutex);
		return;
	}

	/* $FI:IMU=fail: the fetch fails like a dead bus. */
	int rc = fault_inject_imu_failed() ? -EIO : sensor_sample_fetch(mpu_dev);
	if (rc != 0) {
		bool changed = note_sample_result(rc);
		k_mutex_unlock(&imu_mutex);
		report_sample_result(changed, rc);
		return;
	}

	struct sensor_value val;
	rc = sensor_channel_get(mpu_dev, SENSOR_CHAN_GYRO_Z, &val);
	if (rc != 0) {
		bool changed = note_sample_result(rc);
		k_mutex_unlock(&imu_mutex);
		report_sample_result(changed, rc);
		return;
	}
	bool changed = note_sample_result(0);

	/* Convert rad/s → °/s, subtract bias */
	float raw_rate = sensor_value_to_float(&val) * (180.0f / (float)M_PI) - gyro_bias;

	if (c.imu_rotate) {
		raw_rate = -raw_rate;
	}

	/* Dead zone */
	if (fabsf(raw_rate) < IMU_DEADZONE) {
		raw_rate = 0.0f;
	}

	/* EMA low-pass filter. IMU_EMA_ALPHA is per TS_REF_LOOP_MS; derived from
	 * the nominal control period (not the jittery measured dt), so it is
	 * exactly IMU_EMA_ALPHA at the reference period (UMB-64). */
	float alpha = ts_ema_alpha(IMU_EMA_ALPHA, c.loop_ms);
	yaw_rate = alpha * raw_rate + (1.0f - alpha) * yaw_rate;

	/* Integrate heading */
	int64_t now = k_ticks_to_us_floor64(k_uptime_ticks());
	float dt = (now - prev_us) / 1e6f;
	prev_us = now;

	if (previous_sample_valid && dt > 0.0f && dt < 0.5f) {
		heading += yaw_rate * dt;
		if (heading > 360.0f || heading < -360.0f) {
			heading = fmodf(heading, 360.0f);
		}
	}
	previous_sample_valid = true;

	k_mutex_unlock(&imu_mutex);
	report_sample_result(changed, 0);
}

/* ─── Accessors ───────────────────────────────────────────────────────────── */

void imu_reset_heading(void)
{
	k_mutex_lock(&imu_mutex, K_FOREVER);
	heading = 0.0f;
	previous_sample_valid = false;

	k_mutex_unlock(&imu_mutex);
}

bool imu_is_ok(void)
{
	k_mutex_lock(&imu_mutex, K_FOREVER);
	bool value = mpu_ok;
	k_mutex_unlock(&imu_mutex);
	return value;
}

float imu_get_yaw_rate(void)
{
	k_mutex_lock(&imu_mutex, K_FOREVER);
	float value = yaw_rate;
	k_mutex_unlock(&imu_mutex);
	return value;
}

float imu_get_heading(void)
{
	k_mutex_lock(&imu_mutex, K_FOREVER);
	float value = heading;
	k_mutex_unlock(&imu_mutex);
	return value;
}
