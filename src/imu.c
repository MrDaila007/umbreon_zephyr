/*
 * imu.c — MPU-6050 gyroscope Z-axis for heading determination
 *
 * Ported from luna_car.h: imu_init(), imu_calibrate(), imu_update()
 * Uses Zephyr's built-in invensense,mpu6050 driver.
 */

#include "imu.h"
#include "settings.h"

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
#define IMU_EMA_ALPHA  0.3f   /* EMA smoothing (low = smooth, high = responsive) */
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
/* Port of Car::imu_calibrate() from luna_car.h:466-494 */

void imu_calibrate(void)
{
	k_mutex_lock(&imu_mutex, K_FOREVER);
	if (!mpu_ok) {
		k_mutex_unlock(&imu_mutex);
		return;
	}

	LOG_INF("IMU: calibrating gyro bias (~1s, keep still)...");

	previous_sample_valid = false;

	float sum = 0.0f;
	int count = 0;

	for (int i = 0; i < CAL_SAMPLES; i++) {
		int rc = sensor_sample_fetch(mpu_dev);
		if (rc != 0) {
			k_msleep(CAL_DELAY_MS);
			continue;
		}

		struct sensor_value val;
		rc = sensor_channel_get(mpu_dev, SENSOR_CHAN_GYRO_Z, &val);
		if (rc != 0) {
			k_msleep(CAL_DELAY_MS);
			continue;
		}

		/* Zephyr returns gyro in rad/s as sensor_value.
		 * Convert to °/s: val_rad * (180/π) */
		float rad_s = sensor_value_to_float(&val);
		float deg_s = rad_s * (180.0f / (float)M_PI);
		sum += deg_s;
		count++;

		k_msleep(CAL_DELAY_MS);
	}

	if (count > 0) {
		gyro_bias = sum / count;
	}

	LOG_INF("IMU: bias = %.3f deg/s (%d samples)", (double)gyro_bias, count);

	k_mutex_unlock(&imu_mutex);
}

/* Measures average accel XYZ and stores to accel_bias[]. Currently informational
 * only — the bias is not applied in imu_update() since accel is not used in control. */
void imu_calibrate_accel(void)
{
	k_mutex_lock(&imu_mutex, K_FOREVER);
	if (!mpu_ok) {
		k_mutex_unlock(&imu_mutex);
		return;
	}

	LOG_INF("IMU: calibrating accel bias (~1s, keep still)...");

	previous_sample_valid = false;

	float sum[3] = {0};
	int count = 0;

	for (int i = 0; i < CAL_SAMPLES; i++) {
		if (sensor_sample_fetch(mpu_dev) != 0) {
			k_msleep(CAL_DELAY_MS);
			continue;
		}
		struct sensor_value val[3];
		if (sensor_channel_get(mpu_dev, SENSOR_CHAN_ACCEL_XYZ, val) != 0) {
			k_msleep(CAL_DELAY_MS);
			continue;
		}
		sum[0] += sensor_value_to_float(&val[0]);
		sum[1] += sensor_value_to_float(&val[1]);
		sum[2] += sensor_value_to_float(&val[2]);
		count++;
		k_msleep(CAL_DELAY_MS);
	}

	if (count > 0) {
		accel_bias[0] = sum[0] / count;
		accel_bias[1] = sum[1] / count;
		accel_bias[2] = sum[2] / count;
	} else {
		LOG_WRN("IMU: accel cal failed — no samples, bias unchanged");
		k_mutex_unlock(&imu_mutex);
		return;
	}

	LOG_INF("IMU: accel bias = (%.3f, %.3f, %.3f) m/s² (%d samples)",
		(double)accel_bias[0], (double)accel_bias[1],
		(double)accel_bias[2], count);

	k_mutex_unlock(&imu_mutex);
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

void imu_update(void)
{
	k_mutex_lock(&imu_mutex, K_FOREVER);
	struct car_settings c;
	settings_get_copy(&c);

	if (!mpu_ok) {
		k_mutex_unlock(&imu_mutex);
		return;
	}

	int rc = sensor_sample_fetch(mpu_dev);
	if (rc != 0) {
		previous_sample_valid = false;
		k_mutex_unlock(&imu_mutex);
		return;
	}

	struct sensor_value val;
	rc = sensor_channel_get(mpu_dev, SENSOR_CHAN_GYRO_Z, &val);
	if (rc != 0) {
		previous_sample_valid = false;
		k_mutex_unlock(&imu_mutex);
		return;
	}

	/* Convert rad/s → °/s, subtract bias */
	float raw_rate = sensor_value_to_float(&val) * (180.0f / (float)M_PI) - gyro_bias;

	if (c.imu_rotate) {
		raw_rate = -raw_rate;
	}

	/* Dead zone */
	if (fabsf(raw_rate) < IMU_DEADZONE) {
		raw_rate = 0.0f;
	}

	/* EMA low-pass filter */
	yaw_rate = IMU_EMA_ALPHA * raw_rate + (1.0f - IMU_EMA_ALPHA) * yaw_rate;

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
