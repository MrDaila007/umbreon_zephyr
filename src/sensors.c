/*
 * sensors.c — 6× VL53L0X ToF sensor array
 *
 * Uses the enhanced VL53L0X driver (out-of-tree module) which supports
 * continuous back-to-back measurement mode via standard Zephyr sensor API.
 * A dedicated thread reads ready samples; consumers only copy snapshots.
 *
 * Sensor order: [Hard-Right, Front-Right, Right, Left, Front-Left, Hard-Left]
 */

#include "sensors.h"
#include "settings.h"
#include "debug_trace.h"
#include "failsafe.h"
#include "fault_inject.h"
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/sys/util.h>
#include <zephyr/logging/log.h>
#if CONFIG_DT_HAS_ST_VL53L0X_ENABLED
#include <vl53l0x_enhanced.h>
#endif

LOG_MODULE_REGISTER(sensors, LOG_LEVEL_INF);

#define VL53L0X_MAX_RAW  8190  /* sensor overflow / out-of-range indicator */
#define SENSOR_STALE_MS  1500
#define SENSOR_RESTART_COOLDOWN_MS 3000
#define SENSOR_OOR_STALE_MS 3000
#define SENSOR_OOR_MIN_BAD 3
#define SENSOR_OOR_MIN_GOOD 2
#define SENSOR_OOR_GOOD_MAX 1200
#define VL53L0X_WHO_AM_I_REG 0xC0
#define VL53L0X_DEFAULT_ADDR 0x29
#define VL53L0X_EXPECTED_MASK 0x3f

static int distances[SENSOR_COUNT]; /* cm×10 */
static int online_count;
static bool recovery_requested;


/* Driver/working state belongs to operation_mutex. Publish complete copies
 * under snapshot_mutex; lock order operation -> snapshot, never reversed. */
static K_MUTEX_DEFINE(operation_mutex);
static K_MUTEX_DEFINE(snapshot_mutex);
static struct sensors_snapshot working;
static struct sensors_snapshot published;
#if CONFIG_DT_HAS_ST_VL53L0X_ENABLED
static K_THREAD_STACK_DEFINE(acquisition_stack, CONFIG_APP_SENSOR_STACK_SIZE);
static struct k_thread acquisition_thread_data;
static void acquisition_thread(void *, void *, void *);
#endif
static void publish_snapshot(void);

#if CONFIG_DT_HAS_ST_VL53L0X_ENABLED
static int64_t last_i2c_scan_ms;
static const uint8_t vl53_i2c_addrs[SENSOR_COUNT] = {
	0x30, 0x31, 0x32, 0x33, 0x34, 0x35,
};

/* ─── Device handles ──────────────────────────────────────────────────────── */
static const struct device *vl53_devs[SENSOR_COUNT];
static bool vl53_valid[SENSOR_COUNT];
static bool vl53_reported[SENSOR_COUNT]; /* last online state sent as $EV */
static int64_t vl53_last_ok_ms[SENSOR_COUNT];
static int64_t vl53_last_restart_ms[SENSOR_COUNT];
static int64_t vl53_oor_since_ms[SENSOR_COUNT];
static uint16_t vl53_restarts[SENSOR_COUNT];
static uint8_t vl53_error_count[SENSOR_COUNT];


static void configure_i2c1_speed(const struct device *i2c1)
{
	uint32_t speed;
	uint32_t actual_hz;

	if (CONFIG_APP_VL53_I2C_BITRATE <= 100000) {
		speed = I2C_SPEED_STANDARD;
		actual_hz = 100000;
	} else {
		speed = I2C_SPEED_FAST;
		actual_hz = 400000;
	}

	int rc = i2c_configure(i2c1, I2C_SPEED_SET(speed));
	if (rc == 0) {
		LOG_INF("I2C1 VL53 bus configured to %u Hz (requested %d Hz)",
			actual_hz, CONFIG_APP_VL53_I2C_BITRATE);
	} else {
		LOG_WRN("I2C1 VL53 speed configure failed: %d", rc);
	}
}

/* ─── Sensor nodelabel → device mapping ───────────────────────────────────── */
#define VL53_DEV(idx, label) \
	vl53_devs[idx] = DEVICE_DT_GET_OR_NULL(DT_NODELABEL(label))

/* Caller holds operation_mutex; emits per-sensor online transitions only. */
static void recalc_online_count(void)
{
	online_count = 0;
	for (int i = 0; i < SENSOR_COUNT; i++) {
		if (vl53_valid[i]) {
			online_count++;
		}
		if (vl53_valid[i] != vl53_reported[i]) {
			vl53_reported[i] = vl53_valid[i];
			dbg_ev(vl53_valid[i] ? "SNS_ON" : "SNS_OFF", "idx=%d", i);
		}
	}
}

static int configure_continuous(int i)
{
	struct sensor_value val = { .val1 = VL53L0X_PROFILE_HIGH_SPEED };
	int rc = sensor_attr_set(vl53_devs[i], SENSOR_CHAN_DISTANCE,
				 (enum sensor_attribute)SENSOR_ATTR_VL53L0X_PROFILE,
				 &val);
	if (rc != 0) {
		LOG_WRN("VL53L0X[%d] profile set failed: %d", i, rc);
		return rc;
	}

	rc = sensor_attr_get(vl53_devs[i], SENSOR_CHAN_DISTANCE,
		(enum sensor_attribute)SENSOR_ATTR_VL53L0X_TIMING_BUDGET, &val);
	if (rc != 0 || val.val1 <= 0)
		return rc != 0 ? rc : -EIO;
	working.sample[i].timing_budget_us = (uint32_t)val.val1;

	val.val1 = VL53L0X_MODE_CONTINUOUS;
	rc = sensor_attr_set(vl53_devs[i], SENSOR_CHAN_DISTANCE,
			     (enum sensor_attribute)SENSOR_ATTR_VL53L0X_MODE,
			     &val);
	if (rc != 0) {
		LOG_WRN("VL53L0X[%d] continuous start failed: %d", i, rc);
		return rc;
	}

	return 0;
}

static bool restart_one(int i, const char *reason, bool force)
{
	int64_t now = k_uptime_get();
	if (!vl53_devs[i] || !device_is_ready(vl53_devs[i])) {
		return false;
	}
	if (!force && now - vl53_last_restart_ms[i] < SENSOR_RESTART_COOLDOWN_MS) {
		return false;
	}

	vl53_last_restart_ms[i] = now;
	LOG_WRN("VL53L0X[%d] restarting (%s)", i, reason);

	struct sensor_value val = { 0 };
	/* $FI:TOF=i,off: a dead device also fails its restart. */
	int rc = fault_inject_tof_dead(i) ? -EIO :
		 sensor_attr_set(vl53_devs[i], SENSOR_CHAN_DISTANCE,
				 (enum sensor_attribute)SENSOR_ATTR_VL53L0X_RESTART,
				 &val);
	wdt_feed_from_control(); /* interim, see recover_all_locked() */
	if (rc == 0) {
		rc = configure_continuous(i);
	}

	if (rc == 0) {
		vl53_valid[i] = true;
		vl53_error_count[i] = 0;
		vl53_last_ok_ms[i] = k_uptime_get();
		vl53_restarts[i]++;
		recalc_online_count();
		LOG_WRN("VL53L0X[%d] restart OK (count=%u)", i, vl53_restarts[i]);
		return true;
	}

	vl53_valid[i] = false;
	vl53_error_count[i]++;
	recalc_online_count();
	LOG_ERR("VL53L0X[%d] restart failed: %d", i, rc);
	return false;
}
#endif

/* ─── Init ────────────────────────────────────────────────────────────────── */

void sensors_init(void)
{
	k_mutex_lock(&operation_mutex, K_FOREVER);
	memset(&working, 0, sizeof(working));
	working.min_scan_us = UINT32_MAX;
	working.last_scan_ms = k_uptime_get();
	recovery_requested = false;
#if CONFIG_DT_HAS_ST_VL53L0X_ENABLED
	/* Try I2C bus recovery before initializing sensors */
	const struct device *i2c1 = DEVICE_DT_GET(DT_NODELABEL(i2c1));
	if (device_is_ready(i2c1)) {
		configure_i2c1_speed(i2c1);
		int rc = i2c_recover_bus(i2c1);
		if (rc == 0) {
			LOG_INF("I2C1 bus recovery OK");
		} else if (rc == -ENOSYS) {
			LOG_DBG("I2C1 bus recovery not supported");
		} else {
			LOG_WRN("I2C1 bus recovery failed: %d", rc);
		}
	}

	/* Get device handles — order matches sensor_config.h indices */
	VL53_DEV(0, vl53l0x_0);  /* IDX_HARD_RIGHT  — XSHUT GP6  */
	VL53_DEV(1, vl53l0x_1);  /* IDX_FRONT_RIGHT — XSHUT GP7  */
	VL53_DEV(2, vl53l0x_2);  /* IDX_RIGHT       — XSHUT GP8  */
	VL53_DEV(3, vl53l0x_3);  /* IDX_LEFT        — XSHUT GP9  */
	VL53_DEV(4, vl53l0x_4);  /* IDX_FRONT_LEFT  — XSHUT GP14 */
	VL53_DEV(5, vl53l0x_5);  /* IDX_HARD_LEFT   — XSHUT GP15 */

	online_count = 0;
	for (int i = 0; i < SENSOR_COUNT; i++) {
		distances[i] = 9999;
		vl53_last_ok_ms[i] = k_uptime_get();
		vl53_last_restart_ms[i] = 0;
		vl53_oor_since_ms[i] = 0;
		vl53_restarts[i] = 0;
		vl53_error_count[i] = 0;
		if (vl53_devs[i] && device_is_ready(vl53_devs[i])) {
			vl53_valid[i] = true;
			online_count++;
		} else {
			vl53_valid[i] = false;
			LOG_WRN("VL53L0X[%d] not ready", i);
		}
	}

	LOG_INF("VL53L0X: %d/%d online", online_count, SENSOR_COUNT);

	/*
	 * Phase 2: trigger lazy init (calibration) via first blocking fetch,
	 * then configure high-speed profile and continuous mode.
	 */
	int cont_count = 0;
	for (int i = 0; i < SENSOR_COUNT; i++) {
		if (!vl53_valid[i]) {
			continue;
		}

		/* First fetch triggers lazy init: XSHUT release, address reconfig,
		 * DataInit, StaticInit, calibration (~50 ms per sensor). */
		int rc = sensor_sample_fetch(vl53_devs[i]);
		if (rc != 0) {
			LOG_WRN("VL53L0X[%d] init fetch failed: %d", i, rc);
			vl53_valid[i] = false;
			online_count--;
			continue;
		}

		rc = configure_continuous(i);
		if (rc != 0) {
			vl53_valid[i] = false;
			online_count--;
		} else {
			vl53_last_ok_ms[i] = k_uptime_get();
			cont_count++;
		}
	}

	LOG_INF("VL53L0X: %d/%d continuous mode", cont_count, online_count);
	memcpy(vl53_reported, vl53_valid, sizeof(vl53_reported)); /* boot baseline */
#else
	online_count = 0;
	for (int i = 0; i < SENSOR_COUNT; i++) {
		distances[i] = 9999;
	}
	LOG_WRN("VL53 disabled by devicetree overlay (HIL no-sensors mode)");
#endif
	publish_snapshot();
	k_mutex_unlock(&operation_mutex);
#if CONFIG_DT_HAS_ST_VL53L0X_ENABLED
	/* Priority 3: below manual timeout (1) and default control (2).
	 * No transport, actuator access, or recovery is initiated by this worker. */
	k_thread_create(&acquisition_thread_data, acquisition_stack,
		K_THREAD_STACK_SIZEOF(acquisition_stack), acquisition_thread,
		NULL, NULL, NULL, 3, 0, K_NO_WAIT);
	k_thread_name_set(&acquisition_thread_data, "tof_acquisition");
#endif
}

/* ─── Poll ────────────────────────────────────────────────────────────────── */

#if CONFIG_DT_HAS_ST_VL53L0X_ENABLED
static void store_mm(int i, int mm)
{
	if (mm >= VL53L0X_MAX_RAW || mm <= 0) {
		distances[i] = 9999;
		if (vl53_oor_since_ms[i] == 0) {
			vl53_oor_since_ms[i] = k_uptime_get();
		}
	} else {
		distances[i] = (mm < MAX_SENSOR_RANGE) ? mm : MAX_SENSOR_RANGE;
		vl53_oor_since_ms[i] = 0;
	}
}

static uint8_t i2c_scan_mask_raw(void)
{
	const struct device *i2c1 = DEVICE_DT_GET(DT_NODELABEL(i2c1));
	uint8_t mask = 0;
	uint8_t reg = VL53L0X_WHO_AM_I_REG;
	uint8_t id[2];

	if (!device_is_ready(i2c1)) {
		return 0;
	}

	for (int i = 0; i < SENSOR_COUNT; i++) {
		if (i2c_write_read(i2c1, vl53_i2c_addrs[i], &reg, 1,
				   id, sizeof(id)) == 0) {
			mask |= BIT(i);
		}
	}

	if (IS_ENABLED(CONFIG_APP_SENSOR_I2C_SCAN_DEFAULT_ADDR)) {
		if (i2c_write_read(i2c1, VL53L0X_DEFAULT_ADDR, &reg, 1,
				   id, sizeof(id)) == 0) {
			mask |= BIT(6);
		}
	}

	return mask;
}

static void check_i2c_health(void)
{
	int64_t now = k_uptime_get();

	if (CONFIG_APP_SENSOR_I2C_SCAN_INTERVAL_MS <= 0) {
		return;
	}

	if (now - last_i2c_scan_ms < CONFIG_APP_SENSOR_I2C_SCAN_INTERVAL_MS) {
		return;
	}
	last_i2c_scan_ms = now;

	uint8_t mask = i2c_scan_mask_raw();
	if ((mask & VL53L0X_EXPECTED_MASK) != VL53L0X_EXPECTED_MASK ||
	    (IS_ENABLED(CONFIG_APP_SENSOR_I2C_SCAN_DEFAULT_ADDR) &&
	     (mask & BIT(6)) != 0)) {
		LOG_WRN("VL53L0X I2C recovery requested: mask=0x%02x", mask);
		recovery_requested = true;
	}
}

static void check_semantic_health(void)
{
	int64_t now = k_uptime_get();
	int bad = 0;
	int good = 0;

	for (int i = 0; i < SENSOR_COUNT; i++) {
		if (distances[i] == 9999 && vl53_oor_since_ms[i] > 0 &&
		    now - vl53_oor_since_ms[i] > SENSOR_OOR_STALE_MS) {
			bad++;
		} else if (distances[i] > 0 && distances[i] < SENSOR_OOR_GOOD_MAX) {
			good++;
		}
	}

	if (!recovery_requested && bad >= SENSOR_OOR_MIN_BAD && good >= SENSOR_OOR_MIN_GOOD) {
		LOG_WRN("VL53L0X semantic recovery requested: bad_oor=%d good=%d",
			bad, good);
		recovery_requested = true;
	}
}

static void record_sample_failure(int i, int rc)
{
	struct sensor_sample_info *sample = &working.sample[i];
	if (rc == -EAGAIN) {
		sample->not_ready++;
	} else {
		sample->errors++;
		if (vl53_error_count[i] < UINT8_MAX)
			vl53_error_count[i]++;
	}
	if (k_uptime_get() - vl53_last_ok_ms[i] > SENSOR_STALE_MS ||
	    vl53_error_count[i] >= 8)
		recovery_requested = true;
}

static void poll_one(int i)
{
	struct sensor_sample_info *sample = &working.sample[i];
	if (!vl53_valid[i]) {
		distances[i] = 9999;
		recovery_requested = true;
		return;
	}

	sample->attempts++;
	/* $FI:TOF=i,off: no fresh sample, as from an unresponsive device. */
	int rc = fault_inject_tof_dead(i) ? -EIO : sensor_sample_fetch(vl53_devs[i]);
	if (rc != 0) {
		record_sample_failure(i, rc);
		return; /* -EAGAIN (no new data) or error: keep previous value */
	}

	struct sensor_value val;
	rc = sensor_channel_get(vl53_devs[i], SENSOR_CHAN_DISTANCE, &val);
	if (rc != 0) {
		record_sample_failure(i, rc);
		return;
	}

	struct sensor_value status;
	rc = sensor_channel_get(vl53_devs[i],
		(enum sensor_channel)SENSOR_CHAN_VL53L0X_RANGE_STATUS, &status);
	if (rc != 0) {
		record_sample_failure(i, rc);
		return;
	}
	sample->range_status = (uint8_t)status.val1;
	if (status.val1 != 0)
		sample->invalid_range++;
	/* Keep existing distance/sentinel policy; status reports optical quality. */
	sample->last_read_ms = k_uptime_get();
	sample->sequence++;
	sample->available = true;
	vl53_last_ok_ms[i] = sample->last_read_ms;
	vl53_error_count[i] = 0;

	/* Convert meters.microns to mm (== cm×10) */
	int mm = val.val1 * 1000 + val.val2 / 1000;
	store_mm(i, mm);
}
#endif

#if CONFIG_DT_HAS_ST_VL53L0X_ENABLED
/* Runs in acquisition thread; tests exercise this production step with fake I/O. */
static void acquire_once(void)
{
	int64_t before_lock = k_uptime_get();
	k_mutex_lock(&operation_mutex, K_FOREVER);
	working.max_wait_ms = MAX(working.max_wait_ms, k_uptime_get() - before_lock);
	uint32_t started = k_cycle_get_32();
	for (int i = 0; i < SENSOR_COUNT; i++)
		poll_one(i);
	check_semantic_health();
	check_i2c_health();
	uint32_t elapsed = (uint32_t)k_cyc_to_us_floor64(
		(uint32_t)(k_cycle_get_32() - started));
	working.last_scan_ms = k_uptime_get();
	working.scans++;
	working.last_scan_us = elapsed;
	working.min_scan_us = MIN(working.min_scan_us, elapsed);
	working.max_scan_us = MAX(working.max_scan_us, elapsed);
	working.total_scan_us += elapsed;
	if (elapsed >= CONFIG_APP_SENSOR_POLL_INTERVAL_MS * 1000U)
		working.overruns++;
	static const uint32_t limits[] = {500, 1000, 2000, 5000, 10000, 20000, 50000};
	unsigned bin = 0;
	while (bin < SENSOR_SCAN_HIST_BINS - 1 && elapsed > limits[bin])
		bin++;
	working.scan_hist[bin]++;
	publish_snapshot();
	k_mutex_unlock(&operation_mutex);
}

static int64_t acquisition_delay_ms(int64_t started, int64_t finished)
{
	/* No catch-up bursts after I2C stalls or recovery. Always yield at least 1 ms. */
	return MAX(1, CONFIG_APP_SENSOR_POLL_INTERVAL_MS - (finished - started));
}

static void acquisition_thread(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);
	for (;;) {
		int64_t started = k_uptime_get();
		acquire_once();
		k_msleep(acquisition_delay_ms(started, k_uptime_get()));
	}
}
#endif

int sensors_online_count(void)
{
	k_mutex_lock(&snapshot_mutex, K_FOREVER);
	int count = published.online;
	k_mutex_unlock(&snapshot_mutex);
	return count;
}

bool sensors_recovery_needed(void)
{
	k_mutex_lock(&snapshot_mutex, K_FOREVER);
	/* Control must detect a blocked/starved acquisition worker independently.
	 * HIL has no ToF devices and deliberately does not request recovery. */
	bool requested = published.recovery;
#if CONFIG_DT_HAS_ST_VL53L0X_ENABLED
	requested |= !published.recovering &&
		(published.online < SENSOR_COUNT ||
		 k_uptime_get() - published.last_scan_ms > SENSOR_STALE_MS);
#endif
	k_mutex_unlock(&snapshot_mutex);
	return requested;
}

/* Runs on the control thread for 1-2 s (6 restarts + settle passes, up to 3
 * attempts). Interim until UMB-5 moves recovery off the control thread: feed
 * the watchdog between steps. wdt_feed_from_control() refuses any other
 * thread, so this cannot hide a hang elsewhere. Each single step (one sensor
 * restart, one 40 ms settle pass) must stay well below
 * CONFIG_APP_WDT_TIMEOUT_MS. */
static bool recover_all_locked(void)
{
#if CONFIG_DT_HAS_ST_VL53L0X_ENABLED
	recovery_requested = false;

	const struct device *i2c1 = DEVICE_DT_GET(DT_NODELABEL(i2c1));
	if (device_is_ready(i2c1)) {
		(void)i2c_recover_bus(i2c1);
	}

	for (int attempt = 0; attempt < 3; attempt++) {
		bool ok = true;

		for (int i = 0; i < SENSOR_COUNT; i++) {
			distances[i] = 9999;
			vl53_oor_since_ms[i] = 0;
			if (!restart_one(i, "array_recovery", true)) {
				ok = false;
			}
			wdt_feed_from_control();
		}

		for (int pass = 0; pass < 3; pass++) {
			k_msleep(40);
			for (int i = 0; i < SENSOR_COUNT; i++) {
				poll_one(i);
			}
			wdt_feed_from_control();
		}

		recalc_online_count();
		if (ok && online_count == SENSOR_COUNT) {
			return true;
		}

		wdt_feed_from_control();
		k_msleep(100);
	}

	recalc_online_count();
	return false;
#else
	recovery_requested = false;
	return false;
#endif
}

static void publish_snapshot(void)
{
	uint32_t total = 0;
#if CONFIG_DT_HAS_ST_VL53L0X_ENABLED
	for (int i = 0; i < SENSOR_COUNT; i++)
		total += vl53_restarts[i];
#endif
	k_mutex_lock(&snapshot_mutex, K_FOREVER);
	memcpy(working.distances, distances, sizeof(distances));
	working.online = online_count;
	working.recovery = recovery_requested;
	working.restarts = total;
	published = working;
	k_mutex_unlock(&snapshot_mutex);
}

bool sensors_recover_all(void)
{
	k_mutex_lock(&operation_mutex, K_FOREVER);
	working.recovering = true;
	for (int i = 0; i < SENSOR_COUNT; i++) {
		working.sample[i].available = false;
		working.sample[i].timing_budget_us = 0;
	}
	publish_snapshot();
	bool ok = recover_all_locked();
	working.recovering = false;
	working.last_scan_ms = k_uptime_get();
	publish_snapshot();
	k_mutex_unlock(&operation_mutex);
	return ok;
}

uint32_t sensors_restart_count(void)
{
	k_mutex_lock(&snapshot_mutex, K_FOREVER);
	uint32_t count = published.restarts;
	k_mutex_unlock(&snapshot_mutex);
	return count;
}

uint8_t sensors_i2c_scan_mask(void)
{
#if CONFIG_DT_HAS_ST_VL53L0X_ENABLED
	k_mutex_lock(&operation_mutex, K_FOREVER);
	uint8_t mask = i2c_scan_mask_raw();
	k_mutex_unlock(&operation_mutex);
	return mask;
#else
	return 0;
#endif
}

int sensors_i2c_scan_count(void)
{
	return POPCOUNT(sensors_i2c_scan_mask());
}

void sensors_get_distances(int out[SENSOR_COUNT])
{
	if (!out)
		return;
	k_mutex_lock(&snapshot_mutex, K_FOREVER);
	memcpy(out, published.distances, sizeof(published.distances));
	k_mutex_unlock(&snapshot_mutex);
}

void sensors_get_snapshot(struct sensors_snapshot *out)
{
	if (!out)
		return;
	k_mutex_lock(&snapshot_mutex, K_FOREVER);
	*out = published;
	k_mutex_unlock(&snapshot_mutex);
}
