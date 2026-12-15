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
#include "i2c_bus_recover.h"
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
/* A failed i2c1 transfer slower than this is a stuck bus (i2c_dw "User Abort"
 * burns ~100 ms per transfer), not a NACK from one dead device (microseconds). */
#define SENSOR_BUS_SLOW_MS 50
/* Consecutive slow failures needed to call the bus stuck: one slow -EIO may be
 * a fast NACK the acquisition thread was preempted through. */
#define SENSOR_BUS_SLOW_CONFIRM 2
/* Acquisition-side i2c1_bus_recover() at most this often. */
#define SENSOR_BUS_RECOVER_MIN_INTERVAL_MS 1000
/* Control-side wait for operation_mutex: timed slices with a watchdog feed in
 * between, giving up (retry later, see back-off) after the cap. Short, so a
 * scan stuck on a dead bus cannot make control miss $STOP for seconds. A scan
 * on a dead bus gives the lock back after SENSOR_BUS_SLOW_CONFIRM slow
 * transfers (~200 ms), one more lone slow poll or the scan's confirmation
 * probe at worst (~300 ms): about the cap, and a timeout only defers. */
#define SENSOR_RECOVER_LOCK_SLICE_MS 50
#define SENSOR_RECOVER_LOCK_CAP_MS 300
/* After a failed/aborted array recovery control may retry no sooner than
 * this, doubling per consecutive failure up to the max; success resets it. */
#define SENSOR_RECOVER_BACKOFF_MIN_MS 500
#define SENSOR_RECOVER_BACKOFF_MAX_MS 2000

/* Guarded by snapshot_mutex: written by sensors_recover_all() and read by
 * sensors_recovery_backoff(), both on the control thread. */
static int64_t recovery_retry_at_ms;
static int recovery_backoff_ms;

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
static int64_t last_bus_recovery_ms = -SENSOR_BUS_RECOVER_MIN_INTERVAL_MS;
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


static uint32_t i2c1_speed_config(void)
{
	return I2C_SPEED_SET(CONFIG_APP_VL53_I2C_BITRATE <= 100000 ?
			     I2C_SPEED_STANDARD : I2C_SPEED_FAST);
}

static void configure_i2c1_speed(const struct device *i2c1)
{
	uint32_t actual_hz = CONFIG_APP_VL53_I2C_BITRATE <= 100000 ? 100000 : 400000;

	int rc = i2c_configure(i2c1, i2c1_speed_config());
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

/* Called by the vl53l0x_enhanced driver between the major steps of a RESTART
 * (UMB-44): calibration alone can take hundreds of ms. Only restart_one()
 * triggers it, on the control thread; elsewhere the feed would just be refused. */
static void restart_progress(void)
{
	(void)wdt_feed_from_control();
}

/* feed: control-thread recovery path only (init would only add refused-feed
 * counts to failsafe_wdt_refusals()). */
static int configure_continuous(int i, bool feed)
{
	struct sensor_value val = { .val1 = VL53L0X_PROFILE_HIGH_SPEED };
	int rc = sensor_attr_set(vl53_devs[i], SENSOR_CHAN_DISTANCE,
				 (enum sensor_attribute)SENSOR_ATTR_VL53L0X_PROFILE,
				 &val);
	if (feed) {
		wdt_feed_from_control(); /* interim, see recover_all_locked() */
	}
	if (rc != 0) {
		LOG_WRN("VL53L0X[%d] profile set failed: %d", i, rc);
		return rc;
	}

	rc = sensor_attr_get(vl53_devs[i], SENSOR_CHAN_DISTANCE,
		(enum sensor_attribute)SENSOR_ATTR_VL53L0X_TIMING_BUDGET, &val);
	if (feed) {
		wdt_feed_from_control();
	}
	if (rc != 0 || val.val1 <= 0)
		return rc != 0 ? rc : -EIO;
	working.sample[i].timing_budget_us = (uint32_t)val.val1;

	val.val1 = VL53L0X_MODE_CONTINUOUS;
	rc = sensor_attr_set(vl53_devs[i], SENSOR_CHAN_DISTANCE,
			     (enum sensor_attribute)SENSOR_ATTR_VL53L0X_MODE,
			     &val);
	if (feed) {
		wdt_feed_from_control();
	}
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
	int64_t t_restart = k_uptime_get();
	/* $FI:TOF=i,off: a dead device also fails its restart. */
	int rc = fault_inject_tof_dead(i) ? -EIO :
		 sensor_attr_set(vl53_devs[i], SENSOR_CHAN_DISTANCE,
				 (enum sensor_attribute)SENSOR_ATTR_VL53L0X_RESTART,
				 &val);
	int64_t t_cfg = k_uptime_get();
	wdt_feed_from_control(); /* interim, see recover_all_locked() */
	if (rc == 0) {
		rc = configure_continuous(i, true);
	}
	int64_t t_done = k_uptime_get();

	if (rc == 0) {
		vl53_valid[i] = true;
		vl53_error_count[i] = 0;
		vl53_last_ok_ms[i] = k_uptime_get();
		vl53_restarts[i]++;
		recalc_online_count();
		LOG_WRN("VL53L0X[%d] restart OK (count=%u) restart_ms=%d cfg_ms=%d",
			i, vl53_restarts[i], (int)(t_cfg - t_restart),
			(int)(t_done - t_cfg));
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
	k_mutex_lock(&snapshot_mutex, K_FOREVER);
	recovery_retry_at_ms = 0;
	recovery_backoff_ms = 0;
	k_mutex_unlock(&snapshot_mutex);
#if CONFIG_DT_HAS_ST_VL53L0X_ENABLED
	/* Try I2C bus recovery before initializing sensors */
	const struct device *i2c1 = DEVICE_DT_GET(DT_NODELABEL(i2c1));
	last_bus_recovery_ms = -SENSOR_BUS_RECOVER_MIN_INTERVAL_MS;
	if (device_is_ready(i2c1)) {
		configure_i2c1_speed(i2c1);
		int rc = i2c1_bus_recover(i2c1_speed_config());
		if (rc == 0) {
			LOG_INF("I2C1 bus recovery OK");
		} else {
			LOG_WRN("I2C1 bus recovery failed: %d", rc);
		}
	}

	vl53l0x_enh_set_progress_cb(restart_progress);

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

		rc = configure_continuous(i, false);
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
	 * No actuator access. Transport: scans i2c1 under operation_mutex and,
	 * when a scan hits a stuck bus, runs the rate-limited i2c1_bus_recover()
	 * (GPIO clocking + controller reset, bounded well under 1 ms) and marks
	 * the array not-valid. It never restarts sensors: array recovery stays
	 * on the control thread (sensors_recover_all()). */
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

/* One WHO_AM_I read of addr. *slow is set when it failed after at least
 * SENSOR_BUS_SLOW_MS: a stuck bus, or a fast NACK that the thread was preempted
 * through (wall-clock time cannot tell them apart, so callers confirm). */
static int probe_who_am_i(const struct device *i2c1, uint8_t addr, bool *slow)
{
	uint8_t reg = VL53L0X_WHO_AM_I_REG;
	uint8_t id[2];
	int64_t t0 = k_uptime_get();
	int rc = i2c_write_read(i2c1, addr, &reg, 1, id, sizeof(id));

	*slow = rc != 0 && k_uptime_get() - t0 >= SENSOR_BUS_SLOW_MS;
	return rc;
}

/* *stuck is set when two consecutive probes of one address failed slowly (a
 * single slow failure may be a preempted NACK); the scan then stops and the
 * mask is partial (absent bits mean "not probed", not "absent"). Worst case
 * ~2 slow transfers (~200 ms) before it gives up. */
static uint8_t i2c_scan_mask_raw(bool *stuck)
{
	const struct device *i2c1 = DEVICE_DT_GET(DT_NODELABEL(i2c1));
	uint8_t mask = 0;
	bool slow;

	*stuck = false;
	if (!device_is_ready(i2c1)) {
		return 0;
	}

	for (int i = 0; i < SENSOR_COUNT; i++) {
		int rc = probe_who_am_i(i2c1, vl53_i2c_addrs[i], &slow);

		if (rc != 0 && slow) {
			/* Confirm once: do not burn 100 ms per address, but do not
			 * call the bus stuck on one preempted sample either. */
			rc = probe_who_am_i(i2c1, vl53_i2c_addrs[i], &slow);
			if (rc != 0 && slow) {
				*stuck = true;
				return mask;
			}
		}
		if (rc == 0) {
			mask |= BIT(i);
		}
	}

	if (IS_ENABLED(CONFIG_APP_SENSOR_I2C_SCAN_DEFAULT_ADDR)) {
		if (probe_who_am_i(i2c1, VL53L0X_DEFAULT_ADDR, &slow) == 0) {
			mask |= BIT(6);
		}
	}

	return mask;
}

/* Returns true when the scan found the bus stuck. */
static bool check_i2c_health(void)
{
	int64_t now = k_uptime_get();
	bool stuck;

	if (CONFIG_APP_SENSOR_I2C_SCAN_INTERVAL_MS <= 0) {
		return false;
	}

	if (now - last_i2c_scan_ms < CONFIG_APP_SENSOR_I2C_SCAN_INTERVAL_MS) {
		return false;
	}
	last_i2c_scan_ms = now;

	uint8_t mask = i2c_scan_mask_raw(&stuck);
	if (stuck) {
		return true;
	}
	if ((mask & VL53L0X_EXPECTED_MASK) != VL53L0X_EXPECTED_MASK ||
	    (IS_ENABLED(CONFIG_APP_SENSOR_I2C_SCAN_DEFAULT_ADDR) &&
	     (mask & BIT(6)) != 0)) {
		LOG_WRN("VL53L0X I2C recovery requested: mask=0x%02x", mask);
		recovery_requested = true;
	}
	return false;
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

/* Does a failed sensor_sample_fetch() mean a stuck i2c1 bus (not one dead
 * device)? Errors that reach here through vl53l0x_enhanced (sample_fetch):
 * every failed i2c transfer is flattened to VL53L0X_ERROR_CONTROL_INTERFACE
 * and returned as -EIO (continuous mode); -EAGAIN = no new data;
 * -EINVAL = single-shot measurement failed (also a plain driver timeout,
 * not necessarily the bus); -ENOTSUP = lazy start failed. The driver never
 * returns -EBUSY/-ETIME from i2c_dw (i2c_dw_is_busy, timeout), so a fast bus
 * fault arrives as -EIO, indistinguishable from a NACK. -EBUSY/-ETIME are
 * still treated as a bus fault at once, for any driver that passes them up.
 *   - fast -EBUSY / -ETIME: bus fault.
 *   - slow (>= SENSOR_BUS_SLOW_MS) -EIO: suspected bus fault (i2c_dw "User
 *     Abort" burns ~100 ms per transfer). Wall-clock time also includes
 *     preemption by higher-priority threads, so one slow -EIO may be a fast
 *     NACK: the scan needs SENSOR_BUS_SLOW_CONFIRM consecutive ones.
 *   - fast -EIO: NACK from one dead device, per-sensor error.
 *   - everything else, however slow (-EINVAL, -ENOTSUP, -EAGAIN, ...):
 *     per-sensor error, so one slow driver-side timeout cannot invalidate
 *     the whole array. */
enum fetch_class {
	FETCH_SENSOR_ERROR, /* per-sensor error, not the bus */
	FETCH_BUS_FAULT,    /* certain: stop the scan now */
	FETCH_BUS_SLOW,     /* suspected: needs confirmation */
};

static enum fetch_class fetch_failure_class(int rc, int64_t elapsed_ms)
{
	if (rc == -EBUSY || rc == -ETIME) {
		return FETCH_BUS_FAULT;
	}
	if (rc == -EIO && elapsed_ms >= SENSOR_BUS_SLOW_MS) {
		return FETCH_BUS_SLOW;
	}
	return FETCH_SENSOR_ERROR;
}

/* Returns true when the fetch failed in a way that means a stuck bus; the
 * caller must then stop the scan instead of timing out on every sensor.
 * *slow_streak counts consecutive slow failures within one scan (any other
 * outcome resets it); the caller owns it and starts it at 0 per scan. Since
 * a slow failure costs ~100 ms of bus time, a scan holding operation_mutex
 * is bounded by ~SENSOR_BUS_SLOW_CONFIRM slow transfers (~200 ms), under
 * control's SENSOR_RECOVER_LOCK_CAP_MS. */
static bool poll_one(int i, int *slow_streak)
{
	struct sensor_sample_info *sample = &working.sample[i];
	if (!vl53_valid[i]) {
		distances[i] = 9999;
		recovery_requested = true;
		*slow_streak = 0;
		return false;
	}

	sample->attempts++;
	/* $FI:TOF=i,off: no fresh sample, as from an unresponsive device. */
	bool injected = fault_inject_tof_dead(i);
	int64_t t0 = k_uptime_get();
	int rc = injected ? -EIO : sensor_sample_fetch(vl53_devs[i]);
	if (rc != 0) {
		record_sample_failure(i, rc);
		/* -EAGAIN (no new data) or error: keep previous value */
		enum fetch_class cls = injected ? FETCH_SENSOR_ERROR :
			fetch_failure_class(rc, k_uptime_get() - t0);

		*slow_streak = cls == FETCH_BUS_SLOW ? *slow_streak + 1 : 0;
		return cls == FETCH_BUS_FAULT || *slow_streak >= SENSOR_BUS_SLOW_CONFIRM;
	}
	*slow_streak = 0;

	struct sensor_value val;
	rc = sensor_channel_get(vl53_devs[i], SENSOR_CHAN_DISTANCE, &val);
	if (rc != 0) {
		record_sample_failure(i, rc);
		return false;
	}

	struct sensor_value status;
	rc = sensor_channel_get(vl53_devs[i],
		(enum sensor_channel)SENSOR_CHAN_VL53L0X_RANGE_STATUS, &status);
	if (rc != 0) {
		record_sample_failure(i, rc);
		return false;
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
	return false;
}

/* Caller holds operation_mutex. A stuck bus means no sensor can be read, so
 * none is valid: published online drops to 0 (control stops the car) and the
 * control thread's array recovery restarts them once the bus answers again. */
static void mark_bus_dead(void)
{
	for (int i = 0; i < SENSOR_COUNT; i++) {
		vl53_valid[i] = false;
		distances[i] = 9999;
		vl53_oor_since_ms[i] = 0;
	}
	recalc_online_count();
	recovery_requested = true;
}

/* Caller holds operation_mutex (excludes every other i2c1 user: sensors.c is
 * the only one). Replaces the rest of a scan that hit a stuck bus;
 * rate-limited so a persistent fault cannot spin bus recovery. */
static void recover_bus_from_acquisition(void)
{
	int64_t now = k_uptime_get();

	if (now - last_bus_recovery_ms < SENSOR_BUS_RECOVER_MIN_INTERVAL_MS) {
		return;
	}
	last_bus_recovery_ms = now;
	int rc = i2c1_bus_recover(i2c1_speed_config());
	LOG_WRN("I2C1 stuck (slow transfer failure), bus recovery rc=%d", rc);
	dbg_ev("I2C_REC", "rc=%d", rc);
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
	bool bus_fault = false;
	int slow_streak = 0;
	for (int i = 0; i < SENSOR_COUNT && !bus_fault; i++)
		bus_fault = poll_one(i, &slow_streak);
	if (!bus_fault) {
		check_semantic_health();
		bus_fault = check_i2c_health();
	}
	if (bus_fault) {
		/* Do not hold operation_mutex across a dead bus (UMB-44). */
		mark_bus_dead();
		recover_bus_from_acquisition();
	}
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

#if CONFIG_DT_HAS_ST_VL53L0X_ENABLED
static bool bus_alive(const struct device *i2c1, uint8_t addr)
{
	bool slow;

	/* A dead device NACKs fast; only a slow failure means a stuck bus. */
	if (probe_who_am_i(i2c1, addr, &slow) == 0 || !slow) {
		return true;
	}
	/* One slow failure may be preemption, not the bus: confirm once (fed
	 * between, so the two probes cost two watchdog gaps of ~100 ms). */
	wdt_feed_from_control();
	return probe_who_am_i(i2c1, addr, &slow) == 0 || !slow;
}

/* Bus still dead after recovery: give the lock back instead of burning the
 * watchdog budget on restarts that cannot work. The back-off in
 * sensors_recover_all() spaces the retries; the array stays not-valid, so
 * published online is 0 and control keeps the car stopped. */
static bool abort_recovery_bus_dead(void)
{
	LOG_WRN("VL53L0X recovery aborted: I2C1 bus stuck");
	mark_bus_dead();
	return false;
}
#endif

/* Runs on the control thread for 1-2 s (6 restarts + settle passes, up to 3
 * attempts). Interim until UMB-5 moves recovery off the control thread: feed
 * the watchdog between steps. wdt_feed_from_control() refuses any other
 * thread, so this cannot hide a hang elsewhere.
 *
 * Longest gap between feeds per step (CONFIG_APP_WDT_TIMEOUT_MS = 500 ms;
 * a transfer on a dead bus fails after ~100 ms, i2c_dw "User Abort"):
 *   - bus recovery:    fed right before and after; <1 ms busy-wait plus
 *                      pinctrl/reset/configure calls.
 *   - restart step:    fed right before; bus_alive() probe <= ~100 ms (a slow
 *                      failure is confirmed by a second probe, fed between), then
 *                      sensor_attr_set(RESTART) fed right after. Inside
 *                      RESTART the driver feeds between its steps. On a bus
 *                      that dies after the probe it reads one register and
 *                      skips StopMeasurement (6 ignored writes, ~600 ms), so
 *                      the gap is the failing read ~100 ms, or the failing
 *                      init transfer after XSHUT/boot (~7 ms) ~100 ms: both
 *                      ~110 ms. Residual: a bus dying between that read and
 *                      StopMeasurement (fed right before) leaves up to ~600 ms
 *                      unfed; the probe right before makes this rare.
 *                      Healthy restart (calibration) is unchanged, unmeasured.
 *   - configure_continuous() after a successful RESTART: fed after each of
 *     its three attribute calls (bus proven alive by RESTART, so each is
 *     short; restart_one() logs cfg_ms to measure it).
 *   - settle pass:     fed after the 40 ms sleep and after each poll_one():
 *                      gap <= max(40 ms, one poll ~100 ms on a dead bus).
 *   - retry pause:     fed, then k_msleep(100): gap 100 ms.
 *   - lock wait:       fed every SENSOR_RECOVER_LOCK_SLICE_MS (50 ms).
 * The driver also calls restart_progress() (a feed) between the major steps
 * inside RESTART (DataInit, StaticInit, calibration, SPAD management, limit/
 * timing/VCSEL setup), and stops its setup chains at the first failed transfer. */
static bool recover_all_locked(void)
{
#if CONFIG_DT_HAS_ST_VL53L0X_ENABLED
	recovery_requested = false;

	const struct device *i2c1 = DEVICE_DT_GET(DT_NODELABEL(i2c1));
	wdt_feed_from_control();
	int bus_rc = i2c1_bus_recover(i2c1_speed_config());
	wdt_feed_from_control();
	if (bus_rc != 0) {
		LOG_WRN("I2C1 bus recovery failed: %d", bus_rc);
	}

	for (int attempt = 0; attempt < 3; attempt++) {
		bool ok = true;

		for (int i = 0; i < SENSOR_COUNT; i++) {
			distances[i] = 9999;
			vl53_oor_since_ms[i] = 0;
			wdt_feed_from_control();
			/* Even with the driver's early out, a restart on a stuck
			 * bus costs ~200 ms. Probe first. */
			if (!bus_alive(i2c1, vl53_i2c_addrs[i])) {
				return abort_recovery_bus_dead();
			}
			if (!restart_one(i, "array_recovery", true)) {
				ok = false;
			}
			wdt_feed_from_control();
		}

		for (int pass = 0; pass < 3; pass++) {
			bool bus_fault = false;
			int slow_streak = 0;

			k_msleep(40);
			wdt_feed_from_control();
			for (int i = 0; i < SENSOR_COUNT && !bus_fault; i++) {
				bus_fault = poll_one(i, &slow_streak);
				wdt_feed_from_control();
			}
			if (bus_fault) {
				return abort_recovery_bus_dead();
			}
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

/* Control thread: never wait unbounded behind a scan (it feeds the watchdog).
 * Slices of SENSOR_RECOVER_LOCK_SLICE_MS, a feed between each, capped. */
static bool lock_operation_for_recovery(void)
{
	for (int waited = 0; waited < SENSOR_RECOVER_LOCK_CAP_MS;
	     waited += SENSOR_RECOVER_LOCK_SLICE_MS) {
		if (k_mutex_lock(&operation_mutex,
				 K_MSEC(SENSOR_RECOVER_LOCK_SLICE_MS)) == 0) {
			return true;
		}
		wdt_feed_from_control();
	}
	return false;
}

static void recovery_backoff_update(bool ok)
{
	k_mutex_lock(&snapshot_mutex, K_FOREVER);
	if (ok) {
		recovery_backoff_ms = 0;
		recovery_retry_at_ms = 0;
	} else {
		recovery_backoff_ms = recovery_backoff_ms == 0 ?
			SENSOR_RECOVER_BACKOFF_MIN_MS :
			MIN(recovery_backoff_ms * 2, SENSOR_RECOVER_BACKOFF_MAX_MS);
		recovery_retry_at_ms = k_uptime_get() + recovery_backoff_ms;
	}
	k_mutex_unlock(&snapshot_mutex);
}

/* Lock timeout: retry at the base interval; the failure streak is untouched. */
static void recovery_defer_base(void)
{
	k_mutex_lock(&snapshot_mutex, K_FOREVER);
	recovery_retry_at_ms = k_uptime_get() + SENSOR_RECOVER_BACKOFF_MIN_MS;
	k_mutex_unlock(&snapshot_mutex);
}

bool sensors_recovery_backoff(void)
{
	k_mutex_lock(&snapshot_mutex, K_FOREVER);
	bool waiting = k_uptime_get() < recovery_retry_at_ms;
	k_mutex_unlock(&snapshot_mutex);
	return waiting;
}

bool sensors_recover_all(void)
{
	if (!lock_operation_for_recovery()) {
		LOG_WRN("VL53L0X recovery deferred: operation_mutex busy for %d ms",
			SENSOR_RECOVER_LOCK_CAP_MS);
		/* The bus may be healthy: retry at the base interval, no growth. */
		recovery_defer_base();
		return false;
	}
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
	recovery_backoff_update(ok);
	return ok;
}

uint32_t sensors_restart_count(void)
{
	k_mutex_lock(&snapshot_mutex, K_FOREVER);
	uint32_t count = published.restarts;
	k_mutex_unlock(&snapshot_mutex);
	return count;
}

int sensors_i2c_scan(uint8_t *mask)
{
#if CONFIG_DT_HAS_ST_VL53L0X_ENABLED
	bool stuck;

	k_mutex_lock(&operation_mutex, K_FOREVER);
	*mask = i2c_scan_mask_raw(&stuck);
	k_mutex_unlock(&operation_mutex);
	return stuck ? -EBUSY : 0;
#else
	*mask = 0;
	return 0;
#endif
}

uint8_t sensors_i2c_scan_mask(void)
{
	uint8_t mask;

	(void)sensors_i2c_scan(&mask);
	return mask;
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
