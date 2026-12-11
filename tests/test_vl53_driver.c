/* modules/vl53l0x_enhanced driver (UMB-44): the real driver source against a
 * fake ST API. Each fake API call advances fake time by a configurable cost,
 * and "dies" (fails slowly, like i2c_dw "User Abort") after N calls. */
#include <fake_zephyr.h>
#pragma GCC diagnostic ignored "-Wunused-parameter" /* driver callbacks + API fakes */

/* The real vl53l0x_platform.h needs the ST HAL headers: skip it (the types
 * come from fakes/vl53drv/vl53l0x_api.h). */
#define ZEPHYR_DRIVERS_SENSOR_VL53L0X_VL53L0X_PLATFORM_H_
#define __ASSERT_NO_MSG(x) ((void)0)
#define SENSOR_CHAN_ALL 201
#define SENSOR_CHAN_PROX 200
#define K_USEC(us) 1
#define k_sleep(t) k_msleep(t)
#define GPIO_OUTPUT_ACTIVE 1
#define CONFIG_SENSOR_LOG_LEVEL 0
#define CONFIG_VL53L0X_ENHANCED_PROXIMITY_THRESHOLD 300
struct i2c_dt_spec {
	const struct device *bus;
	uint16_t addr;
};
struct sensor_driver_api {
	int (*sample_fetch)(const struct device *, enum sensor_channel);
	int (*channel_get)(const struct device *, enum sensor_channel, struct sensor_value *);
	int (*attr_set)(const struct device *, enum sensor_channel, enum sensor_attribute,
			const struct sensor_value *);
	int (*attr_get)(const struct device *, enum sensor_channel, enum sensor_attribute,
			struct sensor_value *);
};
#define DEVICE_API(t, n) const struct t##_driver_api n
#define I2C_DT_SPEC_INST_GET(i) {0, 0}
#define GPIO_DT_SPEC_INST_GET_OR(i, p, d) d
#define SENSOR_DEVICE_DT_INST_DEFINE(...)
#define DT_INST_FOREACH_STATUS_OKAY(fn)
#include "../modules/vl53l0x_enhanced/drivers/sensor/vl53l0x/vl53l0x_enhanced.c"

/* ─── Fake ST API ─────────────────────────────────────────────────────────── */
enum op { OP_RD, OP_DATA, OP_STATIC, OP_CAL, OP_SPAD, OP_OTHER, OP_HOOK = -1 };
static int calls;              /* API calls issued (one or more I2C transfers each) */
static int fail_after = -1;    /* calls beyond this one fail slowly; -1: never */
static int fail_ms = 100;
static int step_ms[8] = { [OP_RD] = 5, [OP_DATA] = 30, [OP_STATIC] = 70, [OP_CAL] = 60,
			  [OP_SPAD] = 140, [OP_OTHER] = 10 };
static int trace[64], trace_n;
static void trace_add(int id)
{
	assert(trace_n < (int)ARRAY_SIZE(trace));
	trace[trace_n++] = id;
}
static VL53L0X_Error api(enum op op)
{
	calls++;
	trace_add(op);
	if (fail_after >= 0 && calls > fail_after) {
		fake_now_ms += fail_ms;
		return VL53L0X_ERROR_CONTROL_INTERFACE;
	}
	fake_now_ms += step_ms[op];
	return 0;
}
#define API(name, op, params) VL53L0X_Error name params { return api(op); }
API(VL53L0X_DataInit, OP_DATA, (VL53L0X_DEV d))
API(VL53L0X_StaticInit, OP_STATIC, (VL53L0X_DEV d))
API(VL53L0X_PerformRefCalibration, OP_CAL, (VL53L0X_DEV d, uint8_t *a, uint8_t *b))
API(VL53L0X_PerformRefSpadManagement, OP_SPAD, (VL53L0X_DEV d, uint32_t *a, uint8_t *b))
API(VL53L0X_SetDeviceMode, OP_OTHER, (VL53L0X_DEV d, VL53L0X_DeviceModes m))
API(VL53L0X_SetDeviceAddress, OP_OTHER, (VL53L0X_DEV d, uint8_t a))
API(VL53L0X_SetLimitCheckEnable, OP_OTHER, (VL53L0X_DEV d, uint16_t i, uint8_t e))
API(VL53L0X_SetLimitCheckValue, OP_OTHER, (VL53L0X_DEV d, uint16_t i, FixPoint1616_t v))
API(VL53L0X_GetLimitCheckValue, OP_OTHER, (VL53L0X_DEV d, uint16_t i, FixPoint1616_t *v))
API(VL53L0X_SetMeasurementTimingBudgetMicroSeconds, OP_OTHER, (VL53L0X_DEV d, uint32_t v))
API(VL53L0X_GetMeasurementTimingBudgetMicroSeconds, OP_OTHER, (VL53L0X_DEV d, uint32_t *v))
API(VL53L0X_SetVcselPulsePeriod, OP_OTHER, (VL53L0X_DEV d, uint8_t t, uint8_t p))
API(VL53L0X_GetVcselPulsePeriod, OP_OTHER, (VL53L0X_DEV d, uint8_t t, uint8_t *p))
API(VL53L0X_SetInterMeasurementPeriodMilliSeconds, OP_OTHER, (VL53L0X_DEV d, uint32_t v))
API(VL53L0X_GetInterMeasurementPeriodMilliSeconds, OP_OTHER, (VL53L0X_DEV d, uint32_t *v))
API(VL53L0X_SetOffsetCalibrationDataMicroMeter, OP_OTHER, (VL53L0X_DEV d, int32_t v))
API(VL53L0X_GetOffsetCalibrationDataMicroMeter, OP_OTHER, (VL53L0X_DEV d, int32_t *v))
API(VL53L0X_SetXTalkCompensationRateMegaCps, OP_OTHER, (VL53L0X_DEV d, FixPoint1616_t v))
API(VL53L0X_GetXTalkCompensationRateMegaCps, OP_OTHER, (VL53L0X_DEV d, FixPoint1616_t *v))
API(VL53L0X_StartMeasurement, OP_OTHER, (VL53L0X_DEV d))
API(VL53L0X_StopMeasurement, OP_OTHER, (VL53L0X_DEV d))
API(VL53L0X_PerformSingleRangingMeasurement, OP_OTHER,
    (VL53L0X_DEV d, VL53L0X_RangingMeasurementData_t *r))
API(VL53L0X_GetMeasurementDataReady, OP_OTHER, (VL53L0X_DEV d, uint8_t *r))
API(VL53L0X_GetRangingMeasurementData, OP_OTHER, (VL53L0X_DEV d, VL53L0X_RangingMeasurementData_t *r))
API(VL53L0X_ClearInterruptMask, OP_OTHER, (VL53L0X_DEV d, uint32_t m))
VL53L0X_Error VL53L0X_RdWord(VL53L0X_DEV d, uint8_t reg, uint16_t *v)
{
	*v = VL53L0X_CHIP_ID;
	return api(OP_RD);
}

/* ─── Fixture ─────────────────────────────────────────────────────────────── */
static struct vl53l0x_enh_config cfg = { .i2c = { &fake_devices[7], 0x30 },
					 .xshut = { &fake_devices[0], 6 } };
static struct vl53l0x_enh_data data;
static struct device dev = { .id = 0, .name = "tof0", .config = &cfg, .data = &data };

static int hook_calls;
static int64_t hook_last, hook_gap_max;
static void hook(void)
{
	hook_calls++;
	trace_add(OP_HOOK);
	hook_gap_max = MAX(hook_gap_max, fake_now_ms - hook_last);
	hook_last = fake_now_ms;
}
static void reset(bool with_hook)
{
	memset(&data, 0, sizeof(data));
	calls = trace_n = hook_calls = 0;
	fail_after = -1;
	hook_gap_max = 0;
	fake_now_ms = 1000;
	hook_last = fake_now_ms;
	vl53l0x_enh_set_progress_cb(with_hook ? hook : NULL);
}
static int attr_set(int attr, int val1)
{
	struct sensor_value v = { .val1 = val1 };

	return vl53l0x_enh_api.attr_set(&dev, SENSOR_CHAN_DISTANCE, (enum sensor_attribute)attr, &v);
}
static int restart(void)
{
	return attr_set(SENSOR_ATTR_VL53L0X_RESTART, 0);
}
static int trace_pos(int op, int from)
{
	for (int i = from; i < trace_n; i++)
		if (trace[i] == op)
			return i;
	return -1;
}

/* The hook runs between the major restart steps; the longest stretch without
 * it stays near the slowest single step instead of the whole restart. */
static void hook_between_steps_case(void)
{
	reset(true);
	int64_t t0 = fake_now_ms;
	assert(restart() == 0 && data.started);
	int64_t total = fake_now_ms - t0;
	/* DataInit, StaticInit, RefCal and RefSpad are each followed by a hook call. */
	int pos = 0;
	static const int major[] = { OP_DATA, OP_STATIC, OP_CAL, OP_SPAD };
	for (unsigned i = 0; i < ARRAY_SIZE(major); i++) {
		pos = trace_pos(major[i], pos);
		assert(pos >= 0 && pos + 1 < trace_n && trace[pos + 1] == OP_HOOK);
	}
	assert(hook_calls >= 8);
	/* Fed before the XSHUT release is not the driver's job: sensors.c feeds
	 * right before RESTART, so only the gap inside the driver counts. */
	int64_t tail = fake_now_ms - hook_last;
	assert(total > 300);
	assert(hook_gap_max <= step_ms[OP_SPAD] + 12 && tail <= step_ms[OP_OTHER] + 2);
}
/* No callback: the module works without the app. The lazy start from
 * sample_fetch() (acquisition thread) never reports progress either. */
static void hook_optional_case(void)
{
	reset(false);
	assert(restart() == 0 && data.started && hook_calls == 0);
	reset(true);
	assert(vl53l0x_enh_api.sample_fetch(&dev, SENSOR_CHAN_DISTANCE) == 0);
	assert(data.started && hook_calls == 0);
	/* A dead-bus restart still reports progress, never faster than failing. */
	reset(true);
	fail_after = 1; /* chip id read ok, DataInit fails */
	assert(restart() != 0 && !data.started);
	assert(hook_calls == 2); /* after the chip-id read and after the failed DataInit */
}
/* Running continuous measurement: StopMeasurement is fed right before, and
 * skipped when the probe read fails (its 6 ignored writes cost ~600 ms). */
static void stop_measurement_case(void)
{
	reset(true);
	data.continuous_running = true;
	assert(restart() == 0 && !data.continuous_running);
	assert(trace[0] == OP_RD && trace[1] == OP_HOOK && trace[2] == OP_OTHER);
	reset(true);
	data.continuous_running = true;
	fail_after = 0; /* the probe read fails */
	assert(restart() != 0 && !data.started);
	assert(calls == 2 && !data.continuous_running); /* probe + the chip-id read, no stop */
	assert(trace[0] == OP_RD && trace[1] == OP_RD);
	assert(hook_calls == 0);
}
/* A dying bus costs ~100 ms per failed call: every chain stops at the first
 * failure instead of issuing the rest. Calls after the failing one: none. */
static void stop_on_first_failure_case(void)
{
	/* restart(): RdWord, DataInit, StaticInit, RefCal, RefSpad, SetDeviceMode,
	 * LimitCheckEnable x2, LimitCheckValue x2, Budget, Vcsel x2 = 13 calls. */
	reset(false);
	assert(restart() == 0 && calls == 13);
	static const struct { int ok_calls, total; } cases[] = {
		{ 6, 7 },  /* first LimitCheckEnable fails: the second is not issued */
		{ 7, 8 },  /* second LimitCheckEnable fails */
		{ 8, 9 },  /* first of the default-config chain fails: 4 more not issued */
		{ 9, 10 }, { 10, 11 }, { 11, 12 }, { 12, 13 },
	};
	for (unsigned i = 0; i < ARRAY_SIZE(cases); i++) {
		reset(false);
		fail_after = cases[i].ok_calls;
		int64_t t0 = fake_now_ms;
		assert(restart() == -EIO && !data.started);
		assert(calls == cases[i].total);
		if (cases[i].ok_calls < 12) /* no 100 ms burned after the failure */
			assert(fake_now_ms - t0 <= 5 + 5 + 30 + 70 + 60 + 140 + 6 * 10 + 100 + 5);
	}
	/* Profile chains: 5 / 3 / 3 calls when healthy, one when the first fails. */
	static const struct { int profile, healthy; } profiles[] = {
		{ VL53L0X_PROFILE_DEFAULT, 5 }, { VL53L0X_PROFILE_LONG_RANGE, 5 },
		{ VL53L0X_PROFILE_HIGH_SPEED, 3 }, { VL53L0X_PROFILE_HIGH_ACCURACY, 3 },
	};
	for (unsigned i = 0; i < ARRAY_SIZE(profiles); i++) {
		reset(false);
		assert(restart() == 0);
		calls = 0;
		assert(attr_set(SENSOR_ATTR_VL53L0X_PROFILE, profiles[i].profile) == 0);
		assert(calls == profiles[i].healthy);
		for (int ok = 0; ok < profiles[i].healthy; ok++) {
			calls = 0;
			fail_after = ok;
			assert(attr_set(SENSOR_ATTR_VL53L0X_PROFILE, profiles[i].profile) == -EIO);
			assert(calls == ok + 1); /* stops at the failing call */
			fail_after = -1;
		}
	}
	/* A running continuous measurement is stopped first (one more call). */
	reset(false);
	assert(restart() == 0);
	assert(attr_set(SENSOR_ATTR_VL53L0X_MODE, VL53L0X_MODE_CONTINUOUS) == 0);
	calls = 0;
	fail_after = 1; /* StopMeasurement ok, first budget call fails */
	assert(attr_set(SENSOR_ATTR_VL53L0X_PROFILE, VL53L0X_PROFILE_HIGH_SPEED) == -EIO);
	assert(calls == 2);
}

int main(void)
{
	(void)vl53l0x_enh_init;
	hook_between_steps_case();
	hook_optional_case();
	stop_measurement_case();
	stop_on_first_failure_case();
	puts("PASS vl53l0x_enhanced driver: progress hook between restart steps, optional hook, "
	     "setup/profile chains stop at first failure");
}
