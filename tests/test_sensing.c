#include <fake_zephyr.h>
#include "../src/imu.c"
#include "../src/tachometer.c"
#include "../src/debug_trace.c"
/* Captures $EV lines from the real debug trace module. */
static char tx_log[4096];
static size_t tx_len;
static void clear_log(void)
{
	tx_len = 0;
	tx_log[0] = '\0';
}
void wifi_cmd_send(const char *s)
{
	size_t n = strlen(s);
	assert(tx_len + n < sizeof(tx_log));
	memcpy(tx_log + tx_len, s, n + 1);
	tx_len += n;
}
static int count_of(const char *needle)
{
	int n = 0;
	for (const char *p = strstr(tx_log, needle); p; p = strstr(p + 1, needle))
		n++;
	return n;
}
static struct car_settings config;
static int fetch_error, channel_error;
void settings_get_copy(struct car_settings *out)
{
	*out = config;
}
int sensor_sample_fetch(const struct device *d)
{
	ARG_UNUSED(d);
	return fetch_error;
}
int sensor_channel_get(const struct device *d, enum sensor_channel c, struct sensor_value *v)
{
	ARG_UNUSED(d);
	ARG_UNUSED(c);
	for (int i = 0; i < (c == SENSOR_CHAN_ACCEL_XYZ ? 3 : 1); i++) {
		v[i].val1 = 1;
		v[i].val2 = 0;
	}
	return channel_error;
}
static void sample(int64_t now)
{
	fake_now_ms = now;
	imu_update();
}
static void imu_cases(void)
{
	config.imu_rotate = false;
	imu_init();
	sample(100);
	assert(heading == 0);
	sample(140);
	assert(heading > 0);
	float before = heading;
	clear_log();
	fetch_error = -EIO;
	sample(180);
	sample(200); /* still failing: no repeated event */
	assert(count_of(",IMU,state=fail,rc=-5\n") == 1 && count_of("$EV:") == 1);
	fetch_error = 0;
	sample(220);
	assert(count_of(",IMU,state=ok\n") == 1 && count_of("$EV:") == 2);
	assert(heading == before);
	sample(260);
	assert(heading > before);
	before = heading;
	clear_log();
	channel_error = -EIO;
	sample(300);
	channel_error = 0;
	sample(340);
	assert(strstr(tx_log, ",IMU,state=fail,rc=-5\n") && count_of(",IMU,state=ok\n") == 1);
	assert(heading == before);
	sample(380);
	assert(heading > before);
	imu_reset_heading();
	sample(420);
	assert(heading == 0);
}
static void tach_cases(void)
{
	fake_now_ms = 1000;
	fake_cycles = 150000000;
	taho_reset();
	atomic_set(&taho_interval, 1000);
	atomic_set(&taho_last_cyc, k_cycle_get_32());
	assert(taho_get_instant_speed() == 0); /* implausible spike falls back to filtered rest */
	fake_cycles += 15000000;
	assert(taho_get_instant_speed() > 0.94f && taho_get_instant_speed() < 0.95f);
	fake_cycles += 60000150;
	assert(taho_get_instant_speed() == 0); /* >500ms stale */
	atomic_set(&taho_interval, 100000);
	atomic_set(&taho_last_cyc, (int32_t)(UINT32_MAX - 7500000));
	fake_cycles = 7499999;
	assert(taho_get_instant_speed() > 0.94f && taho_get_instant_speed() < 0.95f);
	assert(cyc_delta_us(UINT32_MAX - 7500000, 7499999) == 100000);
	atomic_set(&taho_interval, 0);
	assert(taho_get_instant_speed() == 0);
	taho_set_glitch_filter_us(500);
	taho_reset();
	uint32_t initial = k_cycle_get_32();
	fake_cycles = initial + 499 * 150;
	tach_isr(NULL, NULL, 0);
	assert(taho_get_count() == 0);
	fake_cycles = initial + 500 * 150;
	tach_isr(NULL, NULL, 0);
	assert(taho_get_count() == 1);
}
/* UMB-3: calibration must not hold imu_mutex across its sleeps, otherwise
 * the control thread's imu_update() stalls for ~1.2 s (watchdog 500 ms). */
static int cal_sleeps, cal_sleeps_locked;
static void *try_imu_lock(void *unused)
{
	ARG_UNUSED(unused);
	if (pthread_mutex_trylock(&imu_mutex.native) != 0)
		return (void *)1;
	pthread_mutex_unlock(&imu_mutex.native);
	return NULL;
}
static void cal_sleep_probe(int64_t ms)
{
	pthread_t t;
	void *locked;
	cal_sleeps++;
	pthread_create(&t, NULL, try_imu_lock, NULL);
	pthread_join(t, &locked);
	if (locked)
		cal_sleeps_locked++;
	fake_now_ms += ms;
}
static void calibration_cases(void)
{
	imu_init();
	fetch_error = 0;
	channel_error = 0;
	fake_sleep_hook = cal_sleep_probe;
	imu_calibrate();
	assert(cal_sleeps == CAL_SAMPLES && cal_sleeps_locked == 0);
	/* 1 rad/s from the fake channel -> bias in deg/s, swapped in at the end. */
	assert(fabsf(imu_get_gyro_bias() - 57.29578f) < 0.01f);
	cal_sleeps = 0;
	imu_calibrate_accel();
	assert(cal_sleeps == CAL_SAMPLES && cal_sleeps_locked == 0);
	float x, y, z;
	imu_get_accel_bias(&x, &y, &z);
	assert(x == 1.0f && y == 1.0f && z == 1.0f);
	/* All samples failing leaves the previous bias untouched. */
	fetch_error = -EIO;
	imu_calibrate();
	assert(fabsf(imu_get_gyro_bias() - 57.29578f) < 0.01f);
	fetch_error = 0;
	fake_sleep_hook = NULL;
	gyro_bias = 0.0f;
}
static void *imu_writer(void *unused)
{
 ARG_UNUSED(unused);
 for (int i=0;i<1000;i++) { fake_now_ms += 40; imu_update(); }
 return NULL;
}
static void *imu_reader(void *unused)
{
 ARG_UNUSED(unused);
 for (int i=0;i<1000;i++) { assert(isfinite(imu_get_heading())); assert(isfinite(imu_get_yaw_rate())); }
 return NULL;
}
int main(void)
{
	settings_defaults(&config);
	imu_cases();
	calibration_cases();
	tach_cases();
	pthread_t w,r;
	pthread_create(&w,NULL,imu_writer,NULL);pthread_create(&r,NULL,imu_reader,NULL);
	pthread_join(w,NULL);pthread_join(r,NULL);
	puts("PASS production IMU sample failures, unlocked calibration sleeps and tachometer aging, spike fallback, stale "
	     "pulses, cycle wrap");
}
