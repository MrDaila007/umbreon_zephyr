#include <fake_zephyr.h>
#include "../src/imu.c"
#include "../src/tachometer.c"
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
	fetch_error = -EIO;
	sample(180);
	fetch_error = 0;
	sample(220);
	assert(heading == before);
	sample(260);
	assert(heading > before);
	before = heading;
	channel_error = -EIO;
	sample(300);
	channel_error = 0;
	sample(340);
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
	tach_cases();
	pthread_t w,r;
	pthread_create(&w,NULL,imu_writer,NULL);pthread_create(&r,NULL,imu_reader,NULL);
	pthread_join(w,NULL);pthread_join(r,NULL);
	puts("PASS production IMU sample failures and tachometer aging, spike fallback, stale "
	     "pulses, cycle wrap");
}
