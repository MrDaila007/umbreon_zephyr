#define CONFIG_APP_FAULT_INJECTION 1
#include <fake_zephyr.h>
#include <sched.h>
#include <setjmp.h>
#include <stdarg.h>
#include "../src/sensors.c"
#include "../src/debug_trace.c"
#include "../src/fault_inject.c"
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
void wifi_cmd_printf(const char *fmt, ...)
{
	char buf[256];
	va_list ap;
	va_start(ap, fmt);
	vsnprintf(buf, sizeof(buf), fmt, ap);
	va_end(ap);
	wifi_cmd_send(buf);
}
bool control_is_idle(void)
{
	return true;
}
bool tests_is_active(void)
{
	return false;
}
static int count_of(const char *needle)
{
	int n = 0;
	for (const char *p = strstr(tx_log, needle); p; p = strstr(p + 1, needle))
		n++;
	return n;
}
static _Atomic int driver_calls, last_fetch = -1;
static _Atomic bool hold_recovery, in_recovery, release_recovery;
static int fetch_result[6], channel_result[6], status_result[6];
static int optical_status[6], profile_result, budget_result;
static int mode_sets;
static uint32_t fetch_us;
static int fetch_ms;
static jmp_buf worker_done;
static int worker_sleeps;
static void enter(void)
{
	assert(atomic_fetch_add(&driver_calls, 1) == 0);
	sched_yield();
}
static void leave(void)
{
	assert(atomic_fetch_sub(&driver_calls, 1) == 1);
}
int sensor_sample_fetch(const struct device *d)
{
	enter();
	last_fetch = d->id;
	atomic_fetch_add(&fake_cycles, fetch_us * 150);
	atomic_fetch_add(&fake_now_ms, fetch_ms);
	leave();
	return fetch_result[d->id];
}
int sensor_channel_get(const struct device *d, enum sensor_channel c, struct sensor_value *v)
{
	enter();
	assert(last_fetch == d->id);
	int rc = channel_result[d->id];
	v->val1 = 0;
	v->val2 = (d->id + 1) * 100000;
	if ((int)c == SENSOR_CHAN_VL53L0X_RANGE_STATUS) {
		rc = status_result[d->id];
		v->val1 = optical_status[d->id];
		v->val2 = 0;
	}
	leave();
	return rc;
}
int sensor_attr_set(const struct device *d, enum sensor_channel c, enum sensor_attribute a,
		    const struct sensor_value *v)
{
	ARG_UNUSED(d);
	ARG_UNUSED(c);
	ARG_UNUSED(v);
	enter();
	last_fetch = -1;
	int rc = 0;
	if ((int)a == SENSOR_ATTR_VL53L0X_PROFILE)
		rc = profile_result;
	if ((int)a == SENSOR_ATTR_VL53L0X_MODE)
		mode_sets++;
	leave();
	return rc;
}
int sensor_attr_get(const struct device *d, enum sensor_channel c, enum sensor_attribute a,
		    struct sensor_value *v)
{
	ARG_UNUSED(d);
	ARG_UNUSED(c);
	assert((int)a == SENSOR_ATTR_VL53L0X_TIMING_BUDGET);
	enter();
	v->val1 = 20000;
	v->val2 = 0;
	leave();
	return budget_result;
}
int i2c_recover_bus(const struct device *d)
{
	ARG_UNUSED(d);
	enter();
	if (hold_recovery) {
		in_recovery = true;
		while (!release_recovery)
			sched_yield();
	}
	leave();
	return 0;
}
int i2c_write_read(const struct device *d, uint16_t a, const void *tx, size_t n, void *rx, size_t m)
{
	ARG_UNUSED(d);
	ARG_UNUSED(a);
	ARG_UNUSED(tx);
	ARG_UNUSED(n);
	enter();
	memset(rx, 0, m);
	leave();
	return 0;
}
bool wdt_feed_from_control(void)
{
	return true;
}
static void *poller(void *unused)
{
	ARG_UNUSED(unused);
	for (int i = 0; i < 400; i++) {
		int s[6];
		acquire_once();
		sensors_get_distances(s);
		for (int j = 0; j < 6; j++)
			assert(s[j] == (j + 1) * 100);
	}
	return NULL;
}
static void *second_poller(void *unused)
{
	ARG_UNUSED(unused);
	for (int i = 0; i < 400; i++) {
		int s[6];
		acquire_once();
		sensors_get_distances(s);
		assert(s[2] == 300);
	}
	return NULL;
}
static void *recoverer(void *unused)
{
	ARG_UNUSED(unused);
	for (int i = 0; i < 10; i++)
		assert(sensors_recover_all());
	return NULL;
}
static void *reader(void *unused)
{
	ARG_UNUSED(unused);
	for (int i = 0; i < 5000; i++) {
		int s[6];
		sensors_get_distances(s);
		for (int j = 0; j < 6; j++)
			assert(s[j] == (j + 1) * 100);
		struct sensors_snapshot view;
		sensors_get_snapshot(&view);
		for (int j = 0; j < 6; j++) {
			assert(view.distances[j] == (j + 1) * 100);
			assert(!view.sample[j].available || view.sample[j].sequence > 0);
			assert(!view.recovering || !view.sample[j].available);
		}
		assert(sensors_online_count() == 6);
		(void)sensors_restart_count();
		(void)sensors_recovery_needed();
	}
	return NULL;
}
static void *scanner(void *unused)
{
	ARG_UNUSED(unused);
	for (int i = 0; i < 100; i++)
		assert(sensors_i2c_scan_mask() == 0x7f);
	return NULL;
}
/* UMB-26 $FI:TOF: the injected sensor looks dead to the production read
 * and restart paths, so the existing error/recovery/offline logic reacts. */
static void fault_inject_tof_case(void)
{
	fake_now_ms = 100000;
	assert(sensors_recover_all() && sensors_online_count() == 6);
	clear_log();
	fault_inject_cmd(":TOF=2,off");
	assert(strstr(tx_log, "$ACK\n") && strstr(tx_log, ",FI,tof2=off\n"));
	struct sensors_snapshot before, after;
	sensors_get_snapshot(&before);
	for (int i = 0; i < 8; i++) {
		fake_now_ms += 10;
		acquire_once();
	}
	sensors_get_snapshot(&after);
	assert(after.sample[2].errors == before.sample[2].errors + 8);
	assert(after.sample[2].sequence == before.sample[2].sequence);
	assert(after.sample[1].sequence == before.sample[1].sequence + 8);
	assert(after.recovery && sensors_recovery_needed());
	/* Restart fails like a dead device: offline, sentinel distance. */
	clear_log();
	assert(!sensors_recover_all());
	assert(sensors_online_count() == 5 && count_of(",SNS_OFF,idx=2\n") == 1);
	int d[SENSOR_COUNT];
	sensors_get_distances(d);
	assert(d[2] == 9999 && d[1] == 200);
	assert(sensors_recovery_needed());
	/* Clearing the injection lets the ordinary recovery bring it back. */
	clear_log();
	fault_inject_cmd(":CLR");
	assert(sensors_recover_all() && sensors_online_count() == 6);
	assert(count_of(",SNS_ON,idx=2\n") == 1);
}
static void worker_sleep(int64_t ms)
{
	assert(ms == MAX(1, CONFIG_APP_SENSOR_POLL_INTERVAL_MS - 6));
	atomic_fetch_add(&fake_now_ms, ms);
	if (++worker_sleeps == 3)
		longjmp(worker_done, 1);
}

static void test_acquisition(void)
{
	sensors_init();
	assert(acquisition_thread_data.priority == 3);
	assert(acquisition_thread_data.stack == 2048);
	struct sensors_snapshot a, b;
	sensors_get_snapshot(&a);
	assert(!a.sample[0].available && a.scans == 0);
	assert(a.sample[0].timing_budget_us == 20000);
	fetch_us = 1000;
	fake_cycles = UINT32_MAX - 300000; /* cross cycle wrap inside one scan */
	fake_now_ms = 100;
	acquire_once();
	sensors_get_snapshot(&a);
	assert(a.scans == 1 && a.last_scan_us == 6000);
	assert(a.min_scan_us == 6000 && a.max_scan_us == 6000);
	assert(a.scan_hist[4] == 1 && a.total_scan_us == 6000);
	assert(a.sample[0].sequence == 1 && a.sample[0].last_read_ms == 100);
	assert(a.sample[0].available && a.sample[0].attempts == 1);
	fetch_result[0] = -EAGAIN;
	fetch_result[1] = -EIO;
	channel_result[2] = -EIO;
	optical_status[3] = 2;
	status_result[4] = -EIO;
	fake_now_ms = 110;
	acquire_once();
	sensors_get_snapshot(&b);
	assert(b.sample[0].sequence == 1 && b.sample[0].last_read_ms == 100);
	assert(b.sample[0].not_ready == 1 && b.sample[0].errors == 0);
	assert(b.sample[1].sequence == 1 && b.sample[1].errors == 1);
	assert(b.sample[2].sequence == 1 && b.sample[2].errors == 1);
	assert(b.sample[3].sequence == 2 && b.sample[3].invalid_range == 1);
	assert(b.sample[3].range_status == 2 && b.distances[3] == 400);
	assert(b.sample[4].sequence == 1 && b.sample[4].errors == 1);
	assert(b.sample[5].sequence == 2 && b.sample[5].last_read_ms == 110);
	/* A stopped worker is detected by control without another driver operation. */
	fake_now_ms = 1611;
	assert(sensors_recovery_needed());
	fake_now_ms = 110;
	assert(!sensors_recovery_needed());
	/* Copy stays stable, including counters and freshness metadata. */
	assert(a.scans == 1 && a.sample[5].sequence == 1);
	fake_now_ms = 1601;
	acquire_once();
	assert(sensors_recovery_needed());
	memset(fetch_result, 0, sizeof(fetch_result));
	memset(channel_result, 0, sizeof(channel_result));
	memset(status_result, 0, sizeof(status_result));
	memset(optical_status, 0, sizeof(optical_status));
	fetch_us = 2000;
	acquire_once();
	sensors_get_snapshot(&b);
	assert(b.last_scan_us == 12000 && b.max_scan_us == 12000);
	assert(b.overruns >= 1 && b.scan_hist[5] == 1);
	assert(acquisition_delay_ms(100, 100) == CONFIG_APP_SENSOR_POLL_INTERVAL_MS);
	assert(acquisition_delay_ms(100, 1100) == 1);
	assert(acquisition_delay_ms(100, 100 + CONFIG_APP_SENSOR_POLL_INTERVAL_MS) == 1);
	/* Profile/budget failures must not silently start default-profile ranging. */
	int modes = mode_sets;
	profile_result = -EIO;
	assert(configure_continuous(0) == -EIO && mode_sets == modes);
	sensors_init();
	assert(sensors_online_count() == 0);
	/* Even before the worker runs, a physical array init failure is visible. */
	assert(sensors_recovery_needed());
	/* Per-sensor online transitions: once per change, none when unchanged. */
	profile_result = 0;
	clear_log();
	assert(sensors_recover_all());
	for (int i = 0; i < SENSOR_COUNT; i++) {
		char want[32];
		snprintf(want, sizeof(want), ",SNS_ON,idx=%d\n", i);
		assert(count_of(want) == 1);
	}
	assert(count_of("SNS_OFF") == 0);
	clear_log();
	assert(sensors_recover_all() && tx_len == 0);
	profile_result = -EIO;
	assert(!sensors_recover_all()); /* three attempts, one event per sensor */
	assert(count_of(",SNS_OFF,idx=0\n") == 1 && count_of(",SNS_OFF,") == SENSOR_COUNT);
	assert(count_of("SNS_ON") == 0);
	profile_result = 0;
	sensors_init();
	modes = mode_sets;
	budget_result = -EIO;
	assert(configure_continuous(0) == -EIO && mode_sets == modes);
	budget_result = 0;
	/* Actual worker runs while no control loop is executing. */
	fetch_ms = 1;
	fetch_us = 1000;
	fake_sleep_hook = worker_sleep;
	if (setjmp(worker_done) == 0)
		acquisition_thread(NULL, NULL, NULL);
	fake_sleep_hook = NULL;
	fetch_ms = 0;
	fetch_us = 0;
	assert(worker_sleeps == 3);
}

int main(void)
{
	test_acquisition();
	sensors_init();
	int old[6];
	acquire_once();
	sensors_get_distances(old);
	old[0] = 42;
	int current[6];
	sensors_get_distances(current);
	assert(current[0] == 100);
	hold_recovery = true;
	pthread_t rec;
	pthread_create(&rec, NULL, recoverer, NULL);
	while (!in_recovery)
		sched_yield();
	/* Recovery is blocked in a driver call. The snapshot must still be readable. */
	sensors_get_distances(current);
	assert(current[5] == 600);
	struct sensors_snapshot blocked;
	sensors_get_snapshot(&blocked);
	assert(blocked.recovering && !blocked.sample[5].available);
	assert(sensors_online_count() == 6);
	release_recovery = true;
	pthread_join(rec, NULL);
	hold_recovery = false;
	pthread_t a, b, c, d, e;
	pthread_create(&a, NULL, poller, NULL);
	pthread_create(&b, NULL, second_poller, NULL);
	pthread_create(&c, NULL, recoverer, NULL);
	pthread_create(&d, NULL, reader, NULL);
	pthread_create(&e, NULL, scanner, NULL);
	pthread_join(a, NULL);
	pthread_join(b, NULL);
	pthread_join(c, NULL);
	pthread_join(d, NULL);
	pthread_join(e, NULL);
	assert(old[0] == 42 && sensors_restart_count() == 120);
	fault_inject_tof_case();
	puts("PASS production sensors: periodic worker, readiness/quality/age, timing/wrap, "
	     "profile failures, serialized recovery/scan, concurrent snapshots, $FI:TOF dead sensor");
}
