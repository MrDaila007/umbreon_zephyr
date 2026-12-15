#define CONFIG_APP_FAULT_INJECTION 1
#include <fake_zephyr.h>
#include <sched.h>
#include <setjmp.h>
#include <stdarg.h>
#include "../src/sensors.c"
#include "../src/i2c_bus_recover.c"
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
static int fetch_calls, bus_recoveries, i2c_result, i2c_ms, wdt_feeds, restart_ms, attr_ms;
static void (*feed_hook)(int);
/* Driver progress callback registered by sensors_init() (UMB-44). */
static void (*progress_cb)(void);
void vl53l0x_enh_set_progress_cb(void (*cb)(void))
{
	progress_cb = cb;
}
static uint32_t fetch_us;
static int fetch_ms;
static int fetch_ms_of[6]; /* extra fake time per sensor, on top of fetch_ms */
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
	fetch_calls++;
	last_fetch = d->id;
	atomic_fetch_add(&fake_cycles, fetch_us * 150);
	atomic_fetch_add(&fake_now_ms, fetch_ms + fetch_ms_of[d->id]);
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
	if ((int)a != SENSOR_ATTR_VL53L0X_RESTART)
		atomic_fetch_add(&fake_now_ms, attr_ms);
	if ((int)a == SENSOR_ATTR_VL53L0X_RESTART)
		atomic_fetch_add(&fake_now_ms, restart_ms);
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
	atomic_fetch_add(&fake_now_ms, attr_ms);
	v->val1 = 20000;
	v->val2 = 0;
	leave();
	return budget_result;
}
/* i2c1 bus model behind i2c1_bus_recover(): GP2/GP3 GPIO, pinctrl, reset.
 * A slave holds SDA low until it saw hw_stuck_pulses SCL rising edges
 * (HW_NEVER: never). Every call is a driver call: enter()/leave() prove that
 * recovery never overlaps another i2c1 user (operation_mutex). */
enum hw_ev { HW_CFG_SCL = 1, HW_CFG_SDA, HW_SCL_HI, HW_SCL_LO, HW_SDA_HI, HW_SDA_LO,
	     HW_PINCTRL, HW_RESET, HW_I2C_CFG };
#define HW_NEVER 1000
static int hw_trace[256], hw_n, hw_stuck_pulses, hw_pulses, hw_scl = 1, hw_sda = 1;
static int hw_pinctrl_rc, hw_reset_rc, hw_cfg_rc, hw_op_ms;
static uint32_t hw_i2c_cfg;
static void hw_ev(int e)
{
	if (hw_n < 256) /* only the cases that clear the trace read it */
		hw_trace[hw_n++] = e;
}
static void hw_clear(void)
{
	hw_n = 0;
}
int gpio_pin_configure(const struct device *d, gpio_pin_t pin, gpio_flags_t f)
{
	ARG_UNUSED(d);
	assert(f == (GPIO_INPUT | GPIO_OUTPUT_HIGH | GPIO_OPEN_DRAIN | GPIO_PULL_UP));
	enter();
	if (pin == 3) {
		hw_ev(HW_CFG_SCL);
		hw_scl = 1;
		hw_pulses = 0;
	} else {
		assert(pin == 2);
		hw_ev(HW_CFG_SDA);
		hw_sda = 1;
	}
	leave();
	return 0;
}
int gpio_pin_set_raw(const struct device *d, gpio_pin_t pin, int v)
{
	ARG_UNUSED(d);
	enter();
	if (pin == 3) {
		hw_ev(v ? HW_SCL_HI : HW_SCL_LO);
		if (v && !hw_scl)
			hw_pulses++;
		hw_scl = v;
	} else {
		assert(pin == 2);
		hw_ev(v ? HW_SDA_HI : HW_SDA_LO);
		hw_sda = v;
	}
	leave();
	return 0;
}
int gpio_pin_get_raw(const struct device *d, gpio_pin_t pin)
{
	ARG_UNUSED(d);
	enter();
	int v = pin == 3 ? hw_scl : (hw_sda && hw_pulses >= hw_stuck_pulses);
	leave();
	return v;
}
int pinctrl_apply_state(const struct pinctrl_dev_config *c, uint8_t st)
{
	ARG_UNUSED(c);
	assert(st == PINCTRL_STATE_DEFAULT);
	enter();
	hw_ev(HW_PINCTRL);
	leave();
	return hw_pinctrl_rc;
}
int reset_line_toggle_dt(const struct reset_dt_spec *r)
{
	ARG_UNUSED(r);
	enter();
	hw_ev(HW_RESET);
	bus_recoveries++;
	atomic_fetch_add(&fake_now_ms, hw_op_ms);
	if (hold_recovery) {
		in_recovery = true;
		while (!release_recovery)
			sched_yield();
	}
	leave();
	return hw_reset_rc;
}
int i2c_configure(const struct device *d, uint32_t cfg)
{
	ARG_UNUSED(d);
	enter();
	hw_ev(HW_I2C_CFG);
	hw_i2c_cfg = cfg;
	leave();
	return hw_cfg_rc;
}
/* Optional per-call script {rc, ms}, consumed before the i2c_result/i2c_ms default. */
static struct { int rc, ms; } i2c_script[8];
static int i2c_script_len, i2c_script_pos, i2c_calls;
static void i2c_script_set(int n, int rc0, int ms0, int rc1, int ms1)
{
	i2c_script[0].rc = rc0, i2c_script[0].ms = ms0;
	i2c_script[1].rc = rc1, i2c_script[1].ms = ms1;
	i2c_script_len = n, i2c_script_pos = 0, i2c_calls = 0;
}
int i2c_write_read(const struct device *d, uint16_t a, const void *tx, size_t n, void *rx, size_t m)
{
	ARG_UNUSED(d);
	ARG_UNUSED(a);
	ARG_UNUSED(tx);
	ARG_UNUSED(n);
	enter();
	memset(rx, 0, m);
	i2c_calls++;
	int rc = i2c_result, ms = i2c_ms;
	if (i2c_script_pos < i2c_script_len) {
		rc = i2c_script[i2c_script_pos].rc;
		ms = i2c_script[i2c_script_pos].ms;
		i2c_script_pos++;
	}
	atomic_fetch_add(&fake_now_ms, ms);
	leave();
	return rc;
}
/* Longest fake-time gap between feeds (and from start/to end of the window). */
static bool gap_track;
static int64_t gap_last, gap_max;
static void gap_begin(void)
{
	gap_last = fake_now_ms;
	gap_max = 0;
	gap_track = true;
}
static int64_t gap_end(void)
{
	gap_track = false;
	return MAX(gap_max, fake_now_ms - gap_last);
}
bool wdt_feed_from_control(void)
{
	wdt_feeds++;
	if (gap_track) {
		gap_max = MAX(gap_max, fake_now_ms - gap_last);
		gap_last = fake_now_ms;
	}
	if (feed_hook)
		feed_hook(wdt_feeds);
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
/* Stand-in for the restart that recovery would do: array valid again. */
static void revalidate(void)
{
	for (int i = 0; i < SENSOR_COUNT; i++)
		vl53_valid[i] = true;
	recalc_online_count();
}
static void bus_healthy(void)
{
	memset(fetch_result, 0, sizeof(fetch_result));
	fetch_ms = i2c_ms = i2c_result = restart_ms = attr_ms = hw_op_ms = 0;
	hw_stuck_pulses = 0;
}
/* UMB-44: the app's own recovery of GP2/GP3 (i2c_recover_bus() is a no-op on
 * the i2c_dw driver). Sequence, clock count, return code, restore. */
static int count_ev(int e, int from, int to)
{
	int n = 0;
	for (int i = from; i < to; i++)
		n += hw_trace[i] == e;
	return n;
}
static void bus_recover_case(void)
{
	/* SDA free: no clocks, STOP only, then pinmux, reset, configure. */
	bus_healthy();
	hw_clear();
	assert(i2c1_bus_recover(0x1234) == 0);
	const int free_seq[] = { HW_CFG_SCL, HW_CFG_SDA, HW_SCL_LO, HW_SDA_LO, HW_SCL_HI,
				 HW_SDA_HI, HW_PINCTRL, HW_RESET, HW_I2C_CFG };
	assert(hw_n == (int)ARRAY_SIZE(free_seq));
	assert(memcmp(hw_trace, free_seq, sizeof(free_seq)) == 0);
	assert(hw_i2c_cfg == 0x1234);
	/* Slave releases SDA after 3 clocks: exactly 3 clock pulses, then STOP. */
	hw_stuck_pulses = 3;
	hw_clear();
	assert(i2c1_bus_recover(0x1234) == 0);
	const int clocked_seq[] = { HW_CFG_SCL, HW_CFG_SDA,
		HW_SCL_LO, HW_SCL_HI, HW_SCL_LO, HW_SCL_HI, HW_SCL_LO, HW_SCL_HI,
		HW_SCL_LO, HW_SDA_LO, HW_SCL_HI, HW_SDA_HI, HW_PINCTRL, HW_RESET, HW_I2C_CFG };
	assert(hw_n == (int)ARRAY_SIZE(clocked_seq));
	assert(memcmp(hw_trace, clocked_seq, sizeof(clocked_seq)) == 0);
	/* SDA never released: at most 9 clocks, -EBUSY, but pins/controller restored. */
	hw_stuck_pulses = HW_NEVER;
	hw_clear();
	assert(i2c1_bus_recover(0x1234) == -EBUSY);
	assert(count_ev(HW_SCL_HI, 0, hw_n) == 9 + 1); /* 9 clocks + STOP */
	assert(hw_trace[hw_n - 3] == HW_PINCTRL && hw_trace[hw_n - 2] == HW_RESET &&
	       hw_trace[hw_n - 1] == HW_I2C_CFG);
	/* A failing pinmux restore is reported, and reset + configure still run. */
	bus_healthy();
	hw_pinctrl_rc = -EIO;
	hw_i2c_cfg = 0;
	hw_clear();
	assert(i2c1_bus_recover(0x1234) == -EIO);
	assert(count_ev(HW_PINCTRL, 0, hw_n) == 1 && count_ev(HW_RESET, 0, hw_n) == 1 &&
	       count_ev(HW_I2C_CFG, 0, hw_n) == 1);
	assert(hw_trace[hw_n - 3] == HW_PINCTRL && hw_trace[hw_n - 2] == HW_RESET &&
	       hw_trace[hw_n - 1] == HW_I2C_CFG && hw_i2c_cfg == 0x1234);
	/* First error wins: pinctrl -EIO is kept over a later reset error. */
	hw_reset_rc = -EAGAIN;
	hw_clear();
	assert(i2c1_bus_recover(0x1234) == -EIO);
	hw_pinctrl_rc = 0;
	/* Reset fails: configure still runs, reset's error is reported. */
	hw_clear();
	assert(i2c1_bus_recover(0x1234) == -EAGAIN);
	assert(count_ev(HW_I2C_CFG, 0, hw_n) == 1);
	hw_reset_rc = 0;
	/* Only configure fails: its error is reported. */
	hw_cfg_rc = -ENOTSUP;
	hw_clear();
	assert(i2c1_bus_recover(0x1234) == -ENOTSUP);
	hw_cfg_rc = 0;
	/* sensors.c passes the VL53 speed it configured at boot. */
	hw_clear();
	revalidate();
	fake_now_ms = 150000;
	for (int i = 0; i < 6; i++)
		fetch_result[i] = -EIO;
	fetch_ms = 100;
	acquire_once();
	assert(hw_i2c_cfg == I2C_SPEED_SET(I2C_SPEED_FAST));
	bus_healthy();
	revalidate();
}
/* UMB-44: with every transfer failing slowly (i2c_dw "User Abort", ~100 ms),
 * a scan must give operation_mutex back after one transfer, not six. */
static void stuck_bus_scan_case(void)
{
	bus_healthy();
	fake_now_ms = 200000;
	assert(sensors_recover_all() && sensors_online_count() == 6);
	struct sensors_snapshot before, after;
	sensors_get_snapshot(&before);
	for (int i = 0; i < 6; i++)
		fetch_result[i] = -EIO;
	fetch_ms = 100;
	fetch_calls = bus_recoveries = 0;
	clear_log();
	int64_t t0 = fake_now_ms;
	acquire_once();
	/* Two consecutive slow failures (a single one may be preemption). */
	assert(fetch_calls == 2 && fake_now_ms - t0 == 2 * 100);
	/* The recovery really ran and the event carries its real rc. */
	assert(bus_recoveries == 1 && count_of(",I2C_REC,rc=0\n") == 1);
	sensors_get_snapshot(&after);
	assert(after.scans == before.scans + 1);
	assert(after.sample[0].errors == before.sample[0].errors + 1);
	assert(after.sample[1].errors == before.sample[1].errors + 1);
	for (int i = 2; i < 6; i++)
		assert(after.sample[i].attempts == before.sample[i].attempts);
	/* Honest reporting: a dead bus means all six are unusable. */
	assert(sensors_online_count() == 0 && after.online == 0 && after.recovery);
	assert(sensors_recovery_needed() && count_of(",SNS_OFF,") == 6);
	for (int i = 0; i < 6; i++)
		assert(after.distances[i] == 9999);
	/* Later scans leave the dead array alone and do not spin recovery. */
	for (int i = 0; i < 5; i++)
		acquire_once();
	assert(fetch_calls == 2 && bus_recoveries == 1 && count_of(",I2C_REC,") == 1);
	/* Array valid again, bus dies again inside the rate limit: no recovery. */
	revalidate();
	acquire_once();
	assert(fetch_calls == 4 && bus_recoveries == 1 && sensors_online_count() == 0);
	/* Rate limit expires: one more recovery. */
	revalidate();
	fake_now_ms += SENSOR_BUS_RECOVER_MIN_INTERVAL_MS;
	acquire_once();
	assert(bus_recoveries == 2 && count_of(",I2C_REC,") == 2);
	/* A slave that never releases SDA: the event says so (rc=-EBUSY). */
	revalidate();
	hw_stuck_pulses = HW_NEVER;
	fake_now_ms += SENSOR_BUS_RECOVER_MIN_INTERVAL_MS;
	clear_log();
	acquire_once();
	assert(bus_recoveries == 3 && count_of(",I2C_REC,rc=-16\n") == 1);
	hw_stuck_pulses = 0;
	/* A fast failure (NACK from one dead device) is not a bus fault. */
	revalidate();
	fetch_ms = 0;
	fetch_calls = bus_recoveries = 0;
	acquire_once();
	assert(fetch_calls == 6 && bus_recoveries == 0 && sensors_online_count() == 6);
	/* Fast -EBUSY / -ETIME (i2c_dw_is_busy, timeout) are bus faults at once. */
	static const int fast_bus_errs[] = { -EBUSY, -ETIME };
	for (unsigned k = 0; k < ARRAY_SIZE(fast_bus_errs); k++) {
		revalidate();
		memset(fetch_result, 0, sizeof(fetch_result));
		fetch_result[0] = fast_bus_errs[k];
		fetch_ms = 0;
		fetch_calls = 0;
		fake_now_ms += SENSOR_BUS_RECOVER_MIN_INTERVAL_MS;
		bus_recoveries = 0;
		acquire_once();
		assert(fetch_calls == 1 && bus_recoveries == 1 && sensors_online_count() == 0);
	}
	/* Slow errors outside the bus set (driver timeout -EINVAL, lazy-start
	 * -ENOTSUP, -EAGAIN) are per-sensor: the other five are still polled. */
	static const int slow_other_errs[] = { -EINVAL, -ENOTSUP, -EAGAIN };
	for (unsigned k = 0; k < ARRAY_SIZE(slow_other_errs); k++) {
		revalidate();
		memset(fetch_result, 0, sizeof(fetch_result));
		fetch_result[2] = slow_other_errs[k];
		fetch_ms = 100;
		fetch_calls = bus_recoveries = 0;
		fake_now_ms += SENSOR_BUS_RECOVER_MIN_INTERVAL_MS;
		acquire_once();
		assert(fetch_calls == 6 && bus_recoveries == 0 && sensors_online_count() == 6);
	}
	/* Fast -EIO on one sensor (NACK) stays a per-sensor error. */
	memset(fetch_result, 0, sizeof(fetch_result));
	fetch_result[4] = -EIO;
	fetch_ms = 0;
	fetch_calls = 0;
	acquire_once();
	assert(fetch_calls == 6 && bus_recoveries == 0 && sensors_online_count() == 6);
	memset(fetch_result, 0, sizeof(fetch_result));
	/* A bus that stays dead aborts recovery after one confirmed probe (two
	 * slow transfers), not 6 restarts. */
	memset(fetch_result, 0, sizeof(fetch_result));
	fetch_ms = 0;
	i2c_result = -EIO;
	i2c_ms = 100;
	int64_t t1 = fake_now_ms;
	assert(!sensors_recover_all());
	assert(fake_now_ms - t1 == 2 * 100 && sensors_recovery_needed());
	assert(sensors_online_count() == 0); /* not "6 online" on a dead bus */
	/* A fast NACK on a live bus is not a stuck bus: recovery proceeds. */
	i2c_ms = 0;
	assert(sensors_recover_all() && sensors_online_count() == 6);
	i2c_result = 0;
	assert(sensors_recover_all() && sensors_online_count() == 6);
	/* Recovery settle passes stop at the second consecutive slow failure too. */
	fetch_result[0] = -EIO;
	fetch_result[1] = -EIO;
	fetch_ms = 100;
	t1 = fake_now_ms;
	assert(!sensors_recover_all());
	assert(fake_now_ms - t1 < 400 && sensors_online_count() == 0);
	bus_healthy();
	assert(sensors_recover_all() && sensors_online_count() == 6);
}
/* UMB-44: one slow -EIO may be a fast NACK the acquisition thread was
 * preempted through; only two consecutive slow failures call the bus stuck. */
static void slow_confirm_case(void)
{
	bus_healthy();
	hw_op_ms = 0;
	fake_now_ms = 500000;
	assert(sensors_recover_all() && sensors_online_count() == 6);
	/* sensors_init() registered the driver's restart progress hook: a feed. */
	assert(progress_cb != NULL);
	wdt_feeds = 0;
	progress_cb();
	assert(wdt_feeds == 1);
	/* A lone slow -EIO does not abort the scan or mark the bus dead. */
	revalidate();
	memset(fetch_result, 0, sizeof(fetch_result));
	fetch_result[2] = -EIO;
	fetch_ms_of[2] = 100;
	fetch_calls = bus_recoveries = 0;
	acquire_once();
	assert(fetch_calls == 6 && bus_recoveries == 0 && sensors_online_count() == 6);
	/* Slow failures separated by a success or by a fast NACK stay separate. */
	fetch_result[2] = 0; /* sensor 2 answers between slow failures of 1 and 3 */
	fetch_ms_of[2] = 0;
	fetch_result[1] = fetch_result[3] = -EIO;
	fetch_ms_of[1] = fetch_ms_of[3] = 100;
	fetch_calls = 0;
	acquire_once();
	assert(fetch_calls == 6 && bus_recoveries == 0 && sensors_online_count() == 6);
	memset(fetch_ms_of, 0, sizeof(fetch_ms_of));
	fetch_ms_of[1] = 100;
	fetch_result[3] = 0;
	fetch_result[2] = -EIO; /* fast NACK right after a slow failure */
	fetch_calls = 0;
	acquire_once();
	assert(fetch_calls == 6 && bus_recoveries == 0 && sensors_online_count() == 6);
	/* Two consecutive slow failures: stop after the second; the lock hold stays
	 * at ~2 slow transfers, under control's lock cap. */
	revalidate();
	memset(fetch_result, 0, sizeof(fetch_result));
	memset(fetch_ms_of, 0, sizeof(fetch_ms_of));
	fetch_result[2] = fetch_result[3] = -EIO;
	fetch_ms_of[2] = fetch_ms_of[3] = 100;
	fetch_calls = bus_recoveries = 0;
	fake_now_ms += SENSOR_BUS_RECOVER_MIN_INTERVAL_MS;
	int64_t t0 = fake_now_ms;
	acquire_once();
	assert(fetch_calls == 4 && bus_recoveries == 1 && sensors_online_count() == 0);
	assert(fake_now_ms - t0 == SENSOR_BUS_SLOW_CONFIRM * 100);
	assert(SENSOR_BUS_SLOW_CONFIRM * 100 < SENSOR_RECOVER_LOCK_CAP_MS);
	memset(fetch_result, 0, sizeof(fetch_result));
	memset(fetch_ms_of, 0, sizeof(fetch_ms_of));

	/* bus_alive(): a slow failure is confirmed by one more (fed) probe. */
	const struct device *i2c1 = DEVICE_DT_GET(DT_NODELABEL(i2c1));
	i2c_result = 0;
	i2c_ms = 0;
	wdt_feeds = 0;
	i2c_script_set(2, -EIO, 100, 0, 0);
	assert(bus_alive(i2c1, 0x30) && i2c_calls == 2 && wdt_feeds == 1);
	i2c_script_set(2, -EIO, 100, -EIO, 100);
	assert(!bus_alive(i2c1, 0x30) && i2c_calls == 2);
	i2c_script_set(2, -EIO, 100, -EIO, 1); /* second is a fast NACK: bus works */
	assert(bus_alive(i2c1, 0x30) && i2c_calls == 2);
	i2c_script_set(2, -EIO, 1, -EIO, 1); /* fast NACK: no confirmation needed */
	assert(bus_alive(i2c1, 0x30) && i2c_calls == 1);
	/* The scan confirms too, and stops after at most two slow transfers. */
	bool stuck;
	i2c_script_set(2, -EIO, 100, 0, 0);
	assert(i2c_scan_mask_raw(&stuck) == 0x7f && !stuck);
	assert(i2c_calls == 6 + 1 + 1); /* six sensors, one confirmation, default addr */
	i2c_script_set(2, -EIO, 100, -EIO, 100);
	int64_t t1 = fake_now_ms;
	assert(i2c_scan_mask_raw(&stuck) == 0 && stuck && i2c_calls == 2);
	assert(fake_now_ms - t1 == 2 * 100);
	i2c_script_set(2, -EIO, 100, -EIO, 1);
	assert(i2c_scan_mask_raw(&stuck) == 0x7e && !stuck); /* sensor 0 NACKs, scan goes on */
	i2c_script_len = 0;
	bus_healthy();
	revalidate();
}
/* UMB-44: worst gap between watchdog feeds while control runs recovery.
 * Slow RESTART (300 ms), slow-but-alive probe (40 ms), slow bus recovery
 * (100 ms), polls just under the stuck-bus threshold (45 ms). */
static void watchdog_gap_case(void)
{
	bus_healthy();
	fake_now_ms = 300000;
	restart_ms = 300;
	i2c_ms = 40;
	hw_op_ms = 100;
	fetch_ms = 45;
	gap_begin();
	assert(sensors_recover_all());
	int64_t healthy = gap_end();
	/* Fed before/after the bus recovery and before each restart step. */
	assert(healthy <= restart_ms + i2c_ms + 10);
	assert(healthy < CONFIG_APP_WDT_TIMEOUT_MS - 100);
	/* Bus dead from the start: recovery 100 ms, one 100 ms probe, abort. */
	i2c_result = -EIO;
	i2c_ms = 100;
	gap_begin();
	assert(!sensors_recover_all());
	assert(gap_end() <= 100 + 10);
	/* Dead bus found by the settle pass: two slow polls (fed after each), abort. */
	bus_healthy();
	fetch_result[3] = -EIO;
	fetch_result[4] = -EIO;
	fetch_ms = 100;
	gap_begin();
	assert(!sensors_recover_all());
	assert(gap_end() <= 100 + 10);
	bus_healthy();
	assert(sensors_recover_all());
}
/* UMB-44: configure_continuous() (3 attribute calls after a RESTART) feeds
 * the watchdog after each call, so slow attribute calls leave short gaps. */
static void configure_feed_case(void)
{
	bus_healthy();
	fake_now_ms = 350000;
	attr_ms = 100;
	wdt_feeds = 0;
	gap_begin();
	assert(restart_one(0, "test", true));
	/* 1 feed after RESTART + 1 after each of profile, budget, mode. */
	assert(wdt_feeds == 4);
	assert(gap_end() <= 100 + 10); /* unfed it would be 300 ms */
	/* The init path (feed=false) never feeds, so no refusal noise at boot. */
	wdt_feeds = 0;
	assert(configure_continuous(1, false) == 0);
	assert(wdt_feeds == 0);
	/* A failing step still fed before returning. */
	profile_result = -EIO;
	wdt_feeds = 0;
	assert(configure_continuous(1, true) == -EIO && wdt_feeds == 1);
	profile_result = 0;
	bus_healthy();
	revalidate();
}
/* UMB-44: failed recoveries are spaced 500 ms / 1 s / 2 s / 2 s, success resets.
 * Control stays stopped meanwhile: recovery is still needed, online is 0. */
static void backoff_case(void)
{
	static const int spacing[] = { 500, 1000, 2000, 2000, 500 };

	bus_healthy();
	fake_now_ms = 400000;
	assert(sensors_recover_all() && !sensors_recovery_backoff());
	i2c_result = -EIO;
	i2c_ms = 100;
	for (unsigned i = 0; i < ARRAY_SIZE(spacing); i++) {
		if (i == 4) { /* a success resets the spacing */
			i2c_result = 0;
			i2c_ms = 0;
			assert(sensors_recover_all() && !sensors_recovery_backoff());
			i2c_result = -EIO;
			i2c_ms = 100;
		}
		assert(!sensors_recover_all());
		int64_t end = fake_now_ms;
		assert(sensors_recovery_backoff());
		assert(sensors_recovery_needed() && sensors_online_count() == 0);
		fake_now_ms = end + spacing[i] - 1;
		assert(sensors_recovery_backoff());
		fake_now_ms = end + spacing[i];
		assert(!sensors_recovery_backoff());
		assert(sensors_recovery_needed()); /* still stopped, just not retried yet */
	}
	bus_healthy();
	assert(sensors_recover_all() && !sensors_recovery_backoff());
	/* A recovery deferred behind a long scan is backed off the same way. */
	sensors_init();
	assert(!sensors_recovery_backoff());
}
static _Atomic bool holder_has_lock, holder_release;
static void *mutex_holder(void *unused)
{
	ARG_UNUSED(unused);
	k_mutex_lock(&operation_mutex, K_FOREVER);
	holder_has_lock = true;
	while (!holder_release)
		sched_yield();
	k_mutex_unlock(&operation_mutex);
	return NULL;
}
static void release_after_3_feeds(int n)
{
	if (n >= 3)
		holder_release = true;
}
/* UMB-44: a scan holding operation_mutex must not stall control past the
 * watchdog: sliced waits, a feed per slice, bounded total, then give up. */
static void recovery_behind_scan_case(void)
{
	pthread_t h;
	holder_has_lock = holder_release = false;
	pthread_create(&h, NULL, mutex_holder, NULL);
	while (!holder_has_lock)
		sched_yield();
	int fake_wait_before = (int)fake_now_ms;
	wdt_feeds = 0;
	gap_begin();
	assert(!sensors_recover_all());
	int slices = SENSOR_RECOVER_LOCK_CAP_MS / SENSOR_RECOVER_LOCK_SLICE_MS;
	assert(wdt_feeds == slices);
	assert((int)fake_now_ms - fake_wait_before == SENSOR_RECOVER_LOCK_CAP_MS);
	/* Control is held at most 300 ms, never a feed gap above one slice. */
	assert(SENSOR_RECOVER_LOCK_CAP_MS <= 300);
	assert(gap_end() == SENSOR_RECOVER_LOCK_SLICE_MS);
	assert(sensors_recovery_backoff()); /* and the retry is spaced out */
	/* ...at the base interval, never grown: the bus may be healthy. */
	assert(recovery_backoff_ms == 0);
	assert(recovery_retry_at_ms == fake_now_ms + SENSOR_RECOVER_BACKOFF_MIN_MS);
	/* Nothing was recovered or published as recovering. */
	struct sensors_snapshot s;
	sensors_get_snapshot(&s);
	assert(!s.recovering);
	holder_release = true;
	pthread_join(h, NULL);
	/* A scan that finishes mid-wait lets recovery proceed. */
	holder_has_lock = holder_release = false;
	pthread_create(&h, NULL, mutex_holder, NULL);
	while (!holder_has_lock)
		sched_yield();
	wdt_feeds = 0;
	feed_hook = release_after_3_feeds;
	assert(sensors_recover_all());
	feed_hook = NULL;
	pthread_join(h, NULL);
	assert(wdt_feeds >= 3);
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
	assert(configure_continuous(0, false) == -EIO && mode_sets == modes);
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
	assert(configure_continuous(0, false) == -EIO && mode_sets == modes);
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
	bus_recover_case();
	stuck_bus_scan_case();
	slow_confirm_case();
	watchdog_gap_case();
	configure_feed_case();
	backoff_case();
	recovery_behind_scan_case();
	puts("PASS production sensors: periodic worker, readiness/quality/age, timing/wrap, "
	     "profile failures, serialized recovery/scan, concurrent snapshots, $FI:TOF dead sensor, UMB-44 stuck bus/bus recovery/feed gaps/back-off");
}
