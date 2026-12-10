/* UMB-26: production fault_inject.c parser/gating plus its effect on the
 * production IMU and tachometer modules (ToF: see test_sensors.c). */
#define CONFIG_APP_FAULT_INJECTION 1
#include <fake_zephyr.h>
#include <signal.h>
#include <sys/wait.h>
#include <unistd.h>
#include "../src/fault_inject.c"
#include "../src/imu.c"
#include "../src/tachometer.c"
#include "../src/debug_trace.c"
#include <stdarg.h>

static char tx_log[8192];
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
static bool idle = true, test_running;
bool control_is_idle(void)
{
	return idle;
}
bool tests_is_active(void)
{
	return test_running;
}
static struct car_settings config;
static int fetches;
void settings_get_copy(struct car_settings *out)
{
	*out = config;
}
int sensor_sample_fetch(const struct device *d)
{
	ARG_UNUSED(d);
	fetches++;
	return 0;
}
int sensor_channel_get(const struct device *d, enum sensor_channel c, struct sensor_value *v)
{
	ARG_UNUSED(d);
	for (int i = 0; i < (c == SENSOR_CHAN_ACCEL_XYZ ? 3 : 1); i++) {
		v[i].val1 = 1;
		v[i].val2 = 0;
	}
	return 0;
}
/* Sends one command, returns the reply line(s). */
static const char *fi(const char *args)
{
	clear_log();
	fault_inject_cmd(args);
	return tx_log;
}
static bool has(const char *needle)
{
	return strstr(tx_log, needle) != NULL;
}

static void parser_matrix(void)
{
	static const struct {
		const char *args;
		enum fi_op op;
		int tof;
		bool inject;
	} good[] = {
		{"?", FI_OP_QUERY, 0, false},       {":CLR", FI_OP_CLR, 0, false},
		{":FAULT", FI_OP_FAULT, 0, false},  {":HANG=control", FI_OP_HANG, 0, true},
		{":IMU=fail", FI_OP_IMU, 0, true},  {":IMU=ok", FI_OP_IMU, 0, false},
		{":TACH=freeze", FI_OP_TACH, 0, true}, {":TACH=ok", FI_OP_TACH, 0, false},
		{":TOF=0,off", FI_OP_TOF, 0, true}, {":TOF=5,on", FI_OP_TOF, 5, false},
		{":TOF=3,off", FI_OP_TOF, 3, true},
	};
	for (size_t i = 0; i < ARRAY_SIZE(good); i++) {
		struct fi_req r = {.op = FI_OP_CLR, .tof = -1, .inject = !good[i].inject};
		assert(fault_inject_parse(good[i].args, &r));
		assert(r.op == good[i].op);
		assert(r.op != FI_OP_TOF || r.tof == good[i].tof);
		assert(r.op == FI_OP_QUERY || r.op == FI_OP_CLR || r.op == FI_OP_FAULT ||
		       r.inject == good[i].inject);
	}
	static const char *const bad[] = {
		"",          ":",           "?x",         ":CLR=1",      ":clr",
		":FAULT=1",  ":FAULTX",     ":HANG",      ":HANG=",      ":HANG=wifi",
		":HANG=control,", ":IMU",   ":IMU=",      ":IMU=FAIL",   ":IMU=fail ",
		":IMU=failx", ":TACH=stop", ":TACH=",     ":TACH=freeze,1", ":TOF",
		":TOF=",     ":TOF=6,off",  ":TOF=-1,off", ":TOF=00,off", ":TOF=0",
		":TOF=0,",   ":TOF=0,of",   ":TOF=0,OFF", ":TOF=0,off,", ":TOF= 0,off",
		":TOF=0 ,off", ":tof=0,off", ":TOF:0,off", ":XYZ=1",
	};
	for (size_t i = 0; i < ARRAY_SIZE(bad); i++) {
		struct fi_req r;
		assert(!fault_inject_parse(bad[i], &r));
		assert(strcmp(fi(bad[i]), "$NAK:bad_value\n") == 0);
	}
	assert(atomic_get(&fault_inject_flags) == 0);
}

static void flags_events_query(void)
{
	assert(strcmp(fi("?"), "$FI:tof=00,imu=ok,tach=ok\n") == 0);
	fi(":TOF=3,off");
	assert(has("$ACK\n") && has(",FI,tof3=off\n"));
	assert(fault_inject_tof_dead(3) && !fault_inject_tof_dead(2));
	fi(":TOF=0,off");
	fi(":IMU=fail");
	assert(has("$ACK\n") && has(",FI,imu=fail\n") && fault_inject_imu_failed());
	fi(":TACH=freeze");
	assert(has("$ACK\n") && has(",FI,tach=freeze\n") && fault_inject_tach_frozen());
	assert(strcmp(fi("?"), "$FI:tof=09,imu=fail,tach=freeze\n") == 0);
	fi(":TOF=3,on");
	assert(has(",FI,tof3=on\n") && !fault_inject_tof_dead(3) && fault_inject_tof_dead(0));
	fi(":CLR");
	assert(has("$ACK\n") && has(",FI,all=clear\n"));
	assert(!fault_inject_tof_dead(0) && !fault_inject_imu_failed() &&
	       !fault_inject_tach_frozen());
	assert(strcmp(fi("?"), "$FI:tof=00,imu=ok,tach=ok\n") == 0);
	/* Injections are allowed while driving (that is their purpose). */
	idle = false;
	fi(":IMU=fail");
	assert(has("$ACK\n") && fault_inject_imu_failed());
	fi(":IMU=ok");
	assert(has(",FI,imu=ok\n") && !fault_inject_imu_failed());
	idle = true;
}

/* HANG/FAULT: idle-only. The crash paths themselves are target-only, except
 * that FAULT is shown to really trap (in a forked child). */
static void hang_fault_gating(void)
{
	idle = false;
	assert(strcmp(fi(":HANG=control"), "$NAK:busy\n") == 0);
	assert(!(atomic_get(&fault_inject_flags) & FI_HANG));
	assert(strcmp(fi(":FAULT"), "$NAK:busy\n") == 0);
	idle = true;
	test_running = true;
	assert(strcmp(fi(":HANG=control"), "$NAK:busy\n") == 0);
	assert(strcmp(fi(":FAULT"), "$NAK:busy\n") == 0);
	test_running = false;
	assert(atomic_get(&fault_inject_flags) == 0);
	fi(":HANG=control");
	assert(has("$ACK\n") && has(",FI,hang=control\n"));
	assert(atomic_get(&fault_inject_flags) & FI_HANG);
	fi(":CLR"); /* not yet taken by the control thread: cancellable */
	assert(atomic_get(&fault_inject_flags) == 0);
	fault_inject_control_tick(); /* no hang requested: returns */

	fflush(NULL);
	pid_t child = fork();
	assert(child >= 0);
	if (child == 0) {
		fault_inject_cmd(":FAULT");
		_exit(0); /* not reached */
	}
	int status = 0;
	assert(waitpid(child, &status, 0) == child);
	assert(WIFSIGNALED(status));
	assert(WTERMSIG(status) == SIGILL || WTERMSIG(status) == SIGTRAP);
}

/* IMU=fail: imu_update() sees -EIO without touching the bus; heading
 * freezes and the existing IMU fail/ok events fire. */
static void imu_injection(void)
{
	settings_defaults(&config);
	imu_init();
	fake_now_ms = 100;
	imu_update();
	fake_now_ms = 140;
	imu_update();
	float before = heading;
	assert(before != 0.0f);
	fi(":IMU=fail");
	clear_log();
	int bus = fetches;
	fake_now_ms = 180;
	imu_update();
	fake_now_ms = 220;
	imu_update();
	assert(fetches == bus && heading == before);
	assert(has(",IMU,state=fail,rc=-5\n"));
	fi(":IMU=ok");
	clear_log();
	fake_now_ms = 260;
	imu_update();
	assert(has(",IMU,state=ok\n"));
	fake_now_ms = 300;
	imu_update();
	assert(heading != before);
}

/* TACH=freeze: ISR pulses are ignored, so count/interval stay frozen and
 * the speed decays to 0 although the wheel keeps pulsing. */
static void tach_injection(void)
{
	taho_set_glitch_filter_us(35);
	fake_now_ms = 1000;
	fake_cycles = 150000000;
	taho_reset();
	(void)taho_get_speed(); /* opens the speed window */
	for (int i = 0; i < 5; i++) {
		fake_cycles += 150 * 10000; /* a pulse every 10 ms */
		fake_now_ms += 10;
		tach_isr(NULL, NULL, 0);
	}
	assert(taho_get_count() == 5 && taho_get_speed() > 0);
	fi(":TACH=freeze");
	uint32_t interval = (uint32_t)atomic_get(&taho_interval);
	for (int i = 0; i < 100; i++) {
		fake_cycles += 150 * 10000;
		fake_now_ms += 10;
		tach_isr(NULL, NULL, 0);
	}
	assert(taho_get_count() == 5 && (uint32_t)atomic_get(&taho_interval) == interval);
	assert(taho_get_speed() == 0.0f && taho_peek_speed() == 0.0f);
	fi(":TACH=ok");
	fake_cycles += 150 * 10000;
	tach_isr(NULL, NULL, 0);
	assert(taho_get_count() == 6);
}

int main(void)
{
	settings_defaults(&config);
	parser_matrix();
	flags_events_query();
	hang_fault_gating();
	imu_injection();
	tach_injection();
	puts("PASS production fault injection: $FI parser matrix, flags/events/query, HANG/FAULT "
	     "idle gating, FAULT traps, IMU -EIO, tachometer freeze");
}
