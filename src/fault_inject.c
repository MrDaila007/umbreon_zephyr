/*
 * fault_inject.c — bench-only fault injection commands ($FI, UMB-26)
 *
 * Built only with CONFIG_APP_FAULT_INJECTION (absent from race builds).
 * Commands run on the wifi_cmd / debug-UART dispatcher threads; the flags
 * are one atomic word read by the hot-path hooks in fault_inject.h (sensor
 * acquisition thread, control thread, tachometer ISR). HANG and FAULT are
 * accepted only while the car is idle and no $TEST runs, so the actuators
 * are already neutral when the MCU resets.
 */

#include "fault_inject.h"
#include "control.h"
#include "tests.h"
#include "debug_trace.h"
#include "wifi_cmd.h"

#include <zephyr/kernel.h>
#include <string.h>

/* Lets the $ACK/$EV lines leave the UART TX ring before the fault. */
#define FI_FAULT_FLUSH_MS 100

atomic_t fault_inject_flags = ATOMIC_INIT(0);

static bool parse_choice(const char *s, const char *on, const char *off, bool *inject)
{
	if (strcmp(s, on) == 0) {
		*inject = true;
		return true;
	}
	if (strcmp(s, off) == 0) {
		*inject = false;
		return true;
	}
	return false;
}

bool fault_inject_parse(const char *args, struct fi_req *out)
{
	struct fi_req r = {0};

	if (strcmp(args, "?") == 0) {
		r.op = FI_OP_QUERY;
	} else if (strcmp(args, ":CLR") == 0) {
		r.op = FI_OP_CLR;
	} else if (strcmp(args, ":FAULT") == 0) {
		r.op = FI_OP_FAULT;
	} else if (strcmp(args, ":HANG=control") == 0) {
		r.op = FI_OP_HANG;
		r.inject = true;
	} else if (strncmp(args, ":IMU=", 5) == 0) {
		r.op = FI_OP_IMU;
		if (!parse_choice(args + 5, "fail", "ok", &r.inject)) {
			return false;
		}
	} else if (strncmp(args, ":TACH=", 6) == 0) {
		r.op = FI_OP_TACH;
		if (!parse_choice(args + 6, "freeze", "ok", &r.inject)) {
			return false;
		}
	} else if (strncmp(args, ":TOF=", 5) == 0) {
		/* Exactly one digit 0..5, a comma, then off|on. */
		const char *p = args + 5;
		if (p[0] < '0' || p[0] > '5' || p[1] != ',') {
			return false;
		}
		r.op = FI_OP_TOF;
		r.tof = p[0] - '0';
		if (!parse_choice(p + 2, "off", "on", &r.inject)) {
			return false;
		}
	} else {
		return false;
	}
	*out = r;
	return true;
}

static void set_flag(atomic_val_t bits, bool on)
{
	if (on) {
		(void)atomic_or(&fault_inject_flags, bits);
	} else {
		(void)atomic_and(&fault_inject_flags, ~bits);
	}
}

static bool system_idle(void)
{
	return control_is_idle() && !tests_is_active();
}

/* Undefined instruction → UsageFault → k_sys_fatal_error_handler (fail-safe
 * neutral, black-box fault record, reboot). noinline: the recorded PC lands
 * in this function. */
static __attribute__((noinline)) void raise_fault(void)
{
#if defined(__arm__)
	__asm__ volatile("udf #0");
#else
	__builtin_trap();
#endif
}

void fault_inject_hang(void)
{
	/* A stuck loop: never sleeps, never feeds the watchdog. */
	for (;;) {
		k_busy_wait(1000);
	}
}

static void report(void)
{
	atomic_val_t f = atomic_get(&fault_inject_flags);

	wifi_cmd_printf("$FI:tof=%02X,imu=%s,tach=%s\n", (unsigned int)(f & FI_TOF_MASK),
			(f & FI_IMU) ? "fail" : "ok", (f & FI_TACH) ? "freeze" : "ok");
}

void fault_inject_cmd(const char *args)
{
	struct fi_req r;

	if (!fault_inject_parse(args, &r)) {
		wifi_cmd_send("$NAK:bad_value\n");
		return;
	}
	if ((r.op == FI_OP_HANG || r.op == FI_OP_FAULT) && !system_idle()) {
		wifi_cmd_send("$NAK:busy\n");
		return;
	}
	if (r.op == FI_OP_QUERY) {
		report();
		return;
	}
	wifi_cmd_send("$ACK\n");

	switch (r.op) {
	case FI_OP_TOF:
		set_flag(BIT(r.tof), r.inject);
		dbg_ev("FI", "tof%d=%s", r.tof, r.inject ? "off" : "on");
		break;
	case FI_OP_IMU:
		set_flag(FI_IMU, r.inject);
		dbg_ev("FI", "imu=%s", r.inject ? "fail" : "ok");
		break;
	case FI_OP_TACH:
		set_flag(FI_TACH, r.inject);
		dbg_ev("FI", "tach=%s", r.inject ? "freeze" : "ok");
		break;
	case FI_OP_CLR:
		atomic_set(&fault_inject_flags, 0);
		dbg_ev("FI", "all=clear");
		break;
	case FI_OP_HANG:
		dbg_ev("FI", "hang=control");
		set_flag(FI_HANG, true); /* taken at the next control tick */
		break;
	case FI_OP_FAULT:
		dbg_ev("FI", "fault=now");
		k_msleep(FI_FAULT_FLUSH_MS);
		raise_fault();
		break;
	default:
		break;
	}
}
