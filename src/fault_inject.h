#pragma once

#include <stdbool.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/util.h>

#include "wifi_cmd.h"

/* ─── Bench fault injection ($FI, UMB-26) ─────────────────────────────────── */
/*
 * CONFIG_APP_FAULT_INJECTION (bench default y, race.conf n). Disabled builds
 * compile none of fault_inject.c: the stubs below inject nothing and $FI
 * replies $NAK:disabled.
 *
 * Hot-path hooks are one atomic load + bit test:
 *   sensors.c  poll_one()/restart_one() — fault_inject_tof_dead(i): -EIO
 *   imu.c      imu_update()             — fault_inject_imu_failed(): -EIO
 *   tachometer tach_isr()               — fault_inject_tach_frozen(): drop pulse
 *   control.c  control thread loop     — fault_inject_control_tick(): hang
 */

#define FI_TOF_MASK 0x3F /* bit i: ToF sensor i (0..5) */
#define FI_IMU      BIT(6)
#define FI_TACH     BIT(7)
#define FI_HANG     BIT(8)

#ifdef CONFIG_APP_FAULT_INJECTION

extern atomic_t fault_inject_flags;

enum fi_op {
	FI_OP_QUERY,
	FI_OP_TOF,
	FI_OP_IMU,
	FI_OP_TACH,
	FI_OP_HANG,
	FI_OP_FAULT,
	FI_OP_CLR,
};

struct fi_req {
	enum fi_op op;
	int tof;     /* FI_OP_TOF: sensor index 0..5 */
	bool inject; /* TOF/IMU/TACH: true = fault on, false = restore */
};

/* Strict parse of the text after "$FI" ("?" or ":..."). Pure. */
bool fault_inject_parse(const char *args, struct fi_req *out);

/* wifi_cmd/debug-UART dispatcher thread: $FI?/$FI:... */
void fault_inject_cmd(const char *args);

/* Control thread only: spin forever without feeding the watchdog. */
void fault_inject_hang(void) __attribute__((noreturn));

static inline bool fault_inject_active(atomic_val_t bits)
{
	return (atomic_get(&fault_inject_flags) & bits) != 0;
}

static inline bool fault_inject_tof_dead(int idx)
{
	return fault_inject_active(BIT(idx) & FI_TOF_MASK);
}

static inline bool fault_inject_imu_failed(void)
{
	return fault_inject_active(FI_IMU);
}

static inline bool fault_inject_tach_frozen(void)
{
	return fault_inject_active(FI_TACH);
}

static inline void fault_inject_control_tick(void)
{
	if (fault_inject_active(FI_HANG)) {
		fault_inject_hang();
	}
}

#else /* !CONFIG_APP_FAULT_INJECTION */

static inline void fault_inject_cmd(const char *args)
{
	ARG_UNUSED(args);
	wifi_cmd_send("$NAK:disabled\n");
}

static inline bool fault_inject_tof_dead(int idx)
{
	ARG_UNUSED(idx);
	return false;
}

static inline bool fault_inject_imu_failed(void)
{
	return false;
}

static inline bool fault_inject_tach_frozen(void)
{
	return false;
}

static inline void fault_inject_control_tick(void)
{
}

#endif /* CONFIG_APP_FAULT_INJECTION */
