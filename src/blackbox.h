#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "debug_trace.h"
#include "failsafe.h"

/* ─── Black box: per-tick ring + fault record in reset-surviving RAM ──────── */
/*
 * Storage lives in a __noinit section: Zephyr does not zero it at boot, so it
 * survives watchdog and sys_reboot() resets as long as SRAM stays powered
 * [ASSUMED for the RP2350 bootrom; needs bench confirmation]. Power-on leaves
 * random contents, which the magic/version/CRC check rejects.
 *
 * Ownership: only the control thread appends (blackbox_tick). The fatal
 * handler only writes the fault record and the reboot marker. The $BBOX dump
 * (wifi_cmd/debug UART thread) pauses appends under a spinlock and reads a
 * stable ring. After a watchdog/software/fault reset the previous session is
 * frozen (no appends, no RAM copy) until it has been dumped without TX drops.
 */

#define BBOX_MAGIC 0x58424255u       /* "UBBX" */
#define BBOX_VERSION 1u
#define BBOX_FAULT_MAGIC 0x544c4146u /* "FALT" */
#define BBOX_SWRST_MAGIC 0x54535253u /* "SRST" */
#define BBOX_THREAD_NAME_LEN 16

#ifndef CONFIG_APP_BLACKBOX_ENTRIES
#define CONFIG_APP_BLACKBOX_ENTRIES 100 /* layout only; APP_BLACKBOX=n */
#endif

/* Entry flag bits. */
#define BBOX_F_CUTOFF 0x01u   /* battery cutoff latched */
#define BBOX_F_RECOVERY 0x02u /* ToF recovery tick */
#define BBOX_F_DRV 0x04u      /* $DRVEN manual drive enabled */
#define BBOX_F_TEST 0x08u     /* $TEST running on wifi_async */
#define BBOX_F_SNS_LOST 0x10u /* fewer than 6 ToF sensors online */

/* One control tick, 20 bytes. Values saturate at the field limits.
 * ms: uptime (wraps after 49.7 days); steer: request -1000..1000 before
 * servo reverse; esc_us: last ESC pulse; speed_cm_s: filtered tachometer
 * speed x100 (m/s -> cm/s); min_tof_mm: smallest of the 6 ToF distances
 * (9999 = no target); yaw_dps_x10: filtered yaw rate in 0.1 deg/s;
 * tick_us: control tick body duration; mode: enum dbg_mode; phase:
 * enum mnv_phase; flags: BBOX_F_*. */
struct bbox_entry {
	uint32_t ms;
	int16_t steer;
	uint16_t esc_us;
	int16_t speed_cm_s;
	uint16_t min_tof_mm;
	int16_t yaw_dps_x10;
	uint16_t tick_us;
	uint8_t mode;
	uint8_t phase;
	uint8_t flags;
	uint8_t reserved;
};

struct bbox_fault {
	uint32_t valid; /* BBOX_FAULT_MAGIC */
	uint32_t reason;
	uint32_t pc;
	uint32_t lr;
	uint32_t xpsr;
	uint32_t cfsr;
	uint32_t hfsr;
	uint32_t mmfar;
	uint32_t bfar;
	uint32_t uptime_ms;
	char thread[BBOX_THREAD_NAME_LEN]; /* NUL-terminated */
	uint32_t crc;                      /* CRC-32 of the fields above */
};

struct bbox_header {
	uint32_t magic;
	uint16_t version;
	uint16_t entry_size;
	uint16_t capacity;
	uint16_t head;  /* next write slot */
	uint16_t count; /* valid entries, <= capacity */
	uint8_t frozen; /* previous session kept for $BBOX */
	uint8_t cause;  /* enum fs_reset_cause of the boot that owns the ring */
	uint32_t boot_count;
	uint32_t crc; /* CRC-32 of the fields above */
};

struct bbox_store {
	struct bbox_header hdr;
	struct bbox_fault fault;
	uint32_t sw_reboot; /* BBOX_SWRST_MAGIC: fail-safe requested the reboot */
	struct bbox_entry ring[CONFIG_APP_BLACKBOX_ENTRIES];
};

/* ── Pure core (host-tested); callers provide any locking. ─────────────── */
uint32_t bbox_crc32(const void *data, size_t len);
bool bbox_header_valid(const struct bbox_store *s);
/* New empty session; fault record and reboot marker cleared. */
void bbox_reset(struct bbox_store *s, uint32_t boot_count, enum fs_reset_cause cause);
/* Returns true and clears the marker when the last reset was requested by
 * the fail-safe handler. */
bool bbox_take_sw_marker(struct bbox_store *s);
/* Validate after reset. Invalid -> fresh store (boot 1). Valid -> boot_count+1
 * and, for watchdog/software resets or a stored fault, freeze the previous
 * session; an already frozen session stays frozen. Returns frozen. */
bool bbox_boot(struct bbox_store *s, enum fs_reset_cause cause);
/* Append one entry; ignored while frozen. */
void bbox_append(struct bbox_store *s, const struct bbox_entry *e);
size_t bbox_count(const struct bbox_store *s);
/* i = 0 is the oldest entry. Returns false when out of range. */
bool bbox_get(const struct bbox_store *s, size_t i, struct bbox_entry *out);
bool bbox_fault_valid(const struct bbox_fault *f);
/* Fill and seal the fault record. A frozen session keeps its first fault. */
void bbox_store_fault(struct bbox_store *s, unsigned int reason,
		      const struct failsafe_fault_info *info);
/* After a complete dump: drop the frozen session and start a new one owned
 * by the current boot's reset cause. */
void bbox_release(struct bbox_store *s, enum fs_reset_cause cause);
/* Saturating conversion from control-tick values to an entry. */
struct bbox_entry bbox_make_entry(uint32_t ms, int mode, int phase, int steer, int esc_us,
				  float speed_m_s, int min_tof_mm, float yaw_dps,
				  uint32_t tick_us, uint8_t flags);

/* Line formatting for $BBOX; return snprintf() semantics. */
int bbox_fmt_header(char *buf, size_t n, const struct bbox_store *s);
int bbox_fmt_fault(char *buf, size_t n, const struct bbox_fault *f);
int bbox_fmt_entry(char *buf, size_t n, const struct bbox_entry *e);

/* Longest $BBF line is ~170 bytes (all fields at their maximum width). */
#define BBOX_LINE_MAX 192

/* Lines sent between pauses of the $BBOX dump (see blackbox.c). */
#define BBOX_DUMP_CHUNK_LINES 8
#define BBOX_DUMP_PAUSE_MS 60

/* $BBOX command (wifi_cmd/debug UART thread). Caller enforces "control idle".
 * Disabled builds answer $NAK:disabled. */
void blackbox_cmd_dump(void);

#ifdef CONFIG_APP_BLACKBOX
/* Main thread at boot, before control starts. */
bool blackbox_take_sw_marker(void);
bool blackbox_boot(enum fs_reset_cause cause);
bool blackbox_has_fault(void);
/* Control thread only. */
void blackbox_tick_begin(void);
void blackbox_tick(const struct dbg_tick_info *info);
/* Fatal-error context (interrupts locked): no locks, no kernel calls. */
void blackbox_record_fault(unsigned int reason, const struct failsafe_fault_info *info);
void blackbox_mark_sw_reboot(void);
#else
static inline bool blackbox_take_sw_marker(void)
{
	return false;
}
static inline bool blackbox_boot(enum fs_reset_cause cause)
{
	(void)cause;
	return false;
}
static inline bool blackbox_has_fault(void)
{
	return false;
}
static inline void blackbox_tick_begin(void)
{
}
static inline void blackbox_tick(const struct dbg_tick_info *info)
{
	(void)info;
}
static inline void blackbox_record_fault(unsigned int reason,
					 const struct failsafe_fault_info *info)
{
	(void)reason;
	(void)info;
}
static inline void blackbox_mark_sw_reboot(void)
{
}
#endif
