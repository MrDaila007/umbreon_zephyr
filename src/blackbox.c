/*
 * blackbox.c — reset-surviving per-tick ring + fault record ($BBOX)
 *
 * Design and ownership: see blackbox.h. The pure bbox_* core takes a store
 * pointer (host-tested); the blackbox_* glue owns the __noinit instance.
 *
 * Cost per control tick: one 20-byte entry write plus a bitwise CRC-32 over
 * the 20 header bytes (~1 us), under a spinlock (IRQ lock on this one core).
 *
 * $BBOX output budget: the WiFi TX path holds 1024 + 512 bytes and drops whole
 * lines when full. $BB lines are <= 65 bytes ($BBF <= ~170), so the dump sends
 * BBOX_DUMP_CHUNK_LINES (<= 520 B) and then sleeps BBOX_DUMP_PAUSE_MS on the
 * calling command thread (~9 KB/s of the ~11.5 KB/s link, leaving room for
 * idle telemetry). 100 entries take ~0.8 s. A frozen session is only
 * released when the TX drop counter did not move during the dump.
 */

#include "blackbox.h"
#include "wifi_cmd.h"
#include "car.h"
#include "tachometer.h"
#include "imu.h"
#include "sensors.h"
#include "tests.h"
#include "settings.h"

#include <zephyr/kernel.h>
#include <zephyr/sys/util.h>
#include <stdio.h>
#include <string.h>

/* Layout is persisted across resets: no padding inside CRC-covered areas. */
_Static_assert(sizeof(struct bbox_entry) == 20, "bbox_entry layout");
_Static_assert(offsetof(struct bbox_header, crc) == 20, "bbox_header layout");
_Static_assert(offsetof(struct bbox_fault, crc) == 56, "bbox_fault layout");

/* ─── Pure core ──────────────────────────────────────────────────────────── */

uint32_t bbox_crc32(const void *data, size_t len)
{
	const uint8_t *p = data;
	uint32_t crc = 0xFFFFFFFFu;

	while (len--) {
		crc ^= *p++;
		for (int k = 0; k < 8; k++) {
			crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
		}
	}
	return ~crc;
}

static uint32_t header_crc(const struct bbox_header *h)
{
	return bbox_crc32(h, offsetof(struct bbox_header, crc));
}

static void seal_header(struct bbox_header *h)
{
	h->crc = header_crc(h);
}

static uint32_t fault_crc(const struct bbox_fault *f)
{
	return bbox_crc32(f, offsetof(struct bbox_fault, crc));
}

bool bbox_header_valid(const struct bbox_store *s)
{
	const struct bbox_header *h = &s->hdr;

	return h->magic == BBOX_MAGIC && h->version == BBOX_VERSION &&
	       h->entry_size == sizeof(struct bbox_entry) &&
	       h->capacity == CONFIG_APP_BLACKBOX_ENTRIES && h->head < h->capacity &&
	       h->count <= h->capacity && h->crc == header_crc(h);
}

bool bbox_fault_valid(const struct bbox_fault *f)
{
	return f->valid == BBOX_FAULT_MAGIC && f->crc == fault_crc(f);
}

static void new_session(struct bbox_store *s, enum fs_reset_cause cause)
{
	s->hdr.head = 0;
	s->hdr.count = 0;
	s->hdr.frozen = 0;
	s->hdr.cause = (uint8_t)cause;
	memset(&s->fault, 0, sizeof(s->fault));
	seal_header(&s->hdr);
}

void bbox_reset(struct bbox_store *s, uint32_t boot_count, enum fs_reset_cause cause)
{
	memset(&s->hdr, 0, sizeof(s->hdr));
	s->hdr.magic = BBOX_MAGIC;
	s->hdr.version = BBOX_VERSION;
	s->hdr.entry_size = sizeof(struct bbox_entry);
	s->hdr.capacity = CONFIG_APP_BLACKBOX_ENTRIES;
	s->hdr.boot_count = boot_count;
	s->sw_reboot = 0;
	new_session(s, cause);
}

bool bbox_take_sw_marker(struct bbox_store *s)
{
	bool set = s->sw_reboot == BBOX_SWRST_MAGIC;

	s->sw_reboot = 0;
	return set;
}

bool bbox_boot(struct bbox_store *s, enum fs_reset_cause cause)
{
	if (!bbox_header_valid(s)) {
		bbox_reset(s, 1, cause);
		return false;
	}
	s->hdr.boot_count++;
	if (!s->hdr.frozen) {
		if (cause == FS_RESET_WATCHDOG || cause == FS_RESET_SOFTWARE ||
		    bbox_fault_valid(&s->fault)) {
			s->hdr.frozen = 1;
			s->hdr.cause = (uint8_t)cause;
		} else {
			new_session(s, cause);
		}
	}
	seal_header(&s->hdr);
	return s->hdr.frozen != 0;
}

void bbox_append(struct bbox_store *s, const struct bbox_entry *e)
{
	struct bbox_header *h = &s->hdr;

	if (h->frozen) {
		return;
	}
	s->ring[h->head] = *e;
	h->head = (uint16_t)((h->head + 1u) % h->capacity);
	if (h->count < h->capacity) {
		h->count++;
	}
	seal_header(h);
}

size_t bbox_count(const struct bbox_store *s)
{
	return s->hdr.count;
}

bool bbox_get(const struct bbox_store *s, size_t i, struct bbox_entry *out)
{
	const struct bbox_header *h = &s->hdr;

	if (i >= h->count) {
		return false;
	}
	size_t oldest = (h->head + h->capacity - h->count) % h->capacity;

	*out = s->ring[(oldest + i) % h->capacity];
	return true;
}

void bbox_store_fault(struct bbox_store *s, unsigned int reason,
		      const struct failsafe_fault_info *info)
{
	struct bbox_fault *f = &s->fault;

	if (s->hdr.frozen && bbox_fault_valid(f)) {
		return; /* keep the evidence that matches the frozen ring */
	}
	memset(f, 0, sizeof(*f));
	f->reason = reason;
	if (info) {
		f->pc = info->pc;
		f->lr = info->lr;
		f->xpsr = info->xpsr;
		f->cfsr = info->cfsr;
		f->hfsr = info->hfsr;
		f->mmfar = info->mmfar;
		f->bfar = info->bfar;
		f->uptime_ms = info->uptime_ms;
		for (size_t i = 0; info->thread && i < BBOX_THREAD_NAME_LEN - 1 && info->thread[i];
		     i++) {
			f->thread[i] = info->thread[i];
		}
	}
	f->valid = BBOX_FAULT_MAGIC;
	f->crc = fault_crc(f);
}

void bbox_release(struct bbox_store *s, enum fs_reset_cause cause)
{
	new_session(s, cause);
}

static int32_t sat_round(float v, int32_t lo, int32_t hi)
{
	if (!(v == v)) { /* NaN */
		return 0;
	}
	if (v <= (float)lo) {
		return lo;
	}
	if (v >= (float)hi) {
		return hi;
	}
	return (int32_t)(v >= 0.0f ? v + 0.5f : v - 0.5f);
}

struct bbox_entry bbox_make_entry(uint32_t ms, int mode, int phase, int steer, int esc_us,
				  float speed_m_s, int min_tof_mm, float yaw_dps,
				  uint32_t tick_us, uint8_t flags)
{
	return (struct bbox_entry){
		.ms = ms,
		.steer = (int16_t)CLAMP(steer, -1000, 1000),
		.esc_us = (uint16_t)CLAMP(esc_us, 0, UINT16_MAX),
		.speed_cm_s = (int16_t)sat_round(speed_m_s * 100.0f, INT16_MIN, INT16_MAX),
		.min_tof_mm = (uint16_t)CLAMP(min_tof_mm, 0, UINT16_MAX),
		.yaw_dps_x10 = (int16_t)sat_round(yaw_dps * 10.0f, INT16_MIN, INT16_MAX),
		.tick_us = (uint16_t)MIN(tick_us, (uint32_t)UINT16_MAX),
		.mode = (uint8_t)CLAMP(mode, 0, UINT8_MAX),
		.phase = (uint8_t)CLAMP(phase, 0, UINT8_MAX),
		.flags = flags,
	};
}

/* ─── Formatting ─────────────────────────────────────────────────────────── */

int bbox_fmt_header(char *buf, size_t n, const struct bbox_store *s)
{
	return snprintf(buf, n, "$BBH:boot=%u,cause=%s,entries=%u,fault=%d,frozen=%d\n",
			(unsigned int)s->hdr.boot_count,
			failsafe_reset_cause_name((enum fs_reset_cause)s->hdr.cause),
			(unsigned int)s->hdr.count, bbox_fault_valid(&s->fault) ? 1 : 0,
			s->hdr.frozen ? 1 : 0);
}

int bbox_fmt_fault(char *buf, size_t n, const struct bbox_fault *f)
{
	char name[BBOX_THREAD_NAME_LEN];
	size_t i = 0;

	/* Protocol-safe name: [A-Za-z0-9_] only, always terminated. */
	for (; i < sizeof(name) - 1 && f->thread[i]; i++) {
		char c = f->thread[i];
		bool ok = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
			  (c >= '0' && c <= '9') || c == '_';
		name[i] = ok ? c : '_';
	}
	name[i] = '\0';
	return snprintf(buf, n,
			"$BBF:reason=%u,pc=0x%08x,lr=0x%08x,xpsr=0x%08x,cfsr=0x%08x,"
			"hfsr=0x%08x,mmfar=0x%08x,bfar=0x%08x,thread=%s,ms=%u\n",
			(unsigned int)f->reason, (unsigned int)f->pc, (unsigned int)f->lr,
			(unsigned int)f->xpsr, (unsigned int)f->cfsr, (unsigned int)f->hfsr,
			(unsigned int)f->mmfar, (unsigned int)f->bfar, name,
			(unsigned int)f->uptime_ms);
}

int bbox_fmt_entry(char *buf, size_t n, const struct bbox_entry *e)
{
	return snprintf(buf, n, "$BB:%u,%u,%u,%d,%u,%d,%u,%d,%u,%u\n", (unsigned int)e->ms,
			e->mode, e->phase, e->steer, e->esc_us, e->speed_cm_s, e->min_tof_mm,
			e->yaw_dps_x10, e->tick_us, e->flags);
}

/* ─── Firmware glue ──────────────────────────────────────────────────────── */

#ifdef CONFIG_APP_BLACKBOX
static struct bbox_store bbox __noinit;
/* Guards appends against the dump; never taken by the fatal handler. */
static struct k_spinlock bbox_lock;
static bool bbox_paused; /* under bbox_lock */
static uint32_t tick_start_cyc; /* control thread */
static enum fs_reset_cause bbox_cause_now; /* this boot */

bool blackbox_take_sw_marker(void)
{
	return bbox_take_sw_marker(&bbox);
}

bool blackbox_boot(enum fs_reset_cause cause)
{
	bbox_cause_now = cause;
	return bbox_boot(&bbox, cause);
}

bool blackbox_has_fault(void)
{
	return bbox_fault_valid(&bbox.fault);
}

void blackbox_tick_begin(void)
{
	tick_start_cyc = k_cycle_get_32();
}

void blackbox_tick(const struct dbg_tick_info *info)
{
	uint32_t tick_us = (uint32_t)k_cyc_to_us_floor64(k_cycle_get_32() - tick_start_cyc);
	struct car_pid_debug pid;
	int d[SENSOR_COUNT];
	int min_mm = INT32_MAX;

	car_pid_get_debug(&pid);
	sensors_get_distances(d);
	for (int i = 0; i < SENSOR_COUNT; i++) {
		min_mm = MIN(min_mm, d[i]);
	}
	uint8_t flags = (info->cutoff ? BBOX_F_CUTOFF : 0) |
			(info->mode == DBG_MODE_RECOVERY ? BBOX_F_RECOVERY : 0) |
			(info->drv ? BBOX_F_DRV : 0) | (tests_is_active() ? BBOX_F_TEST : 0) |
			(sensors_online_count() < SENSOR_COUNT ? BBOX_F_SNS_LOST : 0);
	struct bbox_entry e = bbox_make_entry((uint32_t)k_uptime_get(), info->mode,
					      info->mnv_phase, pid.steer, pid.esc_us,
					      taho_peek_control_speed(), min_mm, imu_get_yaw_rate(),
					      tick_us, flags);

	k_spinlock_key_t key = k_spin_lock(&bbox_lock);

	if (!bbox_paused) {
		bbox_append(&bbox, &e);
	}
	k_spin_unlock(&bbox_lock, key);
}

void blackbox_record_fault(unsigned int reason, const struct failsafe_fault_info *info)
{
	bbox_store_fault(&bbox, reason, info);
}

void blackbox_mark_sw_reboot(void)
{
	bbox.sw_reboot = BBOX_SWRST_MAGIC;
}

static void dump_line(const char *line, unsigned int *lines)
{
	wifi_cmd_send(line);
	if (++*lines % BBOX_DUMP_CHUNK_LINES == 0) {
		k_msleep(BBOX_DUMP_PAUSE_MS);
	}
}

void blackbox_cmd_dump(void)
{
	char line[BBOX_LINE_MAX];
	unsigned int lines = 0;
	k_spinlock_key_t key = k_spin_lock(&bbox_lock);

	if (bbox_paused) { /* another command thread is dumping */
		k_spin_unlock(&bbox_lock, key);
		wifi_cmd_send("$NAK:busy\n");
		return;
	}
	bbox_paused = true; /* the ring is stable from here on */
	k_spin_unlock(&bbox_lock, key);

	uint32_t drops = wifi_cmd_tx_drops();

	bbox_fmt_header(line, sizeof(line), &bbox);
	dump_line(line, &lines);
	if (bbox_fault_valid(&bbox.fault)) {
		bbox_fmt_fault(line, sizeof(line), &bbox.fault);
		dump_line(line, &lines);
	}
	for (size_t i = 0; i < bbox_count(&bbox); i++) {
		struct bbox_entry e;

		if (bbox_get(&bbox, i, &e)) {
			bbox_fmt_entry(line, sizeof(line), &e);
			dump_line(line, &lines);
		}
	}
	wifi_cmd_send("$BBEND\n");

	key = k_spin_lock(&bbox_lock);
	if (bbox.hdr.frozen && wifi_cmd_tx_drops() == drops) {
		bbox_release(&bbox, bbox_cause_now);
	}
	bbox_paused = false;
	k_spin_unlock(&bbox_lock, key);
}
#else
void blackbox_cmd_dump(void)
{
	wifi_cmd_send("$NAK:disabled\n");
}
#endif
