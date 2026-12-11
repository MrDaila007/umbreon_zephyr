#pragma once

#include <stdbool.h>
#include <stdint.h>

/* ─── VL53L0X ToF sensor array (6 sensors on I2C1) ───────────────────────── */

void sensors_init(void);

/* sensors_init starts the sole periodic acquisition worker after initialization.
 * Driver operations (including recovery/scan) serialize separately from readers.
 * Counters wrap modulo 2^32; timestamps are host uptime, not exposure times. */
struct sensor_sample_info {
	int64_t last_read_ms;
	uint32_t sequence;
	uint32_t attempts;
	uint32_t not_ready;
	uint32_t errors;
	uint32_t invalid_range;
	uint32_t timing_budget_us;
	uint8_t range_status;
	bool available; /* complete sample since initialization/last recovery */
};

#define SENSOR_SCAN_HIST_BINS 8
struct sensors_snapshot {
	int distances[6]; /* millimeters; 9999 sentinel, unchanged ordering */
	struct sensor_sample_info sample[6];
	int online;
	bool recovery;
	bool recovering;
	uint32_t restarts;
	int64_t last_scan_ms;
	uint32_t scans;
	uint32_t overruns;
	uint32_t last_scan_us;
	uint32_t min_scan_us;
	uint32_t max_scan_us;
	uint64_t total_scan_us;
	/* <=0.5, 1, 2, 5, 10, 20, 50 ms and >50 ms. Excludes mutex wait. */
	uint32_t scan_hist[SENSOR_SCAN_HIST_BINS];
	int64_t max_wait_ms;
};

void sensors_get_snapshot(struct sensors_snapshot *out);

/* Get number of successfully initialized sensors */
int sensors_online_count(void);

/* True when sensor polling detected stale/error state requiring a safe stop
 * and full ToF array recovery from the control thread. */
bool sensors_recovery_needed(void);

/* True while a retry of the array recovery is deferred after a failed or
 * aborted one (500 ms, 1 s, then 2 s apart; success resets). Control stays
 * stopped meanwhile (the array is not-valid, so sensors_recovery_needed()
 * stays true) but must not restart or report recovery events. */
bool sensors_recovery_backoff(void);

/* Restart and verify the full ToF array. Intended to be called while stopped. */
bool sensors_recover_all(void);

/* Total automatic VL53L0X restarts since boot. */
uint32_t sensors_restart_count(void);

/* Probe expected VL53L0X I2C addresses.
 * Bit0..5 map to 0x30..0x35; bit6 maps to default 0x29. */
uint8_t sensors_i2c_scan_mask(void);
/* Same probe; returns -EBUSY when the bus is stuck (slow failed transfer).
 * *mask is then partial: bits not probed read 0 but are not "absent". */
int sensors_i2c_scan(uint8_t *mask);
int sensors_i2c_scan_count(void);

/* Snapshot readers never wait for driver operations/recovery. */
void sensors_get_distances(int out[6]);
