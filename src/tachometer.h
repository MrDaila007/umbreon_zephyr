#pragma once

#include <stdbool.h>
#include <stdint.h>

/* ─── Tachometer: Hall sensor on GP13, 2 magnets/rev (RISING edge interrupt) ── */

void taho_init(void);

/* Get current filtered speed in m/s */
float taho_get_speed(void);

/* Last filtered count-based speed without advancing the window/EMA.
 * Returns 0 when no pulse arrived for >500 ms. Safe for telemetry readers. */
float taho_peek_speed(void);

/* Pulse interval speed aged since the last pulse; above 10 m/s use filtered speed. */
float taho_get_instant_speed(void);

/* taho_get_instant_speed() without side effects: spikes use taho_peek_speed(). */
float taho_peek_instant_speed(void);

/* Stale window of the PID speed reading: at 1 s the pulse-interval estimate
 * is ~0.094 m/s (2 pulses/rev, 60 mm wheel), below the 0.12 launch floor. */
#define TAHO_PID_STALE_US 1000000U

/* Consecutive implausible PID readings held at the previous measurement
 * before the caller falls back to the per-tick pulse count. */
#define TAHO_PID_HOLD_MS 240U /* UMB-64: 3 ticks at the 80 ms reference period */

/* Pulse-interval speed for the speed PID: pure (no mutex, no count/EMA window),
 * 0 after TAHO_PID_STALE_US without a pulse. Returns false and leaves *out
 * untouched when the reading is implausible (>10 m/s, EMI double pulse); the
 * caller should hold its previous measurement (see TAHO_PID_HOLD_MS).
 * Plausibility is judged on the last interval alone, so the reading stays
 * implausible until a pulse with a plausible interval arrives. */
bool taho_peek_pid_speed(float *out);

/* The estimate the control loop feeds to the speed PID and stall/maneuver
 * checks (instant with CONFIG_APP_CONTROL_INSTANT_TACHOMETER, else count/EMA;
 * mirrors control_taho_get_speed()), without side effects. Use this for
 * telemetry that must show what the PID saw ($D1, black box, $PID). */
float taho_peek_control_speed(void);

/* Get raw pulse count (atomic) */
uint32_t taho_get_count(void);

/* Get µs since last pulse */
uint32_t taho_time_since_last_us(void);

/* Reset counters (for tests) */
void taho_reset(void);

/* Runtime update of ISR glitch filter threshold (µs) */
void taho_set_glitch_filter_us(uint32_t us);
