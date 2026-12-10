#pragma once

#include <stdbool.h>

/* ─── Car control: PWM servo + ESC ────────────────────────────────────────── */

void car_init(void);

/* Steering: -1000 (left) … +1000 (right) */
void car_write_steer(int s);

/* Direct servo angle write (0–180°) for calibration */
void car_write_servo_raw(int angle);

/* Direct ESC µs write (1000–2000) for calibration */
void car_write_esc_us(int us);

/* Raw speed: -1000 … +1000, bypasses PID */
void car_write_speed(int s);

/* Set target speed for PID (m/s) */
void car_write_speed_ms(float target);

/* Run PID control tick — call from control loop */
void car_pid_control(void);

/* Last ESC pulse command in microseconds. */
int car_get_esc_us(void);

/* Read-only PID/actuator debug snapshot for telemetry. Written by the PID
 * owner (control thread); fields are individually word-sized, not a coherent
 * transaction across concurrent resets. No side effects. */
struct car_pid_debug {
	float target;      /* requested target speed (m/s) */
	float ref_applied; /* slew-limited PID setpoint (m/s) */
	float filtered;    /* PID count-based filtered speed (m/s) */
	float p;           /* last tick P term contribution (ESC us) */
	float i;           /* last tick I term contribution (ESC us) */
	float d;           /* last tick D term contribution (ESC us) */
	int esc_us;        /* last ESC pulse (us) */
	int steer;         /* last steering request before servo reverse */
};
void car_pid_get_debug(struct car_pid_debug *out);

/* PID state reset */
void car_pid_reset(void);

/* Fatal-error handler only: ESC then servo to neutral via direct PWM
 * cycle writes. No locks, no logging; safe with interrupts locked. */
void car_failsafe_neutral(void);

/* ESC calibration: max → min → neutral */
void car_run_calibration(void);
