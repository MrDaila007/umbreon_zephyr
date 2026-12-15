#pragma once

#include <stdbool.h>
#include <stdint.h>

/* ─── Main control loop ──────────────────────────────────────────────────── */

void control_init(void);

/* State queries */
bool control_is_running(void);
bool control_is_monitor(void);
bool control_is_countdown(void);

/* Start/stop state machine hooks for command layer */
bool control_request_start(void);
void control_cancel_start_request(void);

/* Commands from wifi_cmd thread */
void control_cmd_start(void);
/* src names the requester for $EV:STOP (wifi, menu, encoder, test). */
void control_cmd_stop(const char *src);
void control_cmd_monitor(void);

/* Manual drive ($DRV command) */
bool control_set_manual(int steer, float speed);
bool control_set_drv_enabled(bool enabled);

bool control_request_recovery(void);
/* True once control_init() has started the control and manual-timeout
 * threads (just before $BOOT:READY). Until then every actuator entry point
 * ($ESC/$SRV/$SRVCAL, $DRVEN/$DRV, start, MONITOR, $TEST) is refused: no
 * thread would release a raw hold, and first-boot ESC calibration may still
 * be running (UMB-39). Stopping is always allowed. */
bool control_is_ready(void);
/* Recovery, battery cutoff or a running $TEST: motion starts are refused. */
bool control_is_busy(void);
/* $TEST start (wifi_async): idle, no cutoff, no test running and no stop
 * since epoch was recorded (test_guard_epoch). Claims the test token
 * atomically with mode entry. */
bool control_try_begin_test(uint32_t epoch);
/* Idle: no RUN/countdown/MONITOR/manual drive, no ToF recovery, no held raw
 * $ESC/$SRV output. Gates $SAVE and $BBOX. */
bool control_is_idle(void);
/* Raw bench output ($ESC us / $SRV deg, already range-checked by the caller):
 * false unless idle; held 500 ms, then ESC neutral + servo center and
 * $EV:STOP,src=raw_timeout (UMB-10). */
bool control_bench_esc(int value);
bool control_bench_servo(int value);
/* $SRVCAL (CONFIG_APP_SERVO_CAL): like control_bench_servo() but the angle
 * is 0..180, not MNP..XNP. Caller validates the range. */
bool control_bench_servo_cal(int angle);

/* Bench ESP flash bridge: succeeds only while the car is idle (see
 * control.c) and then makes control_is_ready() false, so every start, drive,
 * raw output, test and recovery request is refused, until
 * control_flash_unlock(). The control thread and watchdog keep running. */
bool control_try_flash_lock(void);
void control_flash_unlock(void);
