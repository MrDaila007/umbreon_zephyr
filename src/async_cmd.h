#pragma once

#include <stdbool.h>

/* ─── Async command queue (wifi_async worker: countdown, $TEST) ──────────── */
/*
 * Producers: wifi_cmd and debug-UART dispatchers, OLED menu. Consumer: the
 * wifi_async thread (async_cmd_run_next). Every stop source purges the
 * queue (control.c) so queued tests/starts never run after a stop.
 */

/* Queue the countdown worker. False when the queue is full. */
bool async_cmd_queue_start(void);

/* Validate and queue a test: 0, -EINVAL (not a known test name) or -EBUSY
 * (not idle, battery cutoff, a test running, or anything already queued). */
int async_cmd_request_test(const char *name);

/* Drop every queued command (stop sources; safe under control's mutex). */
void async_cmd_purge(void);

/* Run one queued command. wait: block until one arrives. Returns false when
 * nothing was run. */
bool async_cmd_run_next(bool wait);
