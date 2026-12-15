/*
 * wifi_cmd.c — UART1 WiFi command protocol + debug console
 *
 * Ported from Umbreon_roborace.ino: process_commands(), dispatch_command()
 *
 * Architecture:
 *   - UART1 (GP4/GP5) IRQ callback fills a ring buffer
 *   - UART0 (GP16/GP17) polling RX accepts the same $ commands for debug
 *   - Dedicated thread wakes on any RX byte; line_rx.c assembles lines
 *     (over-long/overrun lines are dropped whole -> $NAK:overflow, UMB-9)
 *   - Commands that affect control loop are sent via k_msgq
 *   - UART0 (GP16/GP17) remains the debug console / LOG output
 *
 * Debug console commands ($LOG, $SNS, $IMU, $PID, $SYS, $DIAG, $HELP)
 */

#include "wifi_cmd.h"
#include "settings.h"
#include "car.h"
#include "tachometer.h"
#include "sensors.h"
#include "imu.h"
#include "battery.h"
#include "control.h"
#include "tests.h"
#include "display.h"
#include "display_hal.h"
#include "encoder.h"
#include "version.h"
#include "buzzer.h"
#include "debug_trace.h"
#include "tx_ring.h"
#include "failsafe.h"
#include "blackbox.h"
#include "async_cmd.h"
#include "fault_inject.h"
#include "line_rx.h"
#include "cmd_parse.h"
#ifdef CONFIG_APP_ESP_FLASH_BRIDGE
#include "esp_flash_bridge.h"
#endif

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/logging/log.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "wifi_cipher.h"
#include <stdarg.h>
#include <errno.h>
#include <math.h>

LOG_MODULE_REGISTER(wifi_cmd, LOG_LEVEL_INF);

/* ─── UART devices ────────────────────────────────────────────────────────── */
static const struct device *uart_dev;
#if IS_ENABLED(CONFIG_APP_DEBUG_UART_CMD)
static const struct device *debug_uart_dev;
#endif

/* ─── Ring buffer for UART RX ─────────────────────────────────────────────── */
#define RX_BUF_SIZE 512
static uint8_t rx_buf[RX_BUF_SIZE];
static volatile uint16_t rx_head;
static volatile uint16_t rx_tail;

/* Overrun hand-off (UMB-9). The ISR sets rx_gap when the ring is full and
 * then queues nothing until the thread has consumed every earlier byte and
 * reported the lost line; input resumes at the next line start (rx_skip_line,
 * ISR-owned). So a line is either delivered whole or dropped whole. */
static atomic_t rx_gap = ATOMIC_INIT(0);
static bool rx_skip_line;
/* Set by wifi_cmd_uart1_resume() while the UART1 RX IRQ is still off:
 * rx_reset_mark is the ring index of the first byte received after resume.
 * The wifi_cmd thread (sole owner of cmd_rx and rx_tail) drops its
 * half-assembled pre-suspend line exactly when it reaches that index, so a
 * line that starts after resume is never dropped, whatever the thread was
 * doing when resume ran. Mark is written before the flag. */
#ifdef CONFIG_APP_ESP_FLASH_BRIDGE
static volatile uint16_t rx_reset_mark;
static atomic_t rx_reset_pending = ATOMIC_INIT(0);
#endif

/* Semaphore: ISR posts whenever it received any byte */
static K_SEM_DEFINE(rx_data_sem, 0, 1);

/* ─── Command line buffer (wifi_cmd thread only) ─────────────────────────── */
#define CMD_BUF_SIZE 512
static char cmd_buf[CMD_BUF_SIZE];
static struct line_rx cmd_rx = { .buf = cmd_buf, .cap = CMD_BUF_SIZE };

/* ─── Async TX ring buffer ───────────────────────────────────────────────── */
#define TX_BUF_SIZE 1024
static uint8_t tx_buf[TX_BUF_SIZE];
static volatile uint16_t tx_head;  /* written by threads (under mutex) */
static volatile uint16_t tx_tail;  /* written by ISR only */
static K_MUTEX_DEFINE(tx_mutex);
static K_MUTEX_DEFINE(cfg_get_mutex);

/* ─── TX overflow ring buffer (absorbs bursts when main ring is full) ───── */
#define OVF_BUF_SIZE 512
static uint8_t ovf_buf[OVF_BUF_SIZE];
static volatile uint16_t ovf_head;  /* written by threads (under tx_mutex) */
static volatile uint16_t ovf_tail;  /* written by ISR only */
/* Whole messages dropped because ring + overflow lacked room. */
static atomic_t tx_drops = ATOMIC_INIT(0);

/* ─── Debug log flag ──────────────────────────────────────────────────────── */
static volatile bool log_on;

/* ─── WiFi connection state (parsed from ESP #WIFISTATUS replies) ────────── */
/* ─── Thread ──────────────────────────────────────────────────────────────── */
static K_THREAD_STACK_DEFINE(wifi_stack, CONFIG_APP_WIFI_CMD_STACK_SIZE);
static struct k_thread wifi_thread_data;

#if IS_ENABLED(CONFIG_APP_DEBUG_UART_CMD)
static K_THREAD_STACK_DEFINE(debug_uart_stack, CONFIG_APP_DEBUG_UART_STACK_SIZE);
static struct k_thread debug_uart_thread_data;
#endif

#if IS_ENABLED(CONFIG_APP_WIFI_DEBUG_UART_MIRROR) || defined(CONFIG_APP_ESP_FLASH_BRIDGE)
static K_MUTEX_DEFINE(debug_uart_tx_mutex);
#endif

#ifdef CONFIG_APP_ESP_FLASH_BRIDGE
/* True while the flash bridge owns UART1 (suspend/resume below). Written
 * under tx_mutex by the UART0 debug thread; read under tx_mutex. */
static volatile bool uart1_suspended;
#endif

static void dispatch_command(const char *line);
static void uart_isr(const struct device *dev, void *user_data);

/* One line_rx result from a command UART. Lines that overflowed or were cut
 * by an RX overrun are never dispatched; the sender gets one $NAK:overflow.
 * NUL-corrupted lines are dropped silently like any other non-command line. */
static void handle_rx_result(struct line_rx *rx, enum line_rx_result r, bool esp)
{
	if (r == LINE_RX_OVERFLOW) {
		wifi_cmd_send("$NAK:overflow\n");
	} else if (r == LINE_RX_LINE) {
		if (rx->buf[0] == '$') {
#ifdef CONFIG_APP_ESP_FLASH_BRIDGE
			/* UART0 only (never WiFi): $ESPFLASH / $ESPRST. May block the
			 * calling debug thread for the whole flash session. */
			if (!esp && esp_flash_bridge_cmd(rx->buf)) {
				/* Whatever the bridge left half-assembled is stale. */
				line_rx_init(rx, rx->buf, rx->cap);
				return;
			}
#endif
			dispatch_command(rx->buf);
		} else if (esp && rx->len >= 2 && rx->buf[0] == '#' && rx->buf[1] == ' ') {
			wifi_status_update(rx->buf);
		}
	}
}

/* ─── Async command worker (long-running commands, async_cmd.c) ─────────── */
static K_THREAD_STACK_DEFINE(wifi_async_stack, CONFIG_APP_WIFI_ASYNC_STACK_SIZE);
static struct k_thread wifi_async_thread_data;

static void wifi_async_thread(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	while (1) {
		(void)async_cmd_run_next(true);
	}
}

/* Every motion source (WiFi and OLED menu) that has a helper checks here;
 * the dispatcher only covers the raw commands without a menu path. */
static bool refuse_not_ready(void)
{
	if (control_is_ready()) {
		return false;
	}
	wifi_cmd_send("$NAK:not_ready\n");
	return true;
}

/* $TEST and menu tests: known names only, idle only (UMB-1). */
static bool request_test(const char *name)
{
	if (refuse_not_ready()) {
		return false;
	}
	int rc = async_cmd_request_test(name);

	if (rc != 0) {
		wifi_cmd_send(rc == -EINVAL ? "$NAK:unknown_test\n" : "$NAK:busy\n");
	}
	return rc == 0;
}

/* ─── Async TX helpers ────────────────────────────────────────────────────── */

#if IS_ENABLED(CONFIG_APP_WIFI_DEBUG_UART_MIRROR) || defined(CONFIG_APP_ESP_FLASH_BRIDGE)
/* True while the flash bridge owns UART0: the telemetry mirror must stay off.
 * Read and written under debug_uart_tx_mutex, so a mirror write that already
 * passed the check completes before wifi_cmd_uart1_suspend() returns, and none
 * starts after it. */
static bool console_muted;

static void debug_uart_write(const char *str, bool force)
{
	if (!debug_uart_dev) {
		return;
	}

	k_mutex_lock(&debug_uart_tx_mutex, K_FOREVER);
	if (force || !console_muted) {
		for (const char *p = str; *p; p++) {
			uart_poll_out(debug_uart_dev, (unsigned char)*p);
		}
	}
	k_mutex_unlock(&debug_uart_tx_mutex);
}

static void __maybe_unused debug_uart_send(const char *str)
{
	debug_uart_write(str, false);
}
#endif

void wifi_cmd_send(const char *str)
{
#ifdef CONFIG_APP_ESP_FLASH_BRIDGE
	if (uart1_suspended) { /* bridge owns UART1 and UART0: stay silent */
		return;
	}
#endif
#if IS_ENABLED(CONFIG_APP_WIFI_DEBUG_UART_MIRROR)
	debug_uart_send(str);
#endif

	if (!uart_dev) {
		return;
	}

	k_mutex_lock(&tx_mutex, K_FOREVER);

#ifdef CONFIG_APP_ESP_FLASH_BRIDGE
	if (uart1_suspended) {
		k_mutex_unlock(&tx_mutex);
		return;
	}
#endif

	/* Heads are producer-owned (tx_mutex); tails may advance in the ISR
	 * meanwhile, which only frees space. All-or-nothing: a message either
	 * fits completely (FIFO across main ring then overflow) or is dropped
	 * whole and counted — never a truncated line. */
	struct tx_ring ring = { tx_buf, TX_BUF_SIZE, tx_head, tx_tail };
	struct tx_ring ovf = { ovf_buf, OVF_BUF_SIZE, ovf_head, ovf_tail };

	if (tx_ring_enqueue_all(&ring, &ovf, (const uint8_t *)str, strlen(str))) {
		compiler_barrier(); /* publish data before heads */
		tx_head = ring.head;
		ovf_head = ovf.head;
	} else {
		atomic_inc(&tx_drops);
	}

	/* Kick TX IRQ — ISR will drain both buffers */
	uart_irq_tx_enable(uart_dev);

	k_mutex_unlock(&tx_mutex);
}

#ifdef CONFIG_APP_ESP_FLASH_BRIDGE
void wifi_cmd_uart1_suspend(void)
{
	if (!uart_dev) {
		return;
	}
	k_mutex_lock(&debug_uart_tx_mutex, K_FOREVER);
	console_muted = true; /* waits for any in-flight mirror write */
	k_mutex_unlock(&debug_uart_tx_mutex);
	k_mutex_lock(&tx_mutex, K_FOREVER);
	uart1_suspended = true;
	uart_irq_tx_disable(uart_dev);
	uart_irq_rx_disable(uart_dev);
	/* ISR is off: drop queued telemetry so it cannot reach the ESP later.
	 * (tails are ISR-owned, heads are ours under tx_mutex.) */
	tx_tail = tx_head;
	ovf_tail = ovf_head;
	k_mutex_unlock(&tx_mutex);
}

void wifi_cmd_uart1_resume(void)
{
	if (!uart_dev) {
		return;
	}
	k_mutex_lock(&tx_mutex, K_FOREVER);
	uart_irq_callback_set(uart_dev, uart_isr);
	rx_skip_line = false; /* ISR-owned, but the RX IRQ is off here */
	rx_reset_mark = rx_head; /* stable: the RX IRQ is off */
	compiler_barrier();
	atomic_set(&rx_reset_pending, 1); /* before the RX IRQ can queue a byte */
	uart_irq_rx_enable(uart_dev);
	uart1_suspended = false;
	k_mutex_unlock(&tx_mutex);
	k_mutex_lock(&debug_uart_tx_mutex, K_FOREVER);
	console_muted = false;
	k_mutex_unlock(&debug_uart_tx_mutex);
}

void wifi_cmd_console_send(const char *str)
{
	debug_uart_write(str, true);
}
#endif

uint32_t wifi_cmd_tx_drops(void)
{
	return (uint32_t)atomic_get(&tx_drops);
}

void wifi_cmd_printf(const char *fmt, ...)
{
	char buf[384];
	va_list args;
	va_start(args, fmt);
	vsnprintf(buf, sizeof(buf), fmt, args);
	va_end(args);
	wifi_cmd_send(buf);
}

void wifi_log(const char *fmt, ...)
{
	if (!log_on || !uart_dev) {
		return;
	}
	char buf[256];
	int n = snprintf(buf, sizeof(buf), "$L:");
	va_list args;
	va_start(args, fmt);
	n += vsnprintf(buf + n, sizeof(buf) - n, fmt, args);
	va_end(args);
	/* Ensure newline */
	if (n > 0 && n < (int)sizeof(buf) - 1 && buf[n - 1] != '\n') {
		buf[n++] = '\n';
		buf[n] = '\0';
	}
	wifi_cmd_send(buf);
}

bool wifi_log_enabled(void)
{
	return log_on;
}

#if IS_ENABLED(CONFIG_APP_DEBUG_UART_CMD)
static void debug_uart_thread(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	char line[CMD_BUF_SIZE];
	struct line_rx rx;

	line_rx_init(&rx, line, sizeof(line));
	while (1) {
		unsigned char c;
		if (uart_poll_in(debug_uart_dev, &c) != 0) {
			/* Polled RX: the PL011 FIFO holds 32 bytes = 2.8 ms at
			 * 115200, so the idle sleep must stay below that or long
			 * lines lose bytes (bench 2026-12-10: 5 ms dropped bytes
			 * of every burst > ~60 bytes, e.g. a full $SET). */
			k_msleep(1);
			continue;
		}
		handle_rx_result(&rx, line_rx_feed(&rx, c), false);
	}
}
#endif

/* ─── Ring buffer helpers ─────────────────────────────────────────────────── */

static inline bool rb_empty(void)
{
	return rx_head == rx_tail;
}

static inline bool rb_get(uint8_t *c)
{
	if (rb_empty()) {
		return false;
	}
	*c = rx_buf[rx_tail];
	compiler_barrier(); /* read the slot before releasing it to the ISR */
	rx_tail = (rx_tail + 1) % RX_BUF_SIZE;
	return true;
}

/* Thread: feed every queued byte; report an ISR overrun only after all bytes
 * queued before it were consumed (the ISR queues nothing while rx_gap). */
static void rx_drain(void)
{
	for (;;) {
		bool gap = atomic_get(&rx_gap) != 0;
		uint8_t c;

		while (!rb_empty()) {
#ifdef CONFIG_APP_ESP_FLASH_BRIDGE
			/* Boundary between pre-resume and post-resume bytes. */
			if (atomic_get(&rx_reset_pending) != 0 && rx_tail == rx_reset_mark) {
				atomic_set(&rx_reset_pending, 0);
				line_rx_init(&cmd_rx, cmd_buf, CMD_BUF_SIZE);
			}
#endif
			if (!rb_get(&c)) {
				break;
			}
			handle_rx_result(&cmd_rx, line_rx_feed(&cmd_rx, c), true);
		}
		if (gap) {
			handle_rx_result(&cmd_rx, line_rx_overrun(&cmd_rx), true);
			atomic_set(&rx_gap, 0);
			return;
		}
		if (atomic_get(&rx_gap) == 0) {
			return;
		}
		/* Overrun raised while draining: consume the rest, then report. */
	}
}

/* ISR only: queue one byte or drop it whole-line (see rx_gap). */
static void rx_isr_byte(uint8_t c)
{
	bool eol = c == '\n' || c == '\r';

	if (atomic_get(&rx_gap) != 0 || rx_skip_line) {
		rx_skip_line = !eol; /* resume at the next line start */
		return;
	}
	uint16_t next = (rx_head + 1) % RX_BUF_SIZE;
	if (next == rx_tail) {
		rx_skip_line = !eol;
		atomic_set(&rx_gap, 1);
		return;
	}
	rx_buf[rx_head] = c;
	compiler_barrier(); /* publish data before head */
	rx_head = next;
}

/* ─── UART ISR ────────────────────────────────────────────────────────────── */

static void uart_isr(const struct device *dev, void *user_data)
{
	ARG_UNUSED(user_data);

	if (!uart_irq_update(dev)) {
		return;
	}

	/* ── RX: wake the thread on any byte, not only '\n' (UMB-9) ──────── */
	bool received = false;
	while (uart_irq_rx_ready(dev)) {
		uint8_t c;
		int len = uart_fifo_read(dev, &c, 1);
		if (len != 1) {
			continue;
		}
		rx_isr_byte(c);
		received = true;
	}
	if (received) {
		k_sem_give(&rx_data_sem);
	}

	/* ── TX — drain main ring, then overflow ─────────────────────────── */
	if (uart_irq_tx_ready(dev)) {
		uint16_t t = tx_tail;
		uint16_t h = tx_head;

		if (t != h) {
			/* Drain main ring */
			uint16_t len = (h > t) ? (h - t)
						: (TX_BUF_SIZE - t);
			int sent = uart_fifo_fill(dev, &tx_buf[t], len);
			if (sent > 0) {
				tx_tail = (t + sent) % TX_BUF_SIZE;
			}
		} else {
			/* Main ring empty — drain overflow */
			uint16_t ot = ovf_tail;
			uint16_t oh = ovf_head;
			if (ot != oh) {
				uint16_t len = (oh > ot) ? (oh - ot)
							 : (OVF_BUF_SIZE - ot);
				int sent = uart_fifo_fill(dev, &ovf_buf[ot], len);
				if (sent > 0) {
					ovf_tail = (ot + sent) % OVF_BUF_SIZE;
				}
			} else {
				uart_irq_tx_disable(dev);
			}
		}
	}
}

/* ─── SET command parser ──────────────────────────────────────────────────── */

/* ─── GET response ────────────────────────────────────────────────────────── */

/* Float keys print with %.6g: any value typed with up to 6 significant digits
 * survives a $GET -> $SET round trip bit-identically (a web UI Read->Write
 * must not change settings; %.1f once turned SPD1 0.48 into 0.5). */
static void cmd_get(void)
{
	struct car_settings c;
	static char out[1024];

	settings_get_copy(&c);
	k_mutex_lock(&cfg_get_mutex, K_FOREVER);

	/* Settable keys come from shared/settings_params.def; the read-only
	 * IMU/DBG/SNS/SMX/FWV tail is appended here. */
	int n = snprintf(out, sizeof(out), "$CFG:");
	int body = settings_format_cfg(&c, out + n, sizeof(out) - (size_t)n);
	if (body < 0) {
		wifi_cmd_send("$NAK:cfg_overflow\n");
	} else {
		n += body;
		snprintf(out + n, sizeof(out) - (size_t)n,
			 ",IMU=1,DBG=1,SNS=%d,SMX=%d,FWV=%s\n", SENSOR_COUNT,
			 MAX_SENSOR_RANGE, FW_VERSION_FULL);
		wifi_cmd_send(out);
	}
	k_mutex_unlock(&cfg_get_mutex);
}

/* ─── SET command ─────────────────────────────────────────────────────────── */

static void cmd_set(const char *args)
{
	wifi_cmd_send(settings_apply(args) ? "$ACK\n" : "$NAK:invalid_settings\n");
}

/* ─── DRV command ─────────────────────────────────────────────────────────── */

static void cmd_drv(const char *args)
{
	char *end;
	errno = 0;
	long steer = strtol(args, &end, 10);
	if (errno || end == args || *end != ',' || steer < -1000 || steer > 1000) {
		wifi_cmd_send("$NAK:bad_drv\n");
		return;
	}
	const char *value = end + 1;
	errno = 0;
	float speed = strtof(value, &end);
	if (errno || end == value || *end || !isfinite(speed) || speed < 0 || speed > 5) {
		wifi_cmd_send("$NAK:bad_drv\n");
		return;
	}
	if (!control_set_manual((int)steer, speed))
		wifi_cmd_send("$NAK:busy\n");
}

/* ─── Raw bench actuator commands (UMB-10) ───────────────────────────────── */

/* $ESC:<us> / $SRV:<deg>: strict decimal inside the configured envelope
 * (ESC BSP..XSP, servo MNP..XNP), idle only, held 500 ms by control.c. */
static void cmd_raw(const char *arg, bool esc)
{
	struct car_settings c;
	int v;

	settings_get_copy(&c);
	bool valid = esc ? cmd_parse_uint_all(arg, c.min_bspeed, c.max_speed, &v)
			 : cmd_parse_uint_all(arg, c.min_point, c.max_point, &v);
	if (!valid) {
		wifi_cmd_send("$NAK:bad_value\n");
		return;
	}
	bool accepted = esc ? control_bench_esc(v) : control_bench_servo(v);
	wifi_cmd_send(accepted ? "$ACK\n" : "$NAK:busy\n");
}

/* $SRVCAL:<0..180>: servo calibration over the full mechanical range (the
 * saved MNP..XNP limits are what is being calibrated). Bench builds only. */
static void cmd_srvcal(const char *arg)
{
#ifdef CONFIG_APP_SERVO_CAL
	int v;

	if (!cmd_parse_uint_all(arg, 0, 180, &v)) {
		wifi_cmd_send("$NAK:bad_value\n");
		return;
	}
	wifi_cmd_send(control_bench_servo_cal(v) ? "$ACK\n" : "$NAK:busy\n");
#else
	ARG_UNUSED(arg);
	wifi_cmd_send("$NAK:disabled\n");
#endif
}

/* $BEEP:<freq 100..5000>,<ms 10..2000>: strict, out of range is refused. */
static void cmd_beep(const char *arg)
{
	const char *end;
	int freq;
	int ms;

	if (cmd_parse_uint(arg, &end, 100, 5000, &freq) && *end == ',' &&
	    cmd_parse_uint_all(end + 1, 10, 2000, &ms)) {
		buzzer_beep((unsigned int)freq, (unsigned int)ms);
		wifi_cmd_send("$ACK\n");
	} else {
		wifi_cmd_send("$NAK:bad_beep\n");
	}
}

/* ─── Debug console commands ──────────────────────────────────────────────── */

static void cmd_diag(void)
{
	wifi_cmd_printf(
		"$DIAG:SNS=%d,IMU=%d,UP=%lld,BAT=%.2f,BRAW=%.2f,BMIN=%.2f"
		",RUN=%d,DRV=%d,TAHO=%u,SPD=%.2f,ESC=%d,SNR=%u,I2C=%d,IM=%02X,TXD=%u\n",
		sensors_online_count(),
		imu_is_ok() ? 1 : 0,
		k_uptime_get(),
		(double)battery_get_voltage(),
		(double)battery_get_raw_voltage(),
		(double)battery_get_min_voltage(),
		control_is_running() ? 1 : 0,
		0, /* drv_enabled is static in control.c */
		taho_get_count(),
		(double)taho_peek_speed(),
		car_get_esc_us(),
		(unsigned int)sensors_restart_count(),
		sensors_i2c_scan_count(),
		sensors_i2c_scan_mask(),
		(unsigned int)wifi_cmd_tx_drops());
}

static void cmd_sns(void)
{
	int s[SENSOR_COUNT];
	sensors_get_distances(s);
	wifi_cmd_printf("$SNS:%d,%d,%d,%d,%d,%d,online=%d,restarts=%u\n",
			s[0], s[1], s[2], s[3], s[4], s[5],
			sensors_online_count(),
			(unsigned int)sensors_restart_count());
}

/* Read-only diagnostic: one coherent copy, no driver or transport under its lock. */
static void cmd_snsprof(void)
{
	struct sensors_snapshot s;
	sensors_get_snapshot(&s);
	long long at = (long long)k_uptime_get();
	wifi_cmd_printf("$SNSPROF:at=%lld,period=%d,n=%u,over=%u,last=%u,min=%u,"
		"max=%u,sum=%llu,wait=%lld,online=%d,recovery=%d,active=%d\n",
		at, CONFIG_APP_SENSOR_POLL_INTERVAL_MS, s.scans, s.overruns,
		s.last_scan_us, s.scans ? s.min_scan_us : 0, s.max_scan_us,
		(unsigned long long)s.total_scan_us, (long long)s.max_wait_ms,
		s.online, s.recovery, s.recovering);
	wifi_cmd_printf("$SNSHIST:at=%lld,bins=%u,%u,%u,%u,%u,%u,%u,%u\n", at,
		s.scan_hist[0], s.scan_hist[1], s.scan_hist[2], s.scan_hist[3],
		s.scan_hist[4], s.scan_hist[5], s.scan_hist[6], s.scan_hist[7]);
	for (int i = 0; i < SENSOR_COUNT; i++) {
		const struct sensor_sample_info *v = &s.sample[i];
		wifi_cmd_printf("$SNSSTAT:at=%lld,i=%d,mm=%d,seq=%u,age=%lld,"
			"available=%d,status=%u,attempt=%u,empty=%u,err=%u,invalid=%u,budget=%u\n",
			at, i, s.distances[i], v->sequence,
			v->available ? at - (long long)v->last_read_ms : -1LL,
			v->available, (unsigned)v->range_status, v->attempts,
			v->not_ready, v->errors, v->invalid_range, v->timing_budget_us);
	}
}

/* Read-only: the control thread owns imu_update() (filter/heading state). */
static void cmd_imu(void)
{
	wifi_cmd_printf("$IMU:ok=%d,yaw=%.2f,hdg=%.1f\n",
			imu_is_ok() ? 1 : 0,
			(double)imu_get_yaw_rate(),
			(double)imu_get_heading());
}

static void cmd_pid(void)
{
	struct car_settings c;
	settings_get_copy(&c);

	wifi_cmd_printf("$PID:KP=%.4f,KI=%.4f,KD=%.4f"
			",SPD=%.2f,TAHO=%u,TSPD=%.2f,ESC=%d\n",
			(double)c.pid_kp, (double)c.pid_ki,
			(double)c.pid_kd,
			(double)taho_peek_control_speed(), /* SPD: what the PID sees */
			taho_get_count(),
			(double)taho_peek_speed(),
			car_get_esc_us());
}

static void cmd_sys(void)
{
	struct car_settings c;
	settings_get_copy(&c);

	wifi_cmd_printf("$SYS:UP=%lld,BAT=%.2f"
			",MNP=%d,XNP=%d,NTP=%d"
			",LOOP=%d,SNS=%d,RST=%s,PFAULT=%d,WDTREF=%u\n",
			k_uptime_get(),
			(double)battery_get_voltage(),
			c.min_point, c.max_point, c.neutral_point,
			c.loop_ms,
		sensors_online_count(),
		failsafe_reset_cause_name(failsafe_reset_cause()),
		failsafe_prev_fault() ? 1 : 0,
		(unsigned int)failsafe_wdt_refusals());
}

/* $SAVE (flash erase stalls XIP) and $BBOX (paced dump) only while nothing
 * moves: no RUN/countdown/MONITOR/manual drive, no recovery, no $TEST. */
static bool system_idle(void)
{
	return control_is_idle() && !tests_is_active();
}

static void cmd_save(void)
{
	if (!system_idle()) {
		wifi_cmd_send("$NAK:busy\n");
		return;
	}
	settings_save();
	wifi_cmd_send("$ACK\n");
}

static void cmd_bbox(void)
{
	if (!system_idle()) {
		wifi_cmd_send("$NAK:busy\n");
		return;
	}
	blackbox_cmd_dump();
}

static void cmd_enc(void)
{
	int clk = 0;
	int dt = 0;
	int sw = 0;
	int rot = 0;
	int trans = 0;
	int invalid = 0;
	int same = 0;
	int synth = 0;
	int accum = 0;
	int states[4] = {0};
	bool ok = encoder_get_debug(&clk, &dt, &sw, &rot,
				     &trans, &invalid, &same, &synth, &accum, states);
	wifi_cmd_printf("$ENC:ok=%d,CLK=%d,DT=%d,SW=%d,ROT=%d,TR=%d,INV=%d,SAME=%d,SYN=%d,ACC=%d,S=%d/%d/%d/%d\n",
		ok ? 1 : 0, clk, dt, sw, rot, trans, invalid, same, synth, accum,
		states[0], states[1], states[2], states[3]);
}

static void cmd_dsp(void)
{
	wifi_cmd_printf("$DSP:present=%d,errors=%u\n",
		display_hal_is_present() ? 1 : 0,
		(unsigned int)display_hal_error_count());
}

static void cmd_help(void)
{
	wifi_cmd_send(
		"$HELP:Commands:\n"
		"$L: $PING $GET $SET:<k>=<v>,... $SAVE $LOAD $RST\n"
		"$L: $START $STOP $MONITOR $STATUS $BAT\n"
		"$L: $DRV:<steer>,<speed> $DRVEN $DRVOFF\n"
		"$L: $SRV:<angle> $ESC:<us> $SRVCAL:<0-180>\n"
		"$L: $BEEP or $BEEP:<freq>,<ms>\n"
		"$L: $TEST:<name> (lidar,servo,taho,esc,speed,autotune,pidtune,reactive,cal)\n"
		"$L: --- Debug ---\n"
		"$L: $DIAG $SNS $SNSPROF $IMU $PID $SYS $ENC $DSP $HELP\n"
		"$L: $BBOX (black box dump, idle only)\n"
		"$L: $LOG:ON $LOG:OFF (toggle debug log forwarding)\n"
		"$L: $DBG:<0|1|2> $DBG? (extended telemetry $D1/$D2)\n"
		"$L: $FI:TOF=<0-5>,off|on IMU=fail|ok TACH=freeze|ok HANG=control FAULT CLR $FI?\n"
	);
}

/* Try to initiate async start sequence. Sends NAK on failure, ACK on success. */
static void try_start_async(void)
{
	if (refuse_not_ready()) {
		return;
	}
	if (control_is_busy()) {
		wifi_cmd_send("$NAK:busy\n");
		return;
	}
	if (!control_request_start()) {
		wifi_cmd_send(control_is_running() ? "$NAK:already_running\n"
						   : "$NAK:already_starting\n");
		return;
	}
	if (!async_cmd_queue_start()) {
		control_cancel_start_request();
		wifi_cmd_send("$NAK:busy\n");
		return;
	}
	wifi_cmd_send("$ACK\n");
}

/* ─── Command dispatcher ─────────────────────────────────────────────────── */

/* Try recovery from WiFi or the menu: $NAK:not_ready / $NAK:busy on refusal. */
static void request_recovery(void)
{
	if (refuse_not_ready()) {
		return;
	}
	if (!control_request_recovery())
		wifi_cmd_send("$NAK:busy\n");
}

/* Raw commands refused until control_is_ready(). $START, $TEST: and recovery
 * are checked in try_start_async()/request_test()/request_recovery(), which
 * the OLED menu shares, so there is one readiness rule per action. */
static bool is_raw_motion_command(const char *line)
{
	static const char *const prefixes[] = {"$ESC:", "$SRV:", "$SRVCAL:", "$DRV:"};
	static const char *const words[] = {"$DRVEN", "$MONITOR"};

	for (size_t i = 0; i < ARRAY_SIZE(prefixes); i++)
		if (strncmp(line, prefixes[i], strlen(prefixes[i])) == 0)
			return true;
	for (size_t i = 0; i < ARRAY_SIZE(words); i++)
		if (strcmp(line, words[i]) == 0)
			return true;
	return false;
}

static void dispatch_command(const char *line)
{
	if (is_raw_motion_command(line) && !control_is_ready()) {
		wifi_cmd_send("$NAK:not_ready\n");
	} else if (strcmp(line, "$PING") == 0) {
		wifi_cmd_send("$PONG\n");
	} else if (strcmp(line, "$GET") == 0) {
		cmd_get();
	} else if (strncmp(line, "$SET:", 5) == 0) {
		cmd_set(line + 5);
	} else if (strcmp(line, "$SAVE") == 0) {
		cmd_save();
	} else if (strcmp(line, "$LOAD") == 0) {
		if (settings_load()) {
			wifi_cmd_send("$ACK\n");
		} else {
			wifi_cmd_send("$NAK:no_saved_config\n");
		}
	} else if (strcmp(line, "$RST") == 0) {
		settings_reset();
		wifi_cmd_send("$ACK\n");
	} else if (strcmp(line, "$START") == 0) {
		try_start_async();
	} else if (strcmp(line, "$STOP") == 0) {
		control_cmd_stop("wifi");
	} else if (strcmp(line, "$MONITOR") == 0) {
		control_cmd_monitor();
	} else if (strcmp(line, "$RECOVER") == 0) {
		request_recovery();
	} else if (strcmp(line, "$I2C") == 0) {
		uint8_t mask;
		int rc = sensors_i2c_scan(&mask);
		wifi_cmd_printf("$I2C:VL53=%d,MASK=%02X,ADDRS=30-35,DEF29=%d,STUCK=%d\n",
			POPCOUNT(mask & 0x3f),
			mask,
			(mask & BIT(6)) ? 1 : 0,
			rc != 0 ? 1 : 0);
	} else if (strcmp(line, "$STATUS") == 0) {
		wifi_cmd_printf("$STS:%s\n",
			control_is_running() ? "RUN" :
			control_is_countdown() ? "STARTING" :
			control_is_monitor() ? "MONITOR" : "STOP");
	} else if (strcmp(line, "$BAT") == 0) {
		wifi_cmd_printf("$BAT:%.2f\n", (double)battery_get_voltage());
	} else if (strcmp(line, "$BEEP") == 0) {
		buzzer_play(BUZZER_BOOT_READY);
		wifi_cmd_send("$ACK\n");
	} else if (strncmp(line, "$BEEP:", 6) == 0) {
		cmd_beep(line + 6);
	} else if (strcmp(line, "$PWR") == 0) {
		wifi_cmd_printf("$PWR:BAT=%.2f,RAW=%.2f,MIN=%.2f,ESC=%d\n",
			(double)battery_get_voltage(),
			(double)battery_get_raw_voltage(),
			(double)battery_get_min_voltage(),
			car_get_esc_us());
	} else if (strncmp(line, "$TEST:", 6) == 0) {
		(void)request_test(line + 6);
	} else if (strncmp(line, "$DRV:", 5) == 0) {
		cmd_drv(line + 5);
	} else if (strncmp(line, "$SRVCAL:", 8) == 0) {
		cmd_srvcal(line + 8);
	} else if (strncmp(line, "$SRV:", 5) == 0) {
		cmd_raw(line + 5, false);
	} else if (strncmp(line, "$ESC:", 5) == 0) {
		cmd_raw(line + 5, true);
	} else if (strcmp(line, "$DRVEN") == 0) {
		wifi_cmd_send(control_set_drv_enabled(true) ? "$ACK\n" : "$NAK:busy\n");
	} else if (strcmp(line, "$DRVOFF") == 0) {
		control_set_drv_enabled(false);
		wifi_cmd_send("$ACK\n");
	/* ── Debug console ─────────────────────────────────────── */
	} else if (strcmp(line, "$DIAG") == 0) {
		cmd_diag();
	} else if (strcmp(line, "$SNSPROF") == 0) {
		cmd_snsprof();
	} else if (strcmp(line, "$SNS") == 0) {
		cmd_sns();
	} else if (strcmp(line, "$IMU") == 0) {
		cmd_imu();
	} else if (strcmp(line, "$PID") == 0) {
		cmd_pid();
	} else if (strcmp(line, "$SYS") == 0) {
		cmd_sys();
	} else if (strcmp(line, "$BBOX") == 0) {
		cmd_bbox();
	} else if (strcmp(line, "$ENC") == 0) {
		cmd_enc();
	} else if (strcmp(line, "$DSP") == 0) {
		cmd_dsp();
	} else if (strcmp(line, "$HELP") == 0) {
		cmd_help();
	} else if (strcmp(line, "$DBG?") == 0 || strncmp(line, "$DBG:", 5) == 0) {
		dbg_cmd(line + 4);
	} else if (strcmp(line, "$FI?") == 0 || strncmp(line, "$FI:", 4) == 0) {
		fault_inject_cmd(line + 3); /* bench only: $NAK:disabled in race */
	} else if (strcmp(line, "$LOG:ON") == 0) {
		log_on = true;
		wifi_cmd_send("$ACK\n");
	} else if (strcmp(line, "$LOG:OFF") == 0) {
		log_on = false;
		wifi_cmd_send("$ACK\n");
	}
	/* Unknown commands silently ignored */
}

/* ─── Thread entry point ──────────────────────────────────────────────────── */

static void wifi_cmd_thread(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	LOG_INF("WiFi command thread started");

	/* Send CSV header */
	wifi_cmd_printf("#ms,s0,s1,s2,s3,s4,s5,steer,speed,target,yaw,heading\n");
	/* Query ESP status */
	wifi_cmd_send("#WIFISTATUS\n");

	/* Poll on both UART semaphore and OLED menu command queue */
	struct k_poll_event poll_events[2] = {
		K_POLL_EVENT_INITIALIZER(K_POLL_TYPE_SEM_AVAILABLE,
					 K_POLL_MODE_NOTIFY_ONLY, &rx_data_sem),
		K_POLL_EVENT_INITIALIZER(K_POLL_TYPE_MSGQ_DATA_AVAILABLE,
					 K_POLL_MODE_NOTIFY_ONLY, &menu_cmd_q),
	};

	while (1) {
		int poll_ret = k_poll(poll_events, 2, K_SECONDS(10));
		if (poll_ret == -EAGAIN) {
			wifi_cmd_send("#WIFISTATUS\n");
			continue;
		}

		/* Reset poll event states */
		poll_events[0].state = K_POLL_STATE_NOT_READY;
		poll_events[1].state = K_POLL_STATE_NOT_READY;

		/* Handle UART bytes if any arrived */
		if (k_sem_take(&rx_data_sem, K_NO_WAIT) == 0) {
			rx_drain();
		}

		/* Handle OLED menu commands */
		uint8_t mcmd;
		while (k_msgq_get(&menu_cmd_q, &mcmd, K_NO_WAIT) == 0) {
			switch (mcmd) {
			case MCMD_START:
				try_start_async();
				break;
			case MCMD_STOP:  control_cmd_stop("menu");  break;
			case MCMD_SAVE:  cmd_save(); break;
			case MCMD_LOAD:
				settings_load();
				wifi_cmd_send("$ACK\n");
				break;
			case MCMD_RESET:
				settings_reset();
				wifi_cmd_send("$ACK\n");
				break;
			case MCMD_SNS_RECOVER:
				request_recovery();
				break;
			default:
				if (mcmd >= MCMD_TEST_BASE && mcmd < MCMD_TEST_BASE + 8) {
					static const char *test_names[] = {
						"lidar", "servo", "taho", "esc",
						"speed", "autotune", "reactive", "cal",
					};
					if (!request_test(test_names[mcmd - MCMD_TEST_BASE]) &&
					    !tests_is_active()) {
						/* Nothing runs: leave SCR_TEST_RUNNING. */
						display_notify_test_state(false);
					}
				}
				break;
			}
		}
	}
}

/* ─── Init ────────────────────────────────────────────────────────────────── */

void wifi_cmd_init(void)
{
	uart_dev = DEVICE_DT_GET(DT_NODELABEL(uart1));
	if (!device_is_ready(uart_dev)) {
		LOG_ERR("UART1 not ready");
		return;
	}

	uart_irq_callback_set(uart_dev, uart_isr);
	uart_irq_rx_enable(uart_dev);

	k_thread_create(&wifi_thread_data, wifi_stack,
			K_THREAD_STACK_SIZEOF(wifi_stack),
			wifi_cmd_thread, NULL, NULL, NULL,
			CONFIG_APP_WIFI_CMD_PRIORITY, 0, K_NO_WAIT);
	k_thread_name_set(&wifi_thread_data, "wifi_cmd");

	k_thread_create(&wifi_async_thread_data, wifi_async_stack,
			K_THREAD_STACK_SIZEOF(wifi_async_stack),
			wifi_async_thread, NULL, NULL, NULL,
			CONFIG_APP_WIFI_ASYNC_PRIORITY, 0, K_NO_WAIT);
	k_thread_name_set(&wifi_async_thread_data, "wifi_async");

#if IS_ENABLED(CONFIG_APP_DEBUG_UART_CMD)
	debug_uart_dev = DEVICE_DT_GET(DT_NODELABEL(uart0));
	if (!device_is_ready(debug_uart_dev)) {
		LOG_WRN("UART0 debug command RX not ready");
		debug_uart_dev = NULL;
	} else {
		k_thread_create(&debug_uart_thread_data, debug_uart_stack,
				K_THREAD_STACK_SIZEOF(debug_uart_stack),
				debug_uart_thread, NULL, NULL, NULL,
				CONFIG_APP_DEBUG_UART_PRIORITY, 0, K_NO_WAIT);
		k_thread_name_set(&debug_uart_thread_data, "debug_uart_cmd");
	}
#endif

	LOG_INF("WiFi CMD init (UART1 GP4/GP5%s)",
		IS_ENABLED(CONFIG_APP_DEBUG_UART_CMD) ? " + UART0 debug" : "");
}
