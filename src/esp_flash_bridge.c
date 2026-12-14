/*
 * esp_flash_bridge.c — bench-only transparent UART0 <-> UART1 bridge so
 * esptool on the PC can flash the ESP8266 through the RP2350.
 *
 *   PC -- Debug Probe -- UART0 (GP16/GP17) -- RP2350 -- UART1 (GP4/GP5) -- ESP8266 UART0
 *   GP20 -> ESP RST, GP21 -> ESP D3 (GPIO0): esp_enter_bootloader()
 *
 * Session (all in the UART0 debug command thread, "debug_uart_cmd"):
 *   1. control_try_flash_lock(): car idle, then every motion entry point is
 *      refused until the session ends. The control thread keeps ticking and
 *      feeding the 500 ms watchdog (it is never touched here).
 *   2. esp_enter_bootloader() (~250 ms), the ESP now waits in its ROM loader.
 *   3. wifi_cmd_uart1_suspend(): wifi_cmd stops writing UART1 / UART0 mirror
 *      and its UART1 ISR is detached.
 *   4. Mute UART0: Zephyr UART log backend deactivated (after a short flush)
 *      and the printk hook replaced by a sink. Nothing else writes UART0
 *      (the mirror is off while suspended; the debug thread is us).
 *   5. "$ESPFLASH:READY\n" via poll_out, then both UARTs get an RX interrupt
 *      feeding one SPSC ring per direction (src/bridge_ring.c).
 *   6. The same thread pumps the rings into the opposite UART's TX FIFO
 *      (uart_fifo_fill), does the traffic bookkeeping and esp_session_check().
 *   7. Exit: IRQs off, esp_reset(), wifi_cmd resumed, logs/printk restored,
 *      control unlocked, "$ESPFLASH:DONE,..." on UART0.
 *
 * Context / ownership
 *   - uart0_isr()/uart1_isr(): ISR context, RX only; each is the sole producer
 *     of one ring and only signals bridge_wake (k_sem_give). They never touch
 *     the other UART: pl011_irq_tx_enable() runs the callback synchronously in
 *     a loop under a spinlock, so kicking TX from the other UART's ISR would
 *     nest ISRs with interrupts locked for ~1-3 ms. TX interrupts stay off.
 *   - The bridge (debug_uart_cmd) thread is the sole consumer of both rings and
 *     the only writer of both TX FIFOs (uart_fifo_fill; 1 ms retry when a
 *     32-byte FIFO is full, 2.8 ms of line time). It is preemptible by the
 *     control thread; the rings absorb that.
 *   - Rings are 2048 bytes each (~178 ms of line time at 115200 8N1). Both
 *     links run at the same baud, so a ring only absorbs scheduling jitter; a
 *     full ring drops the byte and counts it (reported in DONE as drop=N).
 *   - ISR-visible state: ring head/tail, byte counters, bridge_wake.
 * A reboot of the RP during a session leaves the ESP in its bootloader: send
 * $ESPRST (or power-cycle) afterwards.
 */

#include "esp_flash_bridge.h"
#include "esp_ctl.h"
#include "esp_ctl_logic.h"
#include "bridge_ring.h"
#include "control.h"
#include "wifi_cmd.h"

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/printk-hooks.h>
#include <stdio.h>
#include <string.h>

#if defined(CONFIG_LOG) && defined(CONFIG_LOG_BACKEND_UART)
#include <zephyr/logging/log_backend.h>
#include <zephyr/logging/log_ctrl.h>
#define BRIDGE_MUTE_LOG 1
#endif

LOG_MODULE_REGISTER(esp_bridge, LOG_LEVEL_INF);

#define BRIDGE_RING_SIZE 2048 /* power of two */
#define BRIDGE_POLL_MS 50
#define BRIDGE_PUMP_MS 1 /* retry period while a TX FIFO is full */
#define BRIDGE_LOG_FLUSH_MS 100
#define BRIDGE_FLUSH_MAX_MS 200 /* bounded final ring flush */
#define BRIDGE_HOST_QUIET_MS 200 /* UART0 silence before motion unlock */
#define BRIDGE_ESP_QUIET_MS 350 /* UART1 silence after esp_reset() */
#define BRIDGE_DRAIN_MAX_MS 1000 /* bound for every end-of-session drain */

static uint8_t h2e_store[BRIDGE_RING_SIZE];
static uint8_t e2h_store[BRIDGE_RING_SIZE];
static struct bridge_ring ring_h2e; /* host (UART0) -> ESP (UART1) */
static struct bridge_ring ring_e2h; /* ESP (UART1) -> host (UART0) */
static volatile uint32_t bytes_h2e;
static volatile uint32_t bytes_e2h;
static K_SEM_DEFINE(bridge_wake, 0, 1);

static const struct device *const host_dev = DEVICE_DT_GET(DT_NODELABEL(uart0));
static const struct device *const esp_dev = DEVICE_DT_GET(DT_NODELABEL(uart1));

/* ISR: move one UART's RX FIFO into its ring. Returns bytes moved. */
static uint32_t pump_rx(const struct device *dev, struct bridge_ring *r)
{
	uint8_t tmp[16];
	uint32_t total = 0;

	while (uart_irq_rx_ready(dev)) {
		int n = uart_fifo_read(dev, tmp, sizeof(tmp));

		if (n <= 0) {
			break;
		}
		for (int i = 0; i < n; i++) {
			(void)bridge_ring_put(r, tmp[i]);
		}
		total += (uint32_t)n;
	}
	return total;
}

/* Thread: move as much of ring as the UART TX FIFO accepts right now. The TX
 * interrupt is never enabled: pl011_irq_tx_enable() runs the callback
 * synchronously (looping, under a spinlock) and calling it from the other
 * UART's ISR would nest ISRs with interrupts locked for milliseconds. */
static void pump_tx(const struct device *dev, struct bridge_ring *r)
{
	uint16_t len;
	const uint8_t *p = bridge_ring_peek(r, &len);

	while (len > 0) {
		int sent = uart_fifo_fill(dev, p, len);

		if (sent <= 0) {
			return; /* FIFO full: retry next loop */
		}
		bridge_ring_pop(r, (uint16_t)sent);
		p = bridge_ring_peek(r, &len);
	}
}

/* RX-only ISRs (UART0 RX / UART1 RX): they never touch the other UART. */
static void uart0_isr(const struct device *dev, void *user_data)
{
	ARG_UNUSED(user_data);
	if (!uart_irq_update(dev)) {
		return;
	}
	uint32_t n = pump_rx(dev, &ring_h2e);

	if (n > 0) {
		bytes_h2e += n;
		k_sem_give(&bridge_wake);
	}
}

static void uart1_isr(const struct device *dev, void *user_data)
{
	ARG_UNUSED(user_data);
	if (!uart_irq_update(dev)) {
		return;
	}
	uint32_t n = pump_rx(dev, &ring_e2h);

	if (n > 0) {
		bytes_e2h += n;
		k_sem_give(&bridge_wake);
	}
}

/* ─── UART0 muting ───────────────────────────────────────────────────────── */

static int null_out(int c)
{
	return c;
}

static printk_hook_fn_t saved_printk_hook;
static bool printk_muted; /* a NULL saved hook is a valid state to restore */

#ifdef BRIDGE_MUTE_LOG
#define BRIDGE_MAX_LOG_BACKENDS 4
static struct {
	const struct log_backend *backend;
	uint32_t level; /* level it ran at before it was disabled */
} muted_backends[BRIDGE_MAX_LOG_BACKENDS];
static int muted_count;

static bool is_uart_backend(const struct log_backend *b)
{
	return strncmp(b->name, "log_backend_uart", 16) == 0 && log_backend_is_active(b);
}

static int count_uart_backends(void)
{
	int n = 0;

	for (int i = 0; i < log_backend_count_get(); i++) {
		if (is_uart_backend(log_backend_get(i))) {
			n++;
		}
	}
	return n;
}
#endif

/* Checked before anything is changed, so a refusal leaves the car untouched.
 * Also verifies afterwards-restorable state: 1..BRIDGE_MAX_LOG_BACKENDS backends. */
static bool console_mute_supported(void)
{
#ifdef BRIDGE_MUTE_LOG
	/* CONFIG_LOG_BACKEND_UART is on, so zero active UART backends means the
	 * name lookup failed: the log would not be muted, refuse. */
	int n = count_uart_backends();

	return n >= 1 && n <= BRIDGE_MAX_LOG_BACKENDS;
#else
	return true;
#endif
}

static void console_mute(void)
{
#ifdef BRIDGE_MUTE_LOG
	/* Let the deferred log thread drain what is already queued. */
	k_msleep(BRIDGE_LOG_FLUSH_MS);
	muted_count = 0;
	for (int i = 0; i < log_backend_count_get(); i++) {
		const struct log_backend *b = log_backend_get(i);

		if (!is_uart_backend(b)) {
			continue;
		}
		/* console_mute_supported() guaranteed room; never drop one silently. */
		__ASSERT(muted_count < BRIDGE_MAX_LOG_BACKENDS, "too many UART log backends");
		if (muted_count >= BRIDGE_MAX_LOG_BACKENDS) {
			break;
		}
		muted_backends[muted_count].backend = b;
		muted_backends[muted_count].level = b->cb->level;
		muted_count++;
		log_backend_disable(b);
	}
#endif
#ifdef CONFIG_PRINTK
	saved_printk_hook = __printk_get_hook();
	printk_muted = true;
	__printk_hook_install(null_out);
#endif
}

static void console_unmute(void)
{
#ifdef CONFIG_PRINTK
	if (printk_muted) {
		__printk_hook_install(saved_printk_hook);
		saved_printk_hook = NULL;
		printk_muted = false;
	}
#endif
#ifdef BRIDGE_MUTE_LOG
	for (int i = 0; i < muted_count; i++) {
		log_backend_enable(muted_backends[i].backend, muted_backends[i].backend->cb->ctx,
				   muted_backends[i].level);
	}
	muted_count = 0;
#endif
}

/* ─── Session ────────────────────────────────────────────────────────────── */

static void drain_rx_fifo(const struct device *dev)
{
	unsigned char c;

	while (uart_poll_in(dev, &c) == 0) {
	}
}

/* Discard everything a UART receives until it has been silent for quiet_ms,
 * but give up after max_ms (a babbling line must not hang the session end). */
static void drain_until_quiet(const struct device *dev, uint32_t quiet_ms, uint32_t max_ms)
{
	uint32_t start = k_uptime_get_32();
	uint32_t last = start;
	uint32_t now = start;
	unsigned char c;

	while ((now - start) < max_ms && (now - last) < quiet_ms) {
		while (uart_poll_in(dev, &c) == 0) {
			last = k_uptime_get_32();
		}
		k_msleep(1);
		now = k_uptime_get_32();
	}
}

static void bridge_start_irq(void)
{
	bridge_ring_init(&ring_h2e, h2e_store, sizeof(h2e_store));
	bridge_ring_init(&ring_e2h, e2h_store, sizeof(e2h_store));
	bytes_h2e = bytes_e2h = 0;
	k_sem_reset(&bridge_wake);
	drain_rx_fifo(host_dev); /* stray CR/LF after the command, ESP ROM banner */
	drain_rx_fifo(esp_dev);

	uart_irq_callback_user_data_set(host_dev, uart0_isr, NULL);
	uart_irq_callback_user_data_set(esp_dev, uart1_isr, NULL);
	uart_irq_rx_enable(esp_dev);
	uart_irq_rx_enable(host_dev);
}

static void bridge_stop_irq(void)
{
	uart_irq_rx_disable(host_dev);
	uart_irq_rx_disable(esp_dev);
	uart_irq_callback_user_data_set(host_dev, NULL, NULL);
	uart_irq_callback_user_data_set(esp_dev, NULL, NULL);
}

static void run_session(enum esp_session_verdict *why, uint32_t *h2e, uint32_t *e2h, uint32_t *drp)
{
	struct esp_session s;
	uint32_t seen_h2e = 0;
	uint32_t seen_e2h = 0;
	enum esp_session_verdict v;

	esp_session_start(&s, k_uptime_get_32());
	do {
		pump_tx(esp_dev, &ring_h2e);
		pump_tx(host_dev, &ring_e2h);
		if (bridge_ring_empty(&ring_h2e) && bridge_ring_empty(&ring_e2h)) {
			(void)k_sem_take(&bridge_wake, K_MSEC(BRIDGE_POLL_MS));
		} else {
			k_msleep(BRIDGE_PUMP_MS); /* a TX FIFO is full */
		}
		uint32_t now = k_uptime_get_32();
		uint32_t a = bytes_h2e;
		uint32_t b = bytes_e2h;

		if (a != seen_h2e || b != seen_e2h) {
			seen_h2e = a;
			seen_e2h = b;
			esp_session_note_traffic(&s, now);
		}
		v = esp_session_check(&s, now);
	} while (v == ESP_SESSION_CONTINUE);

	/* Deliver what is still queued (the ESP's last reply), bounded. */
	uint32_t flush_end = k_uptime_get_32() + BRIDGE_FLUSH_MAX_MS;

	while ((!bridge_ring_empty(&ring_h2e) || !bridge_ring_empty(&ring_e2h)) &&
	       (int32_t)(flush_end - k_uptime_get_32()) > 0) {
		pump_tx(esp_dev, &ring_h2e);
		pump_tx(host_dev, &ring_e2h);
		k_msleep(BRIDGE_PUMP_MS);
	}

	*why = v;
	*h2e = bytes_h2e;
	*e2h = bytes_e2h;
	*drp = ring_h2e.drops + ring_e2h.drops;
}

static void cmd_espflash(void)
{
	if (!device_is_ready(host_dev) || !device_is_ready(esp_dev)) {
		wifi_cmd_console_send("$ESPFLASH:NAK:uart\n");
		return;
	}
	if (!console_mute_supported()) {
		wifi_cmd_console_send("$ESPFLASH:NAK:mute\n");
		return;
	}
	if (!control_try_flash_lock()) {
		wifi_cmd_console_send("$ESPFLASH:NAK:busy\n");
		return;
	}
	if (esp_enter_bootloader() != 0) {
		control_flash_unlock();
		wifi_cmd_console_send("$ESPFLASH:NAK:gpio\n");
		return;
	}

	wifi_cmd_uart1_suspend();
	console_mute();
	wifi_cmd_console_send("$ESPFLASH:READY\n");

	bridge_start_irq();
	enum esp_session_verdict why;
	uint32_t h2e, e2h, drp;

	run_session(&why, &h2e, &e2h, &drp);
	bridge_stop_irq();
	/* Host bytes still in flight (esptool's tail, CR/LF) must not reach the
	 * command parser once motion commands are accepted again. */
	drain_until_quiet(host_dev, BRIDGE_HOST_QUIET_MS, BRIDGE_DRAIN_MAX_MS);

	int rc = esp_reset(); /* boot the freshly flashed firmware */
	/* The ROM boot banner (74880 baud) arrives as garbage: swallow it until
	 * the line has been quiet, bounded, before the parser sees UART1 again. */
	drain_until_quiet(esp_dev, BRIDGE_ESP_QUIET_MS, BRIDGE_DRAIN_MAX_MS * 2);
	wifi_cmd_uart1_resume();

	char msg[96];

	snprintf(msg, sizeof(msg), "$ESPFLASH:DONE,reason=%s,h2e=%u,e2h=%u,drop=%u,rst=%d\n",
		 esp_session_reason(why), (unsigned int)h2e, (unsigned int)e2h,
		 (unsigned int)drp, rc);
	wifi_cmd_console_send(msg);
	console_unmute();
	control_flash_unlock();
}

static void cmd_esprst(void)
{
	/* Resetting the ESP drops WiFi (telemetry, $STOP): idle car only. */
	if (!control_is_ready() || !control_is_idle() || control_is_busy()) {
		wifi_cmd_console_send("$ESPRST:NAK:busy\n");
		return;
	}
	wifi_cmd_console_send(esp_reset() == 0 ? "$ESPRST:OK\n" : "$ESPRST:NAK:gpio\n");
}

bool esp_flash_bridge_cmd(const char *line)
{
	switch (esp_cmd_parse(line)) {
	case ESP_CMD_FLASH:
		cmd_espflash();
		return true;
	case ESP_CMD_RST:
		cmd_esprst();
		return true;
	default:
		return false;
	}
}
