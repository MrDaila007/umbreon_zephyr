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
 *   5. "$ESPFLASH:READY\n" via poll_out, then both UARTs switch to
 *      interrupt-driven mode with one SPSC ring per direction.
 *   6. Poll every 50 ms: traffic bookkeeping and esp_session_check().
 *   7. Exit: IRQs off, esp_reset(), wifi_cmd resumed, logs/printk restored,
 *      control unlocked, "$ESPFLASH:DONE,..." on UART0.
 *
 * Context / ownership
 *   - uart0_isr()/uart1_isr(): ISR context, same IRQ priority class, never
 *     block. Each ring has exactly one producer ISR and one consumer ISR
 *     (host->esp: UART0 RX ISR -> UART1 TX ISR; esp->host: UART1 RX ISR ->
 *     UART0 TX ISR); indices are volatile, data is published before head.
 *   - Rings are 2048 bytes each (~178 ms of line time at 115200 8N1). Both
 *     links run at the same baud, so the rings only absorb ISR jitter; a full
 *     ring drops the byte and counts it (reported in DONE as drop=N).
 *   - A lost wake-up (consumer ISR disabling TX while the producer ISR just
 *     queued a byte) is closed by re-checking the ring after tx_disable.
 *   - The thread only reads the byte counters and the session timers.
 * A reboot of the RP during a session leaves the ESP in its bootloader: send
 * $ESPRST (or power-cycle) afterwards.
 */

#include "esp_flash_bridge.h"
#include "esp_ctl.h"
#include "esp_ctl_logic.h"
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
#define BRIDGE_LOG_FLUSH_MS 100

struct br_ring {
	uint8_t buf[BRIDGE_RING_SIZE];
	volatile uint16_t head; /* producer ISR */
	volatile uint16_t tail; /* consumer ISR */
};

static struct br_ring ring_h2e; /* host (UART0) -> ESP (UART1) */
static struct br_ring ring_e2h; /* ESP (UART1) -> host (UART0) */
static volatile uint32_t bytes_h2e;
static volatile uint32_t bytes_e2h;
static volatile uint32_t drops;

static const struct device *const host_dev = DEVICE_DT_GET(DT_NODELABEL(uart0));
static const struct device *const esp_dev = DEVICE_DT_GET(DT_NODELABEL(uart1));

static bool ring_put(struct br_ring *r, uint8_t c)
{
	uint16_t next = (r->head + 1) & (BRIDGE_RING_SIZE - 1);

	if (next == r->tail) {
		drops++;
		return false;
	}
	r->buf[r->head] = c;
	compiler_barrier(); /* publish data before head */
	r->head = next;
	return true;
}

static bool ring_empty(const struct br_ring *r)
{
	return r->head == r->tail;
}

/* Move one UART's RX FIFO into ring. Returns bytes moved. */
static uint32_t pump_rx(const struct device *dev, struct br_ring *r)
{
	uint8_t tmp[16];
	uint32_t total = 0;

	while (uart_irq_rx_ready(dev)) {
		int n = uart_fifo_read(dev, tmp, sizeof(tmp));

		if (n <= 0) {
			break;
		}
		for (int i = 0; i < n; i++) {
			(void)ring_put(r, tmp[i]);
		}
		total += (uint32_t)n;
	}
	return total;
}

/* Feed ring into one UART's TX FIFO; disable the TX IRQ once drained. */
static void pump_tx(const struct device *dev, struct br_ring *r)
{
	uint16_t t = r->tail;
	uint16_t h = r->head;

	if (t != h) {
		uint16_t len = (h > t) ? (h - t) : (BRIDGE_RING_SIZE - t);
		int sent = uart_fifo_fill(dev, &r->buf[t], len);

		if (sent > 0) {
			r->tail = (t + sent) & (BRIDGE_RING_SIZE - 1);
		}
		return;
	}
	uart_irq_tx_disable(dev);
	if (!ring_empty(r)) { /* producer ISR slipped a byte in meanwhile */
		uart_irq_tx_enable(dev);
	}
}

static void uart0_isr(const struct device *dev, void *user_data)
{
	ARG_UNUSED(user_data);
	if (!uart_irq_update(dev)) {
		return;
	}
	uint32_t n = pump_rx(dev, &ring_h2e);

	if (n > 0) {
		bytes_h2e += n;
		uart_irq_tx_enable(esp_dev);
	}
	if (uart_irq_tx_ready(dev)) {
		pump_tx(dev, &ring_e2h);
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
		uart_irq_tx_enable(host_dev);
	}
	if (uart_irq_tx_ready(dev)) {
		pump_tx(dev, &ring_h2e);
	}
}

/* ─── UART0 muting ───────────────────────────────────────────────────────── */

static int null_out(int c)
{
	return c;
}

static printk_hook_fn_t saved_printk_hook;

#ifdef BRIDGE_MUTE_LOG
#define BRIDGE_MAX_LOG_BACKENDS 2
static const struct log_backend *muted_backends[BRIDGE_MAX_LOG_BACKENDS];
static int muted_count;
#endif

static void console_mute(void)
{
#ifdef BRIDGE_MUTE_LOG
	/* Let the deferred log thread drain what is already queued. */
	k_msleep(BRIDGE_LOG_FLUSH_MS);
	muted_count = 0;
	for (int i = 0; i < log_backend_count_get(); i++) {
		const struct log_backend *b = log_backend_get(i);

		if (strncmp(b->name, "log_backend_uart", 16) == 0 && log_backend_is_active(b) &&
		    muted_count < BRIDGE_MAX_LOG_BACKENDS) {
			log_backend_disable(b);
			muted_backends[muted_count++] = b;
		}
	}
#endif
#ifdef CONFIG_PRINTK
	saved_printk_hook = __printk_get_hook();
	__printk_hook_install(null_out);
#endif
}

static void console_unmute(void)
{
#ifdef CONFIG_PRINTK
	if (saved_printk_hook != NULL) {
		__printk_hook_install(saved_printk_hook);
		saved_printk_hook = NULL;
	}
#endif
#ifdef BRIDGE_MUTE_LOG
	for (int i = 0; i < muted_count; i++) {
		log_backend_enable(muted_backends[i], muted_backends[i]->cb->ctx,
				   CONFIG_LOG_MAX_LEVEL);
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

static void bridge_start_irq(void)
{
	ring_h2e.head = ring_h2e.tail = 0;
	ring_e2h.head = ring_e2h.tail = 0;
	bytes_h2e = bytes_e2h = drops = 0;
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
	uart_irq_tx_disable(host_dev);
	uart_irq_rx_disable(esp_dev);
	uart_irq_tx_disable(esp_dev);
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
		k_msleep(BRIDGE_POLL_MS);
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

	*why = v;
	*h2e = bytes_h2e;
	*e2h = bytes_e2h;
	*drp = drops;
}

static void cmd_espflash(void)
{
	if (!device_is_ready(host_dev) || !device_is_ready(esp_dev)) {
		wifi_cmd_console_send("$ESPFLASH:NAK:uart\n");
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

	int rc = esp_reset(); /* boot the freshly flashed firmware */
	k_msleep(50);
	drain_rx_fifo(esp_dev); /* ROM boot banner is at 74880 baud: garbage */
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
