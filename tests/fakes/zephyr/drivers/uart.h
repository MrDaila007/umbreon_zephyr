#pragma once
/* Host UART boundary for wifi_cmd.c: scripted RX bytes, TX drained by the ISR
 * into a capture buffer. Kernel poll pieces only wifi_cmd.c uses live here. */
#include <fake_zephyr.h>
struct fake_uart {
	const uint8_t *rx;
	size_t rx_pos, rx_len;
	bool tx_irq;
	char tx[16384];
	size_t tx_len;
};
extern struct fake_uart fake_uart;
static inline int uart_irq_update(const struct device *d)
{
	ARG_UNUSED(d);
	return 1;
}
static inline int uart_irq_rx_ready(const struct device *d)
{
	ARG_UNUSED(d);
	return fake_uart.rx_pos < fake_uart.rx_len;
}
static inline int uart_fifo_read(const struct device *d, uint8_t *c, int n)
{
	ARG_UNUSED(d);
	if (n < 1 || fake_uart.rx_pos >= fake_uart.rx_len)
		return 0;
	*c = fake_uart.rx[fake_uart.rx_pos++];
	return 1;
}
static inline int uart_irq_tx_ready(const struct device *d)
{
	ARG_UNUSED(d);
	return fake_uart.tx_irq;
}
static inline int uart_fifo_fill(const struct device *d, const uint8_t *b, int n)
{
	ARG_UNUSED(d);
	if (fake_uart.tx_len + (size_t)n >= sizeof(fake_uart.tx))
		fake_uart.tx_len = 0;
	memcpy(fake_uart.tx + fake_uart.tx_len, b, (size_t)n);
	fake_uart.tx_len += (size_t)n;
	fake_uart.tx[fake_uart.tx_len] = '\0';
	return n;
}
static inline void uart_irq_tx_enable(const struct device *d)
{
	ARG_UNUSED(d);
	fake_uart.tx_irq = true;
}
static inline void uart_irq_tx_disable(const struct device *d)
{
	ARG_UNUSED(d);
	fake_uart.tx_irq = false;
}
static inline void uart_irq_rx_enable(const struct device *d)
{
	ARG_UNUSED(d);
}
static inline void uart_poll_out(const struct device *d, unsigned char c)
{
	ARG_UNUSED(d);
	ARG_UNUSED(c);
}
static inline int uart_poll_in(const struct device *d, unsigned char *c)
{
	ARG_UNUSED(d);
	ARG_UNUSED(c);
	return -1;
}
static inline int uart_irq_callback_set(const struct device *d,
					void (*cb)(const struct device *, void *))
{
	ARG_UNUSED(d);
	ARG_UNUSED(cb);
	return 0;
}
#ifndef compiler_barrier
#define compiler_barrier() __asm__ __volatile__("" ::: "memory")
#endif
#define K_SECONDS(s) ((s) * 1000)
#define K_POLL_TYPE_SEM_AVAILABLE 1
#define K_POLL_TYPE_MSGQ_DATA_AVAILABLE 2
#define K_POLL_MODE_NOTIFY_ONLY 0
#define K_POLL_STATE_NOT_READY 0
struct k_poll_event {
	int type, mode, state;
	void *obj;
};
#define K_POLL_EVENT_INITIALIZER(t, m, o) {(t), (m), 0, (void *)(o)}
int k_poll(struct k_poll_event *e, int n, int64_t t);
