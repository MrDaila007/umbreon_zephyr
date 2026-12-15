#pragma once
/* OS/device boundaries only. Firmware logic is compiled from src/. */
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>
#include <pthread.h>
#include <sched.h>
#include <stdatomic.h>
#include <sys/types.h>
#include <time.h>
#define ARG_UNUSED(x) (void)(x)
#define BIT(n) (1U << (n))
#define MIN(a, b) ((a) < (b) ? (a) : (b))
#define MAX(a, b) ((a) > (b) ? (a) : (b))
/* Same semantics as Zephyr v4.4 sys/util.h (NaN -> high bound). */
#define CLAMP(v, l, h) (((v) <= (l)) ? (l) : MIN(v, h))
#define POPCOUNT(v) __builtin_popcount(v)
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define IS_ENABLED(x) (x)
#define CONFIG_APP_RUN_PROFILING 0
#define CONFIG_APP_DEBUG_EVENTS 1
#define CONFIG_APP_DEBUG_TELEMETRY 1
#define CONFIG_APP_CONTROL_STACK_SIZE 4096
#define CONFIG_APP_CONTROL_PRIORITY 2
#define CONFIG_APP_SENSOR_STACK_SIZE 2048
#ifndef CONFIG_APP_SENSOR_POLL_INTERVAL_MS
#define CONFIG_APP_SENSOR_POLL_INTERVAL_MS 10
#endif
#define CONFIG_APP_RUN_CSV_TELEMETRY_DIVIDER 5
#ifndef CONFIG_APP_CONTROL_INSTANT_TACHOMETER
#define CONFIG_APP_CONTROL_INSTANT_TACHOMETER 1
#endif
#define CONFIG_DT_HAS_ST_VL53L0X_ENABLED 1
#define CONFIG_APP_SENSOR_I2C_SCAN_DEFAULT_ADDR 1
#define CONFIG_APP_SENSOR_I2C_SCAN_INTERVAL_MS 0
#define CONFIG_APP_VL53_I2C_BITRATE 400000
#define CONFIG_APP_WDT_TIMEOUT_MS 500
#ifndef CONFIG_APP_BLACKBOX_ENTRIES
#define CONFIG_APP_BLACKBOX_ENTRIES 100
#endif
/* Host RAM has no reset-surviving section; tests reset it explicitly. */
#define __noinit
#define K_FOREVER (-1LL)
#define K_NO_WAIT 0
#define K_MSEC(ms) (ms)
#define K_THREAD_STACK_DEFINE(n, s) unsigned char n[s]
#define K_THREAD_STACK_SIZEOF(s) sizeof(s)
struct k_mutex {
	pthread_mutex_t native;
};
#define K_MUTEX_DEFINE(n) struct k_mutex n = {PTHREAD_RECURSIVE_MUTEX_INITIALIZER_NP}
extern _Atomic int64_t fake_now_ms;
/* K_FOREVER blocks. A finite timeout polls for a bounded real time (so a
 * briefly contended lock is still won), then reports -EAGAIN like Zephyr and
 * advances fake time by the full timeout the real kernel would have spent. */
static inline int k_mutex_lock(struct k_mutex *m, int64_t t)
{
	if (t < 0)
		return pthread_mutex_lock(&m->native);
	for (int i = 0; i < 2000; i++) {
		if (pthread_mutex_trylock(&m->native) == 0)
			return 0;
		sched_yield();
	}
	atomic_fetch_add(&fake_now_ms, t);
	return -EAGAIN;
}
static inline int k_mutex_unlock(struct k_mutex *m)
{
	return pthread_mutex_unlock(&m->native);
}
struct k_sem {
	_Atomic int count; /* atomic: tests may give/take from two pthreads */
};
#define K_SEM_DEFINE(n, c, l) struct k_sem n = {c}
/* Semaphores are deterministic clock boundaries in control tests. */
static inline void k_sem_give(struct k_sem *s)
{
	atomic_store(&s->count, 1);
}
static inline void k_sem_reset(struct k_sem *s)
{
	atomic_store(&s->count, 0);
}
extern _Atomic uint32_t fake_cycles;
extern void (*fake_sleep_hook)(int64_t);
extern void (*fake_wait_hook)(int64_t);
static inline int k_sem_take(struct k_sem *s, int64_t t)
{
	if (atomic_exchange(&s->count, 0))
		return 0;
	if (fake_wait_hook)
		fake_wait_hook(t);
	return -EAGAIN;
}
static inline int64_t k_uptime_get(void)
{
	return atomic_load(&fake_now_ms);
}
static inline int64_t k_uptime_ticks(void)
{
	return k_uptime_get();
}
static inline int64_t k_ticks_to_us_floor64(int64_t t)
{
	return t * 1000;
}
static inline uint32_t k_cycle_get_32(void)
{
	return atomic_load(&fake_cycles);
}
static inline uint64_t k_cyc_to_us_floor64(uint64_t c)
{
	return c / 150;
}
static inline void k_msleep(int64_t ms)
{
	if (fake_sleep_hook)
		fake_sleep_hook(ms);
	else
		atomic_fetch_add(&fake_now_ms, ms);
}
static inline void k_busy_wait(uint32_t us)
{
	ARG_UNUSED(us);
}
struct k_thread {
	int priority;
	size_t stack;
};
static inline void k_thread_create(struct k_thread *t, void *s, size_t size,
				   void (*f)(void *, void *, void *), void *a, void *b, void *c,
				   int pri, int opts, int64_t delay)
{
	ARG_UNUSED(s);
	ARG_UNUSED(f);
	ARG_UNUSED(a);
	ARG_UNUSED(b);
	ARG_UNUSED(c);
	ARG_UNUSED(opts);
	ARG_UNUSED(delay);
	t->priority = pri;
	t->stack = size;
}
static inline void k_thread_name_set(struct k_thread *t, const char *n)
{
	ARG_UNUSED(t);
	ARG_UNUSED(n);
}
typedef struct k_thread *k_tid_t;
/* Thread identity seen by k_current_get(); tests switch it explicitly. */
extern k_tid_t fake_current_thread;
static inline k_tid_t k_current_get(void)
{
	return fake_current_thread;
}
/* Single-process host: a process-wide mutex stands in for irq locking. */
struct k_spinlock {
	int unused;
};
typedef int k_spinlock_key_t;
extern pthread_mutex_t fake_spin_mutex;
static inline k_spinlock_key_t k_spin_lock(struct k_spinlock *l)
{
	ARG_UNUSED(l);
	pthread_mutex_lock(&fake_spin_mutex);
	return 0;
}
static inline void k_spin_unlock(struct k_spinlock *l, k_spinlock_key_t k)
{
	ARG_UNUSED(l);
	ARG_UNUSED(k);
	pthread_mutex_unlock(&fake_spin_mutex);
}
/* Bounded FIFO with the k_msgq copy semantics; never blocks on the host
 * (an empty get returns -ENOMSG, a full put -ENOMSG). */
struct k_msgq {
	size_t msg_size;
	uint32_t max_msgs;
	char *buffer;
	uint32_t read, used;
	pthread_mutex_t lock;
};
#define K_MSGQ_DEFINE(n, sz, max, align)                                                          \
	static char n##_fake_buf[(sz) * (max)];                                                    \
	struct k_msgq n = {(sz), (max), n##_fake_buf, 0, 0, PTHREAD_MUTEX_INITIALIZER}
static inline int k_msgq_put(struct k_msgq *q, const void *data, int64_t t)
{
	ARG_UNUSED(t);
	int rc = -ENOMSG;
	pthread_mutex_lock(&q->lock);
	if (q->used < q->max_msgs) {
		uint32_t at = (q->read + q->used) % q->max_msgs;
		memcpy(q->buffer + at * q->msg_size, data, q->msg_size);
		q->used++;
		rc = 0;
	}
	pthread_mutex_unlock(&q->lock);
	return rc;
}
static inline int k_msgq_get(struct k_msgq *q, void *data, int64_t t)
{
	ARG_UNUSED(t);
	int rc = -ENOMSG;
	pthread_mutex_lock(&q->lock);
	if (q->used) {
		memcpy(data, q->buffer + q->read * q->msg_size, q->msg_size);
		q->read = (q->read + 1) % q->max_msgs;
		q->used--;
		rc = 0;
	}
	pthread_mutex_unlock(&q->lock);
	return rc;
}
static inline void k_msgq_purge(struct k_msgq *q)
{
	pthread_mutex_lock(&q->lock);
	q->read = 0;
	q->used = 0;
	pthread_mutex_unlock(&q->lock);
}
static inline uint32_t k_msgq_num_used_get(struct k_msgq *q)
{
	pthread_mutex_lock(&q->lock);
	uint32_t n = q->used;
	pthread_mutex_unlock(&q->lock);
	return n;
}
static inline void fake_log(const char *s, ...)
{
	ARG_UNUSED(s);
}
#define LOG_MODULE_REGISTER(...)
#define LOG_LEVEL_INF 0
#define LOG_INF(...) fake_log(__VA_ARGS__)
#define LOG_WRN(...) fake_log(__VA_ARGS__)
#define LOG_ERR(...) fake_log(__VA_ARGS__)
#define LOG_DBG(...) fake_log(__VA_ARGS__)
#define printk(...) ((void)0)
struct device {
	int id;
	const char *name; /* driver-under-test fixtures only */
	const void *config;
	void *data;
};
extern struct device fake_devices[8];
#define DT_NODELABEL(n) FAKE_NODE_##n
#define DT_ALIAS(n) n
/* Host builds have no board aliases (led0 etc.). */
#define DT_HAS_ALIAS(n) 0
#define FAKE_NODE_vl53l0x_0 0
#define FAKE_NODE_vl53l0x_1 1
#define FAKE_NODE_vl53l0x_2 2
#define FAKE_NODE_vl53l0x_3 3
#define FAKE_NODE_vl53l0x_4 4
#define FAKE_NODE_vl53l0x_5 5
#define FAKE_NODE_mpu6050 6
#define FAKE_NODE_i2c1 7
#define FAKE_NODE_wdt0 7
#define FAKE_NODE_gpio0 7
#define DEVICE_DT_GET(n) (&fake_devices[n])
#define DEVICE_DT_GET_OR_NULL(n) DEVICE_DT_GET(n)
static inline bool device_is_ready(const struct device *d)
{
	return d != NULL;
}
struct gpio_dt_spec {
	struct device *port;
	unsigned pin;
};
struct gpio_callback {
	int unused;
};
#define GPIO_DT_SPEC_GET(...)                                                                      \
	{                                                                                          \
		&fake_devices[0], 13                                                               \
	}
#define GPIO_OUTPUT_INACTIVE 0
#define GPIO_OUTPUT_HIGH 0x1
#define GPIO_OPEN_DRAIN 0x2
#define GPIO_PULL_UP 0x4
typedef unsigned gpio_pin_t;
typedef unsigned gpio_flags_t;
/* Port-level GPIO, pinctrl and reset: weak no-op defaults in fake_zephyr.c;
 * test_sensors.c overrides them to model a stuck i2c1 bus. */
int gpio_pin_configure(const struct device *, gpio_pin_t, gpio_flags_t);
int gpio_pin_set_raw(const struct device *, gpio_pin_t, int);
int gpio_pin_get_raw(const struct device *, gpio_pin_t);
struct pinctrl_dev_config;
#define PINCTRL_DT_DEFINE(n) struct fake_pinctrl_unused
#define PINCTRL_DT_DEV_CONFIG_GET(n) ((const struct pinctrl_dev_config *)0)
#define PINCTRL_STATE_DEFAULT 0
int pinctrl_apply_state(const struct pinctrl_dev_config *, uint8_t);
struct reset_dt_spec {
	const struct device *dev;
	uint32_t id;
};
#define RESET_DT_SPEC_GET(n) {&fake_devices[n], 0}
int reset_line_toggle_dt(const struct reset_dt_spec *);
#define GPIO_INPUT 0
#define GPIO_INT_EDGE_TO_ACTIVE 0
static inline bool gpio_is_ready_dt(const struct gpio_dt_spec *s)
{
	ARG_UNUSED(s);
	return true;
}
static inline int gpio_pin_configure_dt(const struct gpio_dt_spec *s, int f)
{
	ARG_UNUSED(s);
	ARG_UNUSED(f);
	return 0;
}
static inline int gpio_pin_toggle_dt(const struct gpio_dt_spec *s)
{
	ARG_UNUSED(s);
	return 0;
}
static inline int gpio_pin_interrupt_configure_dt(const struct gpio_dt_spec *s, int f)
{
	ARG_UNUSED(s);
	ARG_UNUSED(f);
	return 0;
}
static inline void
gpio_init_callback(struct gpio_callback *c,
		   void (*f)(const struct device *, struct gpio_callback *, uint32_t), uint32_t p)
{
	ARG_UNUSED(c);
	ARG_UNUSED(f);
	ARG_UNUSED(p);
}
static inline void gpio_add_callback(struct device *d, struct gpio_callback *c)
{
	ARG_UNUSED(d);
	ARG_UNUSED(c);
}
struct sensor_value {
	int32_t val1, val2;
};
enum sensor_channel { SENSOR_CHAN_DISTANCE, SENSOR_CHAN_GYRO_Z, SENSOR_CHAN_ACCEL_XYZ };
enum sensor_attribute { SENSOR_ATTR_FAKE };
int sensor_sample_fetch(const struct device *);
int sensor_channel_get(const struct device *, enum sensor_channel, struct sensor_value *);
int sensor_attr_get(const struct device *, enum sensor_channel, enum sensor_attribute,
		    struct sensor_value *);
int sensor_attr_set(const struct device *, enum sensor_channel, enum sensor_attribute,
		    const struct sensor_value *);
static inline float sensor_value_to_float(const struct sensor_value *v)
{
	return v->val1 + v->val2 / 1e6f;
}
#define I2C_SPEED_STANDARD 1
#define I2C_SPEED_FAST 2
#define I2C_SPEED_FAST_PLUS 3
#define I2C_SPEED_SET(s) (s)
int i2c_write_read(const struct device *, uint16_t, const void *, size_t, void *, size_t);
int i2c_configure(const struct device *, uint32_t);
typedef _Atomic int32_t atomic_t;
typedef int32_t atomic_val_t;
#define ATOMIC_INIT(v) (v)
#define atomic_get(p) atomic_load(p)
#define atomic_set(p, v) atomic_store(p, v)
#define atomic_inc(p) atomic_fetch_add(p, 1)
#define atomic_or(p, v) atomic_fetch_or(p, v)
#define atomic_and(p, v) atomic_fetch_and(p, v)
struct nvs_fs {
	const struct device *flash_device;
	uint32_t offset, sector_size, sector_count;
};
struct flash_area {
	const struct device *fa_dev;
	uint32_t fa_off, fa_size;
};
#define PARTITION_ID(n) 0
static inline int flash_area_open(int id, const struct flash_area **a)
{
	ARG_UNUSED(id);
	static struct flash_area area = {0};
	*a = &area;
	return 0;
}
static inline void flash_area_close(const struct flash_area *a)
{
	ARG_UNUSED(a);
}
static inline int nvs_mount(struct nvs_fs *n)
{
	ARG_UNUSED(n);
	return 0;
}
ssize_t nvs_read(struct nvs_fs *, uint16_t, void *, size_t);
ssize_t nvs_write(struct nvs_fs *, uint16_t, const void *, size_t);
