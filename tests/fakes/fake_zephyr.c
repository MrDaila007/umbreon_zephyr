#include "fake_zephyr.h"
_Atomic int64_t fake_now_ms;
_Atomic uint32_t fake_cycles;
void (*fake_sleep_hook)(int64_t);
void (*fake_wait_hook)(int64_t);
struct device fake_devices[8] = {{0}, {1}, {2}, {3}, {4}, {5}, {6}, {7}};
k_tid_t fake_current_thread;
pthread_mutex_t fake_spin_mutex = PTHREAD_MUTEX_INITIALIZER;
