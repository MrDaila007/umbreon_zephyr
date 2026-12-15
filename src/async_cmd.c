/*
 * async_cmd.c — queue for long-running commands executed on wifi_async
 *
 * The 5 s start countdown and $TEST block for seconds, so the dispatchers
 * queue them here. Stop sources purge the queue (control.c stop_locked());
 * a test dequeued just before a stop is still refused by its epoch.
 */

#include "async_cmd.h"
#include "control.h"
#include "tests.h"
#include "test_guard.h"

#include <zephyr/kernel.h>
#include <errno.h>
#include <string.h>

enum async_cmd_kind {
	ASYNC_CMD_START = 1,
	ASYNC_CMD_TEST = 2,
};

struct async_cmd_msg {
	uint8_t kind;
	uint32_t epoch; /* test_guard_epoch() when queued (tests only) */
	char arg[24];
};

K_MSGQ_DEFINE(async_cmd_q, sizeof(struct async_cmd_msg), 8, 4);

bool async_cmd_queue_start(void)
{
	struct async_cmd_msg msg = {.kind = ASYNC_CMD_START};

	return k_msgq_put(&async_cmd_q, &msg, K_NO_WAIT) == 0;
}

int async_cmd_request_test(const char *name)
{
	if (!tests_name_valid(name)) {
		return -EINVAL;
	}
	/* One test at a time, nothing may be pending, only from idle. The
	 * worker re-checks atomically (control_try_begin_test). */
	if (!control_is_idle() || control_is_busy() || tests_is_active() ||
	    k_msgq_num_used_get(&async_cmd_q) != 0) {
		return -EBUSY;
	}

	struct async_cmd_msg msg = {.kind = ASYNC_CMD_TEST, .epoch = test_guard_epoch()};

	strncpy(msg.arg, name, sizeof(msg.arg) - 1); /* validated: < 24 chars */
	return k_msgq_put(&async_cmd_q, &msg, K_NO_WAIT) == 0 ? 0 : -EBUSY;
}

void async_cmd_purge(void)
{
	k_msgq_purge(&async_cmd_q);
}

bool async_cmd_run_next(bool wait)
{
	struct async_cmd_msg msg;

	if (k_msgq_get(&async_cmd_q, &msg, wait ? K_FOREVER : K_NO_WAIT) != 0) {
		return false;
	}
	switch (msg.kind) {
	case ASYNC_CMD_START:
		control_cmd_start();
		break;
	case ASYNC_CMD_TEST:
		msg.arg[sizeof(msg.arg) - 1] = '\0';
		tests_run_by_name(msg.arg, msg.epoch);
		break;
	default:
		break;
	}
	return true;
}
