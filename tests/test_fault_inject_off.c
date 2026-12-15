/* UMB-26: CONFIG_APP_FAULT_INJECTION=n (race build). fault_inject.c is not
 * compiled; the header's inline stubs must inject nothing and $FI must reply
 * $NAK:disabled. */
#include <fake_zephyr.h>
#include "../src/fault_inject.h"

static char tx_log[256];
void wifi_cmd_send(const char *s)
{
	assert(strlen(tx_log) + strlen(s) < sizeof(tx_log));
	strcat(tx_log, s);
}
int main(void)
{
	static const char *const cmds[] = {"?", ":CLR", ":TOF=0,off", ":IMU=fail", ":HANG=control",
					   ":FAULT", ":bogus"};
	for (size_t i = 0; i < ARRAY_SIZE(cmds); i++) {
		tx_log[0] = '\0';
		fault_inject_cmd(cmds[i]);
		assert(strcmp(tx_log, "$NAK:disabled\n") == 0);
	}
	for (int i = 0; i < 6; i++)
		assert(!fault_inject_tof_dead(i));
	assert(!fault_inject_imu_failed() && !fault_inject_tach_frozen());
	fault_inject_control_tick(); /* no-op */
	puts("PASS production fault injection disabled build: $NAK:disabled, no-op stubs");
}
