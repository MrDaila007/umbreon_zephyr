/* CONFIG_APP_SERVO_CAL=n (race build): same production wifi_cmd.c and
 * fixtures as test_wifi_cmd.c; $SRVCAL must reply $NAK:disabled. */
#define TEST_SERVO_CAL_OFF 1
#include "test_wifi_cmd.c"
