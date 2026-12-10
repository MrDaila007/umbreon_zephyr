/* Actual control translation unit. Clock/PWM/sensor/transport are faked. */
#include <fake_zephyr.h>
#include <setjmp.h>
#include "../src/control.c"
static struct car_settings config;
static int esc, steer_out, pid_calls, polls, recoveries;
static float target, measured, voltage = 8.0f;
static uint32_t pulses;
static bool needs_recovery;
static void (*poll_hook)(void);
static int range[SENSOR_COUNT];
void settings_get_copy(struct car_settings *out)
{
	*out = config;
}
void car_write_speed(int v)
{
	esc = v;
	target = 0;
}
void car_write_steer(int v)
{
	steer_out = v;
}
void car_write_speed_ms(float v)
{
	target = v;
}
void car_pid_control(void)
{
	pid_calls++;
	esc = target > 0 ? 100 : 0;
}
void car_pid_reset(void)
{
	target = 0;
}
void car_write_esc_us(int v)
{
	esc = v;
}
void car_write_servo_raw(int v)
{
	steer_out = v;
}
float taho_get_speed(void)
{
	return measured;
}
float taho_get_instant_speed(void)
{
	return measured;
}
uint32_t taho_get_count(void)
{
	return pulses;
}
void sensors_get_distances(int out[6])
{
	polls++;
	if (poll_hook)
		poll_hook();
	memcpy(out, range, sizeof(range));
}
bool sensors_recovery_needed(void)
{
	return needs_recovery;
}
bool sensors_recover_all(void)
{
	recoveries++;
	assert(esc == 0 && steer_out == 0);
	assert(control_is_busy());
	assert(!control_request_start());
	assert(!control_set_drv_enabled(true));
	assert(!control_request_recovery());
	assert(!control_bench_esc(1600));
	needs_recovery = false;
	return true;
}
int sensors_online_count(void)
{
	return 6;
}
uint32_t sensors_restart_count(void)
{
	return 0;
}
void imu_update(void) {}
void imu_reset_heading(void) {}
float imu_get_yaw_rate(void)
{
	return 0;
}
float imu_get_heading(void)
{
	return 0;
}
float battery_get_voltage(void)
{
	return voltage;
}
void wifi_cmd_send(const char *s)
{
	ARG_UNUSED(s);
}
void wifi_cmd_printf(const char *s, ...)
{
	ARG_UNUSED(s);
}
void display_notify_run_state(bool v)
{
	ARG_UNUSED(v);
}
void buzzer_play(enum buzzer_event e)
{
	ARG_UNUSED(e);
}
void wdt_feed_kick(void) {}
static void reset(void)
{
	control_cmd_stop();
	settings_defaults(&config);
	cutoff_active = false;
	recovery_active = false;
	recovery_pending = false;
	bat_low_since = -1;
	fake_now_ms = 100;
	voltage = 8;
	measured = 0;
	pulses = 0;
	poll_hook = NULL;
	needs_recovery = false;
	mnv = MNV_NONE;
	work_generation = mode_generation;
	for (int i = 0; i < 6; i++)
		range[i] = 2000;
}
static void arm(void)
{
	assert(control_set_drv_enabled(true));
	assert(control_set_manual(400, 1));
	control_step(&config, k_uptime_get());
	assert(esc > 0);
}
static void stop_during_poll(void)
{
	poll_hook = NULL;
	control_cmd_stop();
}
static void refresh_during_poll(void)
{
	poll_hook = NULL;
	assert(control_set_manual(-300, 0.4f));
}
static void drive_and_timeout(void)
{
	reset();
	config.loop_ms = 1000;
	arm();
	fake_now_ms = 599;
	assert(manual_timeout_check() == 1);
	assert(esc > 0);
	fake_now_ms = 600;
	assert(manual_timeout_check() == -1);
	assert(esc == 0 && steer_out == 0 && !drv_enabled && !manual_mode);
	assert(!control_set_manual(0, 1));
	assert(control_request_start());
	assert(!monitor_mode);
	control_cancel_start_request();
	arm();
	fake_now_ms = 1099;
	assert(control_set_manual(-200, 0.5f));
	fake_now_ms = 1100;
	assert(manual_timeout_check() == 499);
	fake_now_ms = 1599;
	assert(manual_timeout_check() == -1);
	assert(esc == 0);
}
static void stale_work_cases(void)
{
	reset();
	arm();
	poll_hook = stop_during_poll;
	control_step(&config, 100);
	assert(esc == 0 && steer_out == 0);
	arm();
	poll_hook = refresh_during_poll;
	control_step(&config, 100);
	assert(steer_out == 400);
	control_step(&config, 100);
	assert(steer_out == -300 && target == 0.4f);
	reset();
	assert(control_request_start());
	start_state = CTRL_START_RUNNING;
	poll_hook = stop_during_poll;
	control_step(&config, 100);
	assert(esc == 0 && steer_out == 0);
	reset();
	arm();
	uint64_t old = work_generation;
	control_cmd_stop();
	assert(control_set_drv_enabled(true));
	assert(control_set_manual(0, 1));
	work_generation = old;
	guarded_speed(400);
	guarded_speed_ms(1);
	guarded_pid();
	assert(esc == 0);
}
static void safety_modes(void)
{
	reset();
	control_cmd_monitor();
	assert(control_is_monitor());
	assert(control_request_start());
	assert(!control_is_monitor());
	control_cancel_start_request();
	control_cmd_monitor();
	config.bat_enabled = true;
	voltage = 5;
	control_step(&config, 100);
	control_step(&config, 10101);
	assert(cutoff_active && !monitor_mode && esc == 0 && steer_out == 0);
	assert(!control_request_start());
	assert(!control_set_drv_enabled(true));
	control_cmd_monitor();
	assert(!monitor_mode);
	voltage = 8;
	control_step(&config, 10200);
	assert(control_request_start());
	control_cancel_start_request();
	assert(control_bench_esc(1600));
	control_step(&config, 10300);
	assert(esc == 1600);
	arm();
	assert(control_request_recovery());
	assert(esc == 0);
	assert(!control_request_recovery());
	control_step(&config, 10400);
	assert(recoveries == 1 && !drv_enabled && !control_is_running());
	assert(!control_set_manual(0, 1));
	reset();
	arm();
	needs_recovery = true;
	control_step(&config, 100);
	assert(esc == 0 && !drv_enabled);
}
static void maneuver_cases(void)
{
	reset();
	assert(control_request_start());
	start_state = CTRL_START_RUNNING;
	work_generation = mode_generation;
	measured = 1;
	mnv_deadline = -999;
	fake_now_ms = 1000;
	maneuver_start_long(&config);
	assert(mnv_deadline == 3000 && mnv == MNV_LONG_WAIT_STOP);
	fake_now_ms = 2999;
	maneuver_tick(&config);
	assert(mnv == MNV_LONG_WAIT_STOP);
	fake_now_ms = 3000;
	maneuver_tick(&config);
	assert(mnv == MNV_LONG_BRAKE && esc == config.reverse_brake_cmd);
	fake_now_ms = mnv_deadline;
	maneuver_tick(&config);
	assert(mnv == MNV_LONG_NEUTRAL && esc == 0);
	fake_now_ms += 79;
	maneuver_tick(&config);
	assert(mnv == MNV_LONG_NEUTRAL);
	fake_now_ms++;
	maneuver_tick(&config);
	assert(mnv == MNV_LONG_REVERSE && esc == config.reverse_drive_cmd);
	fake_now_ms = mnv_deadline;
	maneuver_tick(&config);
	assert(mnv == MNV_LONG_FORWARD && target == config.long_forward_speed_cap);
	assert(mnv_deadline == k_uptime_get() + config.long_forward_ms);
	fake_now_ms = mnv_deadline;
	maneuver_tick(&config);
	assert(mnv == MNV_NONE);
	for (int cw = 0; cw < 2; cw++) {
		config.race_cw = cw;
		measured = 0;
		range[IDX_LEFT] = range[IDX_RIGHT] = 800;
		maneuver_start_back(&config);
		assert(mnv_steer == (cw ? -600 : 600));
		maneuver_tick(&config);
		assert(mnv == MNV_BACK_BRAKE);
		fake_now_ms = mnv_deadline;
		maneuver_tick(&config);
		assert(mnv == MNV_BACK_NEUTRAL);
		fake_now_ms = mnv_deadline;
		maneuver_tick(&config);
		assert(mnv == MNV_BACK_REVERSE);
		fake_now_ms = mnv_deadline;
		maneuver_tick(&config);
		assert(mnv == MNV_NONE && esc == 0);
	}
	maneuver_start_burst(&config);
	fake_now_ms = mnv_deadline;
	maneuver_tick(&config);
	assert(mnv == MNV_BURST_PRE_STEER);
	fake_now_ms = mnv_deadline;
	maneuver_tick(&config);
	assert(mnv == MNV_BACK_WAIT_STOP);
	maneuver_tick(&config);
	fake_now_ms = mnv_deadline;
	maneuver_tick(&config);
	fake_now_ms = mnv_deadline;
	maneuver_tick(&config);
	fake_now_ms = mnv_deadline;
	maneuver_tick(&config);
	assert(mnv == MNV_BURST_FORWARD && target == config.burst_forward_speed);
	fake_now_ms = mnv_deadline;
	maneuver_tick(&config);
	assert(mnv == MNV_NONE);
}
static void maneuver_exit_cases(void)
{
	reset();
	assert(control_request_start());
	start_state = CTRL_START_RUNNING;
	work_generation = mode_generation;
	range[IDX_LEFT] = 1000;
	range[IDX_RIGHT] = 300;
	maneuver_start_back(&config);
	assert(mnv_steer == -600);
	range[IDX_LEFT] = 300;
	range[IDX_RIGHT] = 1000;
	maneuver_start_back(&config);
	assert(mnv_steer == 600);
	measured = 1;
	fake_now_ms = mnv_deadline - 1;
	maneuver_tick(&config);
	assert(mnv == MNV_BACK_WAIT_STOP);
	fake_now_ms++;
	maneuver_tick(&config);
	assert(mnv == MNV_BACK_BRAKE);
	fake_now_ms = mnv_deadline;
	maneuver_tick(&config);
	fake_now_ms = mnv_deadline;
	maneuver_tick(&config);
	assert(mnv == MNV_BACK_REVERSE);
	range[IDX_FRONT_LEFT] = 2000;
	range[IDX_FRONT_RIGHT] = 2000;
	pulses = 1;
	maneuver_tick(&config);
	assert(mnv == MNV_BACK_REVERSE); /* <0.13m */
	pulses = 2;
	range[IDX_FRONT_LEFT] = 100;
	maneuver_tick(&config);
	assert(mnv == MNV_BACK_REVERSE);
	range[IDX_FRONT_LEFT] = 2000;
	maneuver_tick(&config);
	assert(mnv == MNV_NONE && esc == 0);
	measured = 0;
	maneuver_start_long(&config);
	maneuver_tick(&config);
	assert(mnv == MNV_LONG_BRAKE);
	control_cmd_stop();
	fake_now_ms = mnv_deadline;
	maneuver_tick(&config);
	assert(esc == 0);
	control_step(&config, k_uptime_get());
	assert(mnv == MNV_NONE);
}
static void countdown_cancel_sleep(int64_t ms)
{
	fake_now_ms += ms;
	control_cmd_stop();
	assert(control_request_start());
	fake_sleep_hook = NULL;
}
static void countdown_cases(void)
{
	reset();
	control_cmd_monitor();
	assert(control_request_start());
	fake_sleep_hook = countdown_cancel_sleep;
	control_cmd_start();
	assert(control_is_countdown()); /* old generation cannot finish a new countdown */
	control_cmd_start();
	assert(control_is_running());
	control_cmd_stop();
	assert(!control_is_countdown() && !control_is_running());
}
static jmp_buf timeout_exit;
static void timeout_wait(int64_t t)
{
	if (t < 0)
		longjmp(timeout_exit, 1);
	assert(t == 500);
	fake_now_ms += t;
}
static void timeout_thread_case(void)
{
	reset();
	arm();
	fake_wait_hook = timeout_wait;
	if (!setjmp(timeout_exit))
		timeout_thread(NULL, NULL, NULL);
	fake_wait_hook = NULL;
	assert(esc == 0 && !drv_enabled);
	control_init();
	assert(timeout_thread_data.priority == 1 && timeout_thread_data.stack == 2048);
}
int main(void)
{
	drive_and_timeout();
	stale_work_cases();
	safety_modes();
	maneuver_cases();
	maneuver_exit_cases();
	countdown_cases();
	timeout_thread_case();
	puts("PASS production control: deadline thread, rearm, stale work, 1000ms loop, recovery, "
	     "cutoff, maneuver phases");
}
