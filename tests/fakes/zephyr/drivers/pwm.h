#include <fake_zephyr.h>
/* PWM driver boundary; tests define pwm_set_pulse_dt() to observe the ESC pulse. */
#define NSEC_PER_SEC 1000000000ULL
#define USEC_PER_SEC 1000000ULL
#define PWM_USEC(x) ((uint32_t)(x) * 1000U)
#define FAKE_NODE_servo 0
#define FAKE_NODE_esc 1
struct pwm_dt_spec {
	const struct device *dev;
	uint32_t channel, period, flags;
};
#define PWM_DT_SPEC_GET(n)                                                                         \
	{                                                                                          \
		&fake_devices[0], (n), 20000000U, 0                                                \
	}
static inline bool pwm_is_ready_dt(const struct pwm_dt_spec *s)
{
	ARG_UNUSED(s);
	return true;
}
static inline int pwm_get_cycles_per_sec(const struct device *d, uint32_t ch, uint64_t *cps)
{
	ARG_UNUSED(d);
	ARG_UNUSED(ch);
	*cps = 1000000ULL;
	return 0;
}
static inline int pwm_set_cycles(const struct device *d, uint32_t ch, uint32_t period,
				 uint32_t pulse, uint32_t flags)
{
	ARG_UNUSED(d);
	ARG_UNUSED(ch);
	ARG_UNUSED(period);
	ARG_UNUSED(pulse);
	ARG_UNUSED(flags);
	return 0;
}
int pwm_set_pulse_dt(const struct pwm_dt_spec *spec, uint32_t pulse_ns);
