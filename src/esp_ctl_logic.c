/* esp_ctl_logic.c — see esp_ctl_logic.h. Pure C, no Zephyr dependencies. */
#include "esp_ctl_logic.h"

#include <string.h>

size_t esp_ctl_plan(enum esp_ctl_op op, struct esp_ctl_step *out, size_t cap)
{
	if (out == NULL || cap < ESP_CTL_MAX_STEPS) {
		return 0;
	}
	switch (op) {
	case ESP_CTL_RESET:
		out[0] = (struct esp_ctl_step){ true, false, ESP_CTL_RST_PULSE_MS };
		out[1] = (struct esp_ctl_step){ false, false, 0 };
		return 2;
	case ESP_CTL_BOOTLOADER:
		/* GPIO0 low while RST rises: the ROM samples it at reset release
		 * and enters the UART download mode. */
		out[0] = (struct esp_ctl_step){ true, true, ESP_CTL_RST_PULSE_MS };
		out[1] = (struct esp_ctl_step){ false, true, ESP_CTL_BOOT_HOLD_MS };
		out[2] = (struct esp_ctl_step){ false, false, 0 };
		return 3;
	default:
		return 0;
	}
}

bool esp_ctl_execute(enum esp_ctl_op op, const struct esp_ctl_io *io)
{
	struct esp_ctl_step steps[ESP_CTL_MAX_STEPS];

	if (io == NULL || io->set == NULL || io->sleep_ms == NULL) {
		return false;
	}
	size_t n = esp_ctl_plan(op, steps, ESP_CTL_MAX_STEPS);

	for (size_t i = 0; i < n; i++) {
		io->set(io->ctx, steps[i].rst_low, steps[i].boot_low);
		if (steps[i].hold_ms > 0) {
			io->sleep_ms(io->ctx, steps[i].hold_ms);
		}
	}
	return n > 0;
}

void esp_session_start(struct esp_session *s, uint32_t now_ms)
{
	s->start_ms = now_ms;
	s->last_ms = now_ms;
	s->traffic = false;
}

void esp_session_note_traffic(struct esp_session *s, uint32_t now_ms)
{
	s->traffic = true;
	s->last_ms = now_ms;
}

enum esp_session_verdict esp_session_check(const struct esp_session *s, uint32_t now_ms)
{
	uint32_t total = now_ms - s->start_ms;
	uint32_t quiet = now_ms - s->last_ms;

	if (total >= ESP_SESSION_CAP_MS) {
		return ESP_SESSION_EXIT_CAP;
	}
	if (s->traffic && quiet >= ESP_SESSION_IDLE_MS) {
		return ESP_SESSION_EXIT_IDLE;
	}
	if (!s->traffic && total >= ESP_SESSION_NO_TRAFFIC_MS) {
		return ESP_SESSION_EXIT_NO_TRAFFIC;
	}
	return ESP_SESSION_CONTINUE;
}

const char *esp_session_reason(enum esp_session_verdict v)
{
	switch (v) {
	case ESP_SESSION_EXIT_IDLE:
		return "idle";
	case ESP_SESSION_EXIT_NO_TRAFFIC:
		return "no_traffic";
	case ESP_SESSION_EXIT_CAP:
		return "cap";
	default:
		return "run";
	}
}

enum esp_cmd esp_cmd_parse(const char *line)
{
	if (line == NULL) {
		return ESP_CMD_NONE;
	}
	if (strcmp(line, "$ESPFLASH") == 0) {
		return ESP_CMD_FLASH;
	}
	if (strcmp(line, "$ESPRST") == 0) {
		return ESP_CMD_RST;
	}
	return ESP_CMD_NONE;
}
