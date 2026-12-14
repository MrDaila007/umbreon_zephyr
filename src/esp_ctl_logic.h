/*
 * esp_ctl_logic.h — pure ESP8266 reset / bootloader sequencing (no Zephyr)
 *
 * The optional wires GP20 -> ESP RST and GP21 -> ESP D3 (GPIO0) are
 * open-drain by design: a pin is either driven LOW or released (high
 * impedance, no pull). The sequences below therefore only ever say "low" or
 * "release"; nothing in this module can request a HIGH level.
 *
 * Everything here is host-testable (tests/test_esp_ctl.c): sequence plans, an
 * executor that talks to an abstract pin/sleep interface, the flash-bridge
 * session timeouts and the UART0 command parser.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* ─── Pin sequences ──────────────────────────────────────────────────────── */

#define ESP_CTL_RST_PULSE_MS 100    /* RST held low */
#define ESP_CTL_BOOT_HOLD_MS 150    /* GPIO0 held low after RST is released */

enum esp_ctl_op {
	ESP_CTL_RESET,      /* normal reboot: GPIO0 released, RST pulsed low */
	ESP_CTL_BOOTLOADER, /* reboot into the ROM serial bootloader */
};

struct esp_ctl_step {
	bool rst_low;      /* true: drive RST low, false: release */
	bool boot_low;     /* true: drive GPIO0 low, false: release */
	uint16_t hold_ms;  /* keep this state for hold_ms before the next step */
};

#define ESP_CTL_MAX_STEPS 3

/* Fill out[] (capacity cap >= ESP_CTL_MAX_STEPS) with the steps of op.
 * The last step always releases both pins. Returns the step count, 0 when
 * op is unknown or cap is too small. */
size_t esp_ctl_plan(enum esp_ctl_op op, struct esp_ctl_step *out, size_t cap);

struct esp_ctl_io {
	void *ctx;
	void (*set)(void *ctx, bool rst_low, bool boot_low);
	void (*sleep_ms)(void *ctx, uint32_t ms);
};

/* Run the plan of op against io. Returns false for an unknown op/bad io. */
bool esp_ctl_execute(enum esp_ctl_op op, const struct esp_ctl_io *io);

/* ─── Flash-bridge session timing ────────────────────────────────────────── */

/* Idle exit: esptool's FLASH_BEGIN erase and the stub's flash writes can leave
 * the line silent for many seconds (esptool budgets ~30 s/MB). 45 s is a
 * conservative guess, NOT measured on hardware: measure the longest silent gap
 * of a real flash and tune. */
#define ESP_SESSION_IDLE_MS       45000  /* silence after traffic started */
#define ESP_SESSION_NO_TRAFFIC_MS 60000  /* host never started esptool */
#define ESP_SESSION_CAP_MS        300000 /* absolute cap (5 min) */

enum esp_session_verdict {
	ESP_SESSION_CONTINUE = 0,
	ESP_SESSION_EXIT_IDLE,       /* traffic seen, then silence */
	ESP_SESSION_EXIT_NO_TRAFFIC, /* no byte at all after start */
	ESP_SESSION_EXIT_CAP,        /* overall cap reached */
};

struct esp_session {
	uint32_t start_ms;
	uint32_t last_ms;
	bool traffic;
};

void esp_session_start(struct esp_session *s, uint32_t now_ms);
/* A byte crossed the bridge in either direction at now_ms. */
void esp_session_note_traffic(struct esp_session *s, uint32_t now_ms);
/* Wrap-safe for 32-bit millisecond counters. */
enum esp_session_verdict esp_session_check(const struct esp_session *s, uint32_t now_ms);
const char *esp_session_reason(enum esp_session_verdict v);

/* ─── UART0 console commands ─────────────────────────────────────────────── */

enum esp_cmd {
	ESP_CMD_NONE = 0,
	ESP_CMD_FLASH, /* $ESPFLASH */
	ESP_CMD_RST,   /* $ESPRST */
};

/* Exact, case-sensitive match of a whole line (no arguments, no suffix). */
enum esp_cmd esp_cmd_parse(const char *line);
