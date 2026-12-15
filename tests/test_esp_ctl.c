/* Production src/esp_ctl_logic.c: ESP8266 reset/bootloader sequencing,
 * flash-bridge session timeouts and UART0 command parsing. */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "../src/esp_ctl_logic.c"

static int failures;
#define CHECK(name, cond)                                                            \
	do {                                                                         \
		if (!(cond)) {                                                       \
			failures++;                                                  \
			printf("  FAIL  %s (line %d)\n", name, __LINE__);            \
		}                                                                    \
	} while (0)

/* Recording io with a real pin model: the level each pin has at every moment
 * (sleep, i.e. time passing) is captured, plus the GPIO0 level sampled at each
 * RST rising edge (the ROM straps on it). */
struct rec {
	bool rst_low, boot_low;     /* current pin state */
	int n_sleep;
	struct { bool rst_low, boot_low; uint32_t ms; } at_sleep[8];
	int rising_edges;           /* RST low -> released */
	bool boot_low_at_rising;    /* GPIO0 level when RST was released */
	bool final_rst_low, final_boot_low;
	uint32_t total_ms;
};
static void rec_set(void *c, bool r, bool b)
{
	struct rec *x = c;

	if (x->rst_low && !r) {
		x->rising_edges++;
		x->boot_low_at_rising = b;
	}
	x->rst_low = r;
	x->boot_low = b;
	x->final_rst_low = r;
	x->final_boot_low = b;
}
static void rec_sleep(void *c, uint32_t ms)
{
	struct rec *x = c;

	x->at_sleep[x->n_sleep].rst_low = x->rst_low;
	x->at_sleep[x->n_sleep].boot_low = x->boot_low;
	x->at_sleep[x->n_sleep++].ms = ms;
	x->total_ms += ms;
}

static void test_reset(void)
{
	struct rec r = { 0 };
	struct esp_ctl_io io = { &r, rec_set, rec_sleep };

	CHECK("reset ok", esp_ctl_execute(ESP_CTL_RESET, &io));
	CHECK("one sleep", r.n_sleep == 1);
	CHECK("RST low for ~100ms", r.at_sleep[0].rst_low && r.at_sleep[0].ms == 100);
	/* The real check: GPIO0 is never low at any point of a normal reset. */
	CHECK("GPIO0 released while RST low", !r.at_sleep[0].boot_low);
	CHECK("one RST release", r.rising_edges == 1);
	CHECK("GPIO0 high at RST release (normal boot)", !r.boot_low_at_rising);
	CHECK("both released at end", !r.final_rst_low && !r.final_boot_low);
}

static void test_bootloader(void)
{
	struct rec r = { 0 };
	struct esp_ctl_io io = { &r, rec_set, rec_sleep };

	CHECK("boot ok", esp_ctl_execute(ESP_CTL_BOOTLOADER, &io));
	CHECK("two sleeps", r.n_sleep == 2);
	CHECK("phase 1: RST and GPIO0 low ~100ms",
	      r.at_sleep[0].rst_low && r.at_sleep[0].boot_low && r.at_sleep[0].ms == 100);
	CHECK("phase 2: RST released, GPIO0 still low 100..200ms",
	      !r.at_sleep[1].rst_low && r.at_sleep[1].boot_low && r.at_sleep[1].ms >= 100 &&
	      r.at_sleep[1].ms <= 200);
	CHECK("one RST release", r.rising_edges == 1);
	CHECK("GPIO0 low when RST rises (ROM strap)", r.boot_low_at_rising);
	CHECK("both released at end", !r.final_rst_low && !r.final_boot_low);
}

static void test_plan_bounds(void)
{
	struct esp_ctl_step s[ESP_CTL_MAX_STEPS];
	struct rec r = { 0 };
	struct esp_ctl_io io = { &r, rec_set, rec_sleep };
	struct esp_ctl_io bad = { &r, NULL, rec_sleep };

	CHECK("cap too small", esp_ctl_plan(ESP_CTL_RESET, s, 2) == 0);
	CHECK("null out", esp_ctl_plan(ESP_CTL_RESET, NULL, 3) == 0);
	CHECK("bad op", esp_ctl_plan((enum esp_ctl_op)9, s, 3) == 0);
	CHECK("bad op exec", !esp_ctl_execute((enum esp_ctl_op)9, &io) && r.n_sleep == 0 &&
	      r.rising_edges == 0);
	CHECK("null io", !esp_ctl_execute(ESP_CTL_RESET, NULL));
	CHECK("null set", !esp_ctl_execute(ESP_CTL_RESET, &bad));
	for (int op = 0; op < 2; op++) {
		size_t n = esp_ctl_plan((enum esp_ctl_op)op, s, 3);
		CHECK("last step releases", n > 0 && !s[n - 1].rst_low && !s[n - 1].boot_low);
	}
}

static void test_session(void)
{
	struct esp_session s;

	esp_session_start(&s, 1000);
	CHECK("fresh continue", esp_session_check(&s, 1000) == ESP_SESSION_CONTINUE);
	CHECK("no traffic waits", esp_session_check(&s, 1000 + 59999) == ESP_SESSION_CONTINUE);
	CHECK("no traffic exit", esp_session_check(&s, 1000 + 60000) == ESP_SESSION_EXIT_NO_TRAFFIC);

	esp_session_start(&s, 1000);
	esp_session_note_traffic(&s, 5000);
	CHECK("idle not yet", esp_session_check(&s, 5000 + 44999) == ESP_SESSION_CONTINUE);
	CHECK("idle exit", esp_session_check(&s, 5000 + 45000) == ESP_SESSION_EXIT_IDLE);
	esp_session_note_traffic(&s, 12000);
	CHECK("traffic resets idle", esp_session_check(&s, 12000 + 44999) == ESP_SESSION_CONTINUE);

	/* Continuous traffic still ends at the cap. */
	esp_session_start(&s, 0);
	esp_session_note_traffic(&s, ESP_SESSION_CAP_MS - 1);
	CHECK("below cap", esp_session_check(&s, ESP_SESSION_CAP_MS - 1) == ESP_SESSION_CONTINUE);
	CHECK("cap", esp_session_check(&s, ESP_SESSION_CAP_MS) == ESP_SESSION_EXIT_CAP);

	/* 32-bit millisecond wrap. */
	esp_session_start(&s, 0xFFFFFF00u);
	esp_session_note_traffic(&s, 0xFFFFFF80u);
	CHECK("wrap idle not yet", esp_session_check(&s, 0xFFFFFF80u + 44999u) == ESP_SESSION_CONTINUE);
	CHECK("wrap idle exit", esp_session_check(&s, 0xFFFFFF80u + 45000u) == ESP_SESSION_EXIT_IDLE);

	CHECK("reason idle", strcmp(esp_session_reason(ESP_SESSION_EXIT_IDLE), "idle") == 0);
	CHECK("reason cap", strcmp(esp_session_reason(ESP_SESSION_EXIT_CAP), "cap") == 0);
	CHECK("reason nt", strcmp(esp_session_reason(ESP_SESSION_EXIT_NO_TRAFFIC), "no_traffic") == 0);
}

static void test_parse(void)
{
	CHECK("flash", esp_cmd_parse("$ESPFLASH") == ESP_CMD_FLASH);
	CHECK("rst", esp_cmd_parse("$ESPRST") == ESP_CMD_RST);
	CHECK("suffix", esp_cmd_parse("$ESPFLASH:1") == ESP_CMD_NONE);
	CHECK("space", esp_cmd_parse("$ESPFLASH ") == ESP_CMD_NONE);
	CHECK("case", esp_cmd_parse("$espflash") == ESP_CMD_NONE);
	CHECK("prefix", esp_cmd_parse("$ESP") == ESP_CMD_NONE);
	CHECK("empty", esp_cmd_parse("") == ESP_CMD_NONE);
	CHECK("null", esp_cmd_parse(NULL) == ESP_CMD_NONE);
	CHECK("other", esp_cmd_parse("$STOP") == ESP_CMD_NONE);
}

int main(void)
{
	test_reset();
	test_bootloader();
	test_plan_bounds();
	test_session();
	test_parse();
	if (failures) {
		printf("test_esp_ctl: %d FAILED\n", failures);
		return 1;
	}
	printf("test_esp_ctl: all passed\n");
	return 0;
}
