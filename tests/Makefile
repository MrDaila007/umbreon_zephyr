CC      ?= gcc
CFLAGS  := -Wall -Wextra -std=c99 -g -O0 -I.
LDFLAGS := -lm

# Zephyr workspace
PROJECT_ROOT  := $(abspath ..)
ZEPHYR_VENV   ?= /media/user/D/Misc/zephyrproject-v4.4/.venv/bin/activate
ZEPHYR_BASE   ?= /media/user/D/Misc/zephyrproject-v4.4/zephyr
export ZEPHYR_SDK_INSTALL_DIR ?= /media/user/D/Misc/zephyr-sdk-1.0.0
ZTEST_SRC     := ztest
ZTEST_BUILD   ?= $(PROJECT_ROOT)/build/ztest
# 32-bit native_sim needs gcc-multilib; 64-bit works out of the box.
ZTEST_BOARD   ?= native_sim/native/64

.PHONY: all test test-host test-ztest clean clean-ztest

# ── Default: run both ─────────────────────────────────────────────────────────
all: test

test: test-host test-ztest

# ── Host unit tests (gcc, no Zephyr) ─────────────────────────────────────────
test_unit: test_unit.c zephyr_stubs.h test_runner.h
	$(CC) $(CFLAGS) -o $@ $< $(LDFLAGS)

PRODUCTION_TESTS := test_timescale test_maneuver test_settings test_settings_table test_sensors test_sensing test_wifi_status test_debug_trace test_blackbox test_failsafe test_tests_guard test_fault_inject test_fault_inject_off test_line_rx test_wifi_cmd test_wifi_cmd_off test_car_pid test_car_pid_off test_vl53_driver test_esp_ctl test_bridge_ring
HOST_FAKE_FLAGS := -D_GNU_SOURCE -Ifakes -I../src -pthread -ffunction-sections -fdata-sections
HOST_FAKE_LDFLAGS := -pthread -Wl,--gc-sections
PRODUCTION_DEPS := $(wildcard ../src/*.c ../src/*.h fakes/*.h fakes/zephyr/*.h fakes/zephyr/*/*.h)

$(PRODUCTION_TESTS): %: %.c $(PRODUCTION_DEPS) settings_cases.h settings_golden.h ../shared/settings_params.def
	$(CC) $(CFLAGS) $(HOST_FAKE_FLAGS) -o $@ $< fakes/fake_zephyr.c $(if $(filter-out test_settings test_settings_table,$@),../src/settings_validation.c,) $(LDFLAGS) $(HOST_FAKE_LDFLAGS)

test_car_pid_off: test_car_pid.c
test_wifi_cmd_off: test_wifi_cmd.c

# Compiles the real vl53l0x_enhanced driver against a fake ST API.
test_vl53_driver: HOST_FAKE_FLAGS := -Ifakes/vl53drv $(HOST_FAKE_FLAGS)
test_vl53_driver: ../modules/vl53l0x_enhanced/drivers/sensor/vl53l0x/vl53l0x_enhanced.c ../modules/vl53l0x_enhanced/include/vl53l0x_enhanced.h $(wildcard fakes/vl53drv/*.h fakes/vl53drv/zephyr/drivers/sensor/*.h)

test-host: test_unit $(PRODUCTION_TESTS)
	@python3 ../tools/test_gen_settings.py
	@python3 ../tools/gen_settings.py --check
	@python3 ../tools/test_esp_flash_via_rp.py
	@sh ./test_check_stable.sh
	@./test_unit
	@set -e; for test in $(PRODUCTION_TESTS); do ./$$test; done

# ── Zephyr ztest (native_sim) ────────────────────────────────────────────────
test-ztest:
	@echo "══ Zephyr ztest ($(ZTEST_BOARD)) ══"
	@rm -rf $(ZTEST_BUILD)
	@. $(ZEPHYR_VENV) && \
		ZEPHYR_BASE=$(ZEPHYR_BASE) \
		west build -b $(ZTEST_BOARD) -d $(ZTEST_BUILD) --pristine always $(ZTEST_SRC)
	@$(ZTEST_BUILD)/zephyr/zephyr.exe

# ── Clean ─────────────────────────────────────────────────────────────────────
clean:
	rm -f test_unit $(PRODUCTION_TESTS)

clean-ztest:
	rm -rf $(ZTEST_BUILD)

clean-all: clean clean-ztest
