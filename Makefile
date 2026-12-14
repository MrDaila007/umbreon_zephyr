SHELL := /bin/bash

BOARD        ?= rpi_pico2/rp2350a/m33
BOARD_PICO2W ?= rpi_pico2/rp2350a/m33/w
ZEPHYR_DIR   ?= /media/user/D/Misc/zephyrproject-v4.4
export ZEPHYR_SDK_INSTALL_DIR ?= /media/user/D/Misc/zephyr-sdk-1.0.0
BUILD_DIR    ?= $(CURDIR)/build
BENCH_BUILD_DIR ?= $(CURDIR)/build-bench
BUILD_DIR_PICO2W ?= $(CURDIR)/build-pico2w
BENCH_BUILD_DIR_PICO2W ?= $(CURDIR)/build-bench-pico2w
SRC_DIR      ?= $(CURDIR)
MOUNT_POINT  ?= /media/$(USER)/RP2350
SERIAL_PORT  ?= /dev/ttyACM0
PROBE_UART   ?= /dev/ttyACM0
ESP_FLASH_ARGS ?= esp8266/build/flash_args
ESP_FLASH_EXTRA ?=
UART0_PORT   ?= /dev/ttyUSB0
BAUD         ?= 115200
# Optional override; empty retains the Kconfig default (10 ms).
SENSOR_POLL_MS ?=
SENSOR_POLL_ARG = $(if $(SENSOR_POLL_MS),-DCONFIG_APP_SENSOR_POLL_INTERVAL_MS=$(SENSOR_POLL_MS),)
OPENOCD      ?= openocd
OPENOCD_IFACE ?= interface/cmsis-dap.cfg
OPENOCD_TARGET ?= target/rp2350.cfg
OPENOCD_SPEED ?= 5000
PYTHON_BIN   ?= python3
HIL_HOST     ?= 127.0.0.1
HIL_REAL_PORT ?= 8023
HIL_SIM_PORT ?= 8123
HIL_SERIAL_PORT ?= /dev/ttyUSB0
HIL_SERIAL_BAUD ?= 115200
HIL_LOG_DIR ?= /tmp
HIL_DURATION ?= 300
HIL_TGF ?= 500
WIFI_HOST ?= 192.168.4.1
WIFI_PORT ?= 81
WIFI_TRANSPORT ?= ws
WIFI_DURATION ?= 300
WIFI_START ?= 0
WIFI_LOG_DIR ?= /tmp
SIM_PATH     ?= /home/$(USER)/Documents/roborace/simulation/sim.py
VERSION_FILE ?= src/version.h
PART         ?= patch
FW_CHANNEL_ARG ?= -DFW_CHANNEL=dev

.PHONY: build-stable build-stable-pico2w check-stable setup install-hooks build build-race build-bench build-usb build-hil \
	build-pico2w build-bench-pico2w build-usb-pico2w build-hil-pico2w flash-pico2w \
	flash flash-probe flash-stlink monitor monitor-uart0 monitor-probe clean test test-host test-ztest \
	esp-flash-rp hil-deps hil-real hil-sim hil-dual hil-smoke hil-endurance hil-motor wifi-run-log check-ui check-ui-dashboard check-ui-screens \
	version-show version-bump version-patch version-minor version-major

setup:
	./setup_zephyr.sh $(ZEPHYR_DIR)

install-hooks:
	git config core.hooksPath .githooks
	chmod +x .githooks/pre-commit

version-show:
	$(PYTHON_BIN) tools/bump_version.py --show $(VERSION_FILE)

version-bump:
	$(PYTHON_BIN) tools/bump_version.py --part $(PART) $(if $(VERSION),--set $(VERSION),) $(VERSION_FILE)

version-patch:
	$(MAKE) version-bump PART=patch

version-minor:
	$(MAKE) version-bump PART=minor

version-major:
	$(MAKE) version-bump PART=major

check-ui: check-ui-dashboard check-ui-screens

check-ui-dashboard:
	$(PYTHON_BIN) tools/sim_dashboard.py

check-ui-screens:
	$(PYTHON_BIN) tools/sim_dashboard.py --source src/screens

build: build-race

# Stable channel: only from a clean tree at an annotated fw/<FW_VERSION> tag
# whose message contains STABLE (see tools/check_stable.sh).
check-stable:
	sh tools/check_stable.sh

build-stable: check-stable
	$(MAKE) build-race FW_CHANNEL_ARG=-DFW_CHANNEL=stable

build-stable-pico2w: check-stable
	$(MAKE) build-race BOARD=$(BOARD_PICO2W) BUILD_DIR=$(BUILD_DIR_PICO2W) FW_CHANNEL_ARG=-DFW_CHANNEL=stable

build-race:
	source $(ZEPHYR_DIR)/.venv/bin/activate && \
	cd $(ZEPHYR_DIR) && \
	west build -b $(BOARD) -d $(BUILD_DIR) --pristine always $(SRC_DIR) -- -DRACE_BUILD=ON $(SENSOR_POLL_ARG) $(FW_CHANNEL_ARG)

# Bench builds carry the ESP flash bridge ($ESPFLASH/$ESPRST); race builds never.
build-bench:
	source $(ZEPHYR_DIR)/.venv/bin/activate && \
	cd $(ZEPHYR_DIR) && \
	west build -b $(BOARD) -d $(BENCH_BUILD_DIR) --pristine always $(SRC_DIR) -- -DRACE_BUILD=OFF -DCONFIG_APP_ESP_FLASH_BRIDGE=y $(SENSOR_POLL_ARG) $(FW_CHANNEL_ARG)

build-usb:
	source $(ZEPHYR_DIR)/.venv/bin/activate && \
	cd $(ZEPHYR_DIR) && \
	west build -b $(BOARD) -d $(BENCH_BUILD_DIR) --pristine always $(SRC_DIR) -- -DRACE_BUILD=OFF $(SENSOR_POLL_ARG) -DUSB_CONSOLE=ON $(FW_CHANNEL_ARG)

build-hil:
	source $(ZEPHYR_DIR)/.venv/bin/activate && \
	cd $(ZEPHYR_DIR) && \
	west build -b $(BOARD) -d $(BUILD_DIR) --pristine always $(SRC_DIR) -- -DHIL_NO_SENSORS=ON $(SENSOR_POLL_ARG) $(FW_CHANNEL_ARG)

# Same firmware on Raspberry Pi Pico 2W. Separate directories so a Pico 2
# image in ./build is not replaced. Onboard CYW43439 stays off.
build-pico2w:
	$(MAKE) build-race BOARD=$(BOARD_PICO2W) BUILD_DIR=$(BUILD_DIR_PICO2W)

build-bench-pico2w:
	$(MAKE) build-bench BOARD=$(BOARD_PICO2W) BENCH_BUILD_DIR=$(BENCH_BUILD_DIR_PICO2W)

build-usb-pico2w:
	$(MAKE) build-usb BOARD=$(BOARD_PICO2W) BENCH_BUILD_DIR=$(BENCH_BUILD_DIR_PICO2W)

build-hil-pico2w:
	$(MAKE) build-hil BOARD=$(BOARD_PICO2W) BUILD_DIR=$(BUILD_DIR_PICO2W)

flash:
	cp $(BUILD_DIR)/zephyr/zephyr.uf2 $(MOUNT_POINT)/

flash-pico2w:
	$(MAKE) flash BUILD_DIR=$(BUILD_DIR_PICO2W)

flash-probe:
	$(OPENOCD) -f $(OPENOCD_IFACE) -f $(OPENOCD_TARGET) \
	-c "adapter speed $(OPENOCD_SPEED)" \
	-c "program $(BUILD_DIR)/zephyr/zephyr.elf verify reset exit"

flash-stlink:
	$(OPENOCD) -f interface/stlink.cfg -f $(OPENOCD_TARGET) \
	-c "program $(BUILD_DIR)/zephyr/zephyr.elf verify reset exit"

monitor:
	minicom -D $(SERIAL_PORT) -b $(BAUD)

monitor-probe:
	minicom -D $(PROBE_UART) -b $(BAUD)

monitor-uart0:
	minicom -D $(UART0_PORT) -b $(BAUD)

# Flash the ESP8266 through the car's RP2350 (needs GP20/GP21 wires and a
# bench firmware; see docs/esp-flash-via-rp.md). Refuses /dev/ttyUSB0.
esp-flash-rp:
	$(PYTHON_BIN) tools/esp_flash_via_rp.py --port $(PROBE_UART) --flash-args $(ESP_FLASH_ARGS) $(ESP_FLASH_EXTRA)

test:
	$(MAKE) -C tests test

test-host:
	$(MAKE) -C tests test-host

test-ztest:
	$(MAKE) -C tests test-ztest

clean:
	rm -rf $(BUILD_DIR) $(BENCH_BUILD_DIR) $(BUILD_DIR_PICO2W) $(BENCH_BUILD_DIR_PICO2W)

hil-deps:
	$(PYTHON_BIN) -m pip install -r requirements-hil.txt

hil-real:
	PYTHON_BIN=$(PYTHON_BIN) LISTEN_HOST=$(HIL_HOST) LISTEN_PORT=$(HIL_REAL_PORT) \
	SERIAL_PORT=$(HIL_SERIAL_PORT) SERIAL_BAUD=$(HIL_SERIAL_BAUD) \
	bash tools/run_hil_real.sh

hil-sim:
	PYTHON_BIN=$(PYTHON_BIN) SIM_PY=$(SIM_PATH) LISTEN_HOST=$(HIL_HOST) \
	LISTEN_PORT=$(HIL_SIM_PORT) SIM_HOST=$(HIL_HOST) SIM_PORT=$(HIL_REAL_PORT) \
	bash tools/run_hil_sim.sh

hil-dual:
	PYTHON_BIN=$(PYTHON_BIN) SIM_PY=$(SIM_PATH) LISTEN_HOST=$(HIL_HOST) \
	REAL_PORT=$(HIL_REAL_PORT) SIM_LISTEN_PORT=$(HIL_SIM_PORT) \
	SERIAL_PORT=$(HIL_SERIAL_PORT) SERIAL_BAUD=$(HIL_SERIAL_BAUD) \
	SIM_HOST=$(HIL_HOST) SIM_PORT=$(HIL_REAL_PORT) \
	bash tools/run_hil_dual.sh

hil-smoke:
	$(PYTHON_BIN) tools/hil_runner.py --profile smoke \
		--serial-port $(PROBE_UART) --baud $(BAUD) \
		--raw-log $(HIL_LOG_DIR)/umbreon_hil_smoke.log \
		--summary $(HIL_LOG_DIR)/umbreon_hil_smoke.json \
		--max-speed 6.0 --settle-s 12

hil-endurance:
	$(PYTHON_BIN) tools/hil_runner.py --profile endurance \
		--serial-port $(PROBE_UART) --baud $(BAUD) \
		--duration $(HIL_DURATION) --set-battery --tgf $(HIL_TGF) \
		--raw-log $(HIL_LOG_DIR)/umbreon_hil_endurance.log \
		--summary $(HIL_LOG_DIR)/umbreon_hil_endurance.json \
		--max-speed 6.0

hil-motor:
	$(PYTHON_BIN) tools/hil_runner.py --profile motor --allow-motor \
		--serial-port $(PROBE_UART) --baud $(BAUD) \
		--tgf $(HIL_TGF) \
		--raw-log $(HIL_LOG_DIR)/umbreon_hil_motor.log \
		--summary $(HIL_LOG_DIR)/umbreon_hil_motor.json \
		--max-speed 6.0

wifi-run-log:
	$(PYTHON_BIN) tools/wifi_run_logger.py \
		--host $(WIFI_HOST) --port $(WIFI_PORT) --transport $(WIFI_TRANSPORT) \
		--duration $(WIFI_DURATION) \
		$(if $(filter 1 true yes,$(WIFI_START)),--start,) \
		--raw-log $(WIFI_LOG_DIR)/umbreon_wifi_run.log \
		--summary $(WIFI_LOG_DIR)/umbreon_wifi_run.json
