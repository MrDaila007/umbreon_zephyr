PROJECT_NAME := umbreon_esp_web

# ── SDK path ─────────────────────────────────────────────────────────────────
IDF_PATH     ?= $(HOME)/ESP8266_RTOS_SDK
IDF_PY       := python3 $(IDF_PATH)/tools/idf.py
TOOLCHAIN    := $(HOME)/.espressif/tools/xtensa-lx106-elf/esp-2020r3-49-gd5524c1-8.4.0/xtensa-lx106-elf/bin

export IDF_PATH
export PATH := $(TOOLCHAIN):$(PATH)

# ── Serial port ───────────────────────────────────────────────────────────────
PORT ?= /dev/ttyUSB0

.PHONY: ota test-tools test-web all flash monitor flash-monitor menuconfig size clean test test-clean

all:
	$(IDF_PY) build

flash:
	$(IDF_PY) -p $(PORT) flash

monitor:
	$(IDF_PY) -p $(PORT) monitor

flash-monitor:
	$(IDF_PY) -p $(PORT) flash monitor

menuconfig:
	$(IDF_PY) menuconfig

size:
	$(IDF_PY) size

clean:
	$(IDF_PY) fullclean

# ── WiFi OTA (see docs/ota.md) ───────────────────────────────────────────────
# Key: env UMBREON_OTA_KEY or OTA_KEY_FILE=<file>. Never passed on a command line.
OTA_HOST ?= 192.168.4.1
OTA_IMAGE ?= build/$(PROJECT_NAME).bin
ota:
	python3 tools/esp_ota.py $(OTA_IMAGE) --host $(OTA_HOST) $(if $(OTA_KEY_FILE),--key-file $(OTA_KEY_FILE),)

# ── Host-side unit tests (no hardware needed) ────────────────────────────────
test: test-web test-tools
	@cmake -B test/build test && cmake --build test/build && test/build/run_tests

# Web UI behaviour (JS embedded in main/web_ui.cpp) under node with a fake DOM
test-web:
	@node test/web_ui/test_web_ui.js

test-tools:
	@python3 -I test/test_esp_ota.py

test-clean:
	@rm -rf test/build
