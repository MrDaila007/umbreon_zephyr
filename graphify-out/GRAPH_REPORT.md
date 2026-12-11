# Graph Report - umbreon_zephyr-mono  (2026-12-11)

## Corpus Check
- 252 files · ~167,998 words
- Verdict: corpus is large enough that graph structure adds value.
- Unclassified: 30 file(s) not represented in the graph (top: (none) 17, .conf 5, .overlay 4)

## Summary
- 2182 nodes · 5565 edges · 111 communities (100 shown, 11 thin omitted)
- Extraction: 76% EXTRACTED · 24% INFERRED · 0% AMBIGUOUS · INFERRED: 1341 edges (avg confidence: 0.85)
- Token cost: 429,140 input · 0 output

## Community Hubs (Navigation)
- Black Box and Failsafe
- ToF Sensor Acquisition and Bus Recovery
- Unity Test Framework (ESP)
- Unit Test Suite
- Settings Storage and NVS Migration
- Tachometer and Speed PID Tests
- Test Guard ($TEST) Tests
- CI Build Workflow
- Settings Table Generator
- Control Commands and IMU
- Debug Trace ($D1/$EV)
- Maneuver Tests
- QR Code Generator
- Fault Injection
- Battery and WiFi Commands
- Manual Timeout and Back-off Stop
- WiFi Run Logger
- Simulator Dashboard
- Cloud CI Backup
- WiFi Command Tests
- Display HAL and Screens
- Control Loop
- HIL Bridge
- Car PID Control
- ESP8266 CI Workflow
- QR Code API
- Bench Fault Tests and Protocol Docs
- HIL Runner
- Usage-limit Hooks
- Zephyr Host Fakes
- control / wifi_cmd
- test_web_ui / harness
- http_server
- uart_driver / wifi_cipher
- test_guard / wifi_cmd
- car / pwm
- sim_dashboard
- display_hal / async_cmd
- failsafe
- coder-review-fixes / coder-sensor-acquis
- control-algorithm / ADR-002 Safety polic
- TODO / porting-notes
- test_vl53_driver / test_tests_guard
- Open questions / 2026-12-11
- wifi_manager
- test_tests_guard / test_wifi_cmd
- AGENTS / AGENTS.original
- vl53l0x_enhanced / vl53l0x
- vl53l0x_platform
- zephyr_stubs / test_common
- line_rx / test_line_rx
- test_bridge_cmd / bridge_cmd
- ws_handshake / test_bridge_cmd
- ws_server / mock_freertos
- self-hosted-ci / wifi-protocol
- wifi_cipher / umbreon_logo
- display / encoder
- test_wifi_cmd
- CMakeLists / pinout
- control-algorithm / 2026-12-11
- test_led_logic / led_logic
- setup_zephyr
- uart / wifi_cmd
- west
- test_header_parser / ws_handshake
- wifi_cmd / tests
- fake_zephyr / main
- screen_dashboard / version
- screen_wifi
- bump_version
- hardware / wifi-protocol
- test_base64 / ws_handshake
- test_ws_frame
- CODE_REVIEW_2026-09-07 / CODE_AUDIT
- 2026-04-29-u8g2-zephyr-oled-design / 202
- screen_settings
- buzzer / fake_zephyr
- tachometer / wifi_cmd
- CMakeLists / AGENTS
- CODE_AUDIT / coder-review-fixes
- architecture / AGENTS
- gen_umbreon_logo
- README
- sim_screens / umbreon_logo_source
- i2c_bus_recover / fault_inject
- fake_zephyr
- hil_bridge_integration_18ace084.plan / R
- LOGGING_AUDIT / AGENTS
- ADR-001 Documentation and working proces
- encoder / gpio
- 2026-05-27-wifi-status-dashboard
- 2026-06-03-imu-calibration-menu / 2026-0
- building / CMakeLists
- protocols / web-ui
- run_all_tests / unity
- uart
- testcase
- 2026-04-29-u8g2-zephyr-oled-design / 202 (98)
- AUDIT_REPORT / testing
- hardware / architecture
- module
- module (102)
- uart (103)
- test_wifi_status / test_wifi_cmd
- run_hil_dual
- run_hil_sim
- run_hil_real

## God Nodes (most connected - your core abstractions)
1. `k_mutex_lock()` - 72 edges
2. `k_mutex_unlock()` - 72 edges
3. `k_uptime_get()` - 69 edges
4. `wifi_cmd_send()` - 46 edges
5. `dispatch_command()` - 42 edges
6. `UnityPrint()` - 37 edges
7. `control_step()` - 35 edges
8. `UnityAddMsgIfSpecified()` - 31 edges
9. `UnityTestResultsFailBegin()` - 30 edges
10. `wifi_cmd_printf()` - 30 edges

## Surprising Connections (you probably didn't know these)
- `sensors_init()` --calls--> `vl53l0x_enh_set_progress_cb()`  [INFERRED]
  src/sensors.c → modules/vl53l0x_enhanced/drivers/sensor/vl53l0x/vl53l0x_enhanced.c
- `settings_save()` --calls--> `nvs_write()`  [INFERRED]
  src/settings.c → tests/test_settings.c
- `test_guard_begin()` --calls--> `k_sem_reset()`  [INFERRED]
  src/test_guard.c → tests/fakes/fake_zephyr.h
- `debug_uart_send()` --calls--> `uart_poll_out()`  [INFERRED]
  src/wifi_cmd.c → tests/fakes/zephyr/drivers/uart.h
- `wifi_cmd_send()` --calls--> `uart_irq_tx_enable()`  [INFERRED]
  src/wifi_cmd.c → tests/fakes/zephyr/drivers/uart.h

## Import Cycles
- None detected.

## Hyperedges (group relationships)
- **AGENTS.md mandatory policy sections** — agents_agent_behavior, agents_hw_safety, agents_security, agents_verification, agents_evidence_provenance [INFERRED 0.75]
- **Architecture decision records ADR-001..004** — docs_decisions_adr_001_documentation_and_working_process, docs_decisions_adr_002_safety_policy, docs_decisions_adr_003_launch_tuning_defaults, docs_decisions_adr_004_stuck_tof_i2c_bus_recovery [EXTRACTED 1.00]
- **Bench fail-safe verification: fault injection, black box, watchdog** — docs_bench_fault_tests, docs_wifi_protocol_fault_injection, docs_wifi_protocol_black_box, docs_decisions_adr_002_safety_policy_watchdog, docs_wifi_protocol_debug_event_log [INFERRED 0.85]
- **ToF I2C stuck-bus detection and recovery flow** — docs_decisions_adr_004_stuck_tof_i2c_bus_recovery_scan_abort, docs_decisions_adr_004_stuck_tof_i2c_bus_recovery_i2c_bus_recover_c, docs_decisions_adr_004_stuck_tof_i2c_bus_recovery_backoff, docs_hardware_vl53l0x_tof, docs_wifi_protocol_debug_event_log [INFERRED 0.85]
- **WiFi status strip data flow (ESP reply -> parser -> getters -> dashboard)** — docs_superpowers_specs_2026_05_27_wifi_status_dashboard_design_wifistatus_reply, docs_superpowers_plans_2026_05_27_wifi_status_dashboard_parse_wifi_status_line, docs_superpowers_plans_2026_05_27_wifi_status_dashboard_wifi_status_getters, docs_superpowers_plans_2026_05_27_wifi_status_dashboard_draw_wifi_strip [EXTRACTED 1.00]
- **IMU calibration flow (menu action, state machine, IMU calibrate, screen)** — docs_superpowers_specs_2026_06_03_imu_calibration_menu_design_scr_calibrating, docs_superpowers_plans_2026_06_03_imu_calibration_menu_process_calibration, docs_superpowers_plans_2026_06_03_imu_calibration_menu_imu_calibrate_accel, docs_superpowers_plans_2026_06_03_imu_calibration_menu_screen_calibrating_draw [EXTRACTED 1.00]
- **ESP8266 bridge core mechanisms (task graph, queues, $STOP priority, UART bridge)** — esp8266_docs_architecture_task_graph, esp8266_docs_architecture_queues, esp8266_docs_architecture_stop_priority, esp8266_docs_protocols_uart_line_bridge [INFERRED 0.85]
- **Settings, calibration and reset screen flow** — tools_sim_screens_menu_hierarchy, tools_sim_screens_gyro_calibration_flow, tools_sim_screens_reset_defaults_confirm [INFERRED 0.75]

## Communities (111 total, 11 thin omitted)

### Community 0 - "Black Box and Failsafe"
Cohesion: 0.05
Nodes (69): bbox_append(), bbox_boot(), bbox_count(), bbox_crc32(), bbox_fault_valid(), bbox_fmt_entry(), bbox_fmt_fault(), bbox_fmt_header() (+61 more)

### Community 1 - "ToF Sensor Acquisition and Bus Recovery"
Cohesion: 0.06
Nodes (71): wdt_feed_from_control(), i2c1_bus_recover(), abort_recovery_bus_dead(), acquire_once(), acquisition_delay_ms(), acquisition_thread(), bus_alive(), check_i2c_health() (+63 more)

### Community 2 - "Unity Test Framework (ESP)"
Cohesion: 0.11
Nodes (56): IsStringInBiggerString(), UnityAddMsgIfSpecified(), UnityAssertBits(), UnityAssertDoublesNotWithin(), UnityAssertDoubleSpecial(), UnityAssertDoublesWithin(), UnityAssertEqualIntArray(), UnityAssertEqualIntNumber() (+48 more)

### Community 3 - "Unit Test Suite"
Cohesion: 0.07
Nodes (66): cyc_delta_us(), extracted_get_accel_bias(), extracted_get_gyro_bias(), map_val(), speed_formula(), stuck_stall_detect(), tach_pulse_is_valid(), test_cipher_full_cycle() (+58 more)

### Community 4 - "Settings Storage and NVS Migration"
Cohesion: 0.09
Nodes (42): apply_nvs(), apply_nvs_v10(), apply_nvs_v11(), apply_nvs_v12(), compute_checksum(), compute_checksum_v10(), compute_checksum_v11(), compute_checksum_v12() (+34 more)

### Community 5 - "Tachometer and Speed PID Tests"
Cohesion: 0.11
Nodes (38): tach_isr(), advance_tick(), chatter_case(), count_ema_case(), i_us(), launch_dropout_case(), launch_emi_case(), launch_negative_integral_case() (+30 more)

### Community 6 - "Test Guard ($TEST) Tests"
Cohesion: 0.05
Nodes (15): car_pid_control(), car_write_esc_us(), car_write_servo_raw(), car_write_speed(), car_write_speed_ms(), car_write_steer(), failsafe_sleep_until(), mode_hook() (+7 more)

### Community 7 - "CI Build Workflow"
Cohesion: 0.06
Nodes (45): container, env, runs-on, steps, runs-on, steps, image, defaults (+37 more)

### Community 8 - "Settings Table Generator"
Cohesion: 0.09
Nodes (25): DefError, Group, _ident(), _js(), _line(), main(), _make_param(), _md() (+17 more)

### Community 9 - "Control Commands and IMU"
Cohesion: 0.12
Nodes (41): check_battery_cutoff(), control_cmd_start(), control_cmd_stop(), control_is_idle(), control_is_monitor(), control_request_recovery(), is_start_cancelled(), recover_sensors_while_stopped() (+33 more)

### Community 10 - "Debug Trace ($D1/$EV)"
Cohesion: 0.11
Nodes (32): car_pid_get_debug(), cycles_now(), cycles_to_us(), dbg_cmd(), dbg_ev(), dbg_level_get(), dbg_mnv(), dbg_mnv_name() (+24 more)

### Community 11 - "Maneuver Tests"
Cohesion: 0.05
Nodes (6): async_cmd_purge(), csv_lines(), failsafe_sleep_until(), refresh_during_poll(), wifi_cmd_printf(), wifi_cmd_send()

### Community 12 - "QR Code Generator"
Cohesion: 0.15
Nodes (38): addEccAndInterleave(), appendBitsToBuffer(), applyMask(), calcSegmentBitLength(), drawCodewords(), drawFormatBits(), drawLightFunctionModules(), fillRectangle() (+30 more)

### Community 13 - "Fault Injection"
Cohesion: 0.11
Nodes (23): fault_inject_active(), fault_inject_cmd(), fault_inject_control_tick(), fault_inject_imu_failed(), fault_inject_parse(), fault_inject_tach_frozen(), fault_inject_tof_dead(), parse_choice() (+15 more)

### Community 14 - "Battery and WiFi Commands"
Cohesion: 0.10
Nodes (31): battery_get_min_voltage(), battery_get_raw_voltage(), battery_get_voltage(), battery_thread(), car_get_esc_us(), cmd_parse_uint(), cmd_parse_uint_all(), control_is_running() (+23 more)

### Community 15 - "Manual Timeout and Back-off Stop"
Cohesion: 0.18
Nodes (37): manual_timeout_check(), timeout_thread(), arm(), backoff_stop_once(), blackbox_hook_cases(), clear_log(), countdown_cancel_sleep(), countdown_cases() (+29 more)

### Community 16 - "WiFi Run Logger"
Cohesion: 0.09
Nodes (15): analyze(), drain(), Link, main(), parse_args(), parse_csv(), parse_key_values(), Sample (+7 more)

### Community 17 - "Simulator Dashboard"
Cohesion: 0.10
Nodes (23): bat_pct(), discover_draw_functions(), draw_imu_scale(), draw_imu_value_inline(), draw_sensor_bars(), draw_separator(), draw_status_bar(), draw_wifi_strip() (+15 more)

### Community 18 - "Cloud CI Backup"
Cohesion: 0.08
Nodes (33): container, runs-on, steps, image, env, FORCE_JAVASCRIPT_ACTIONS_TO_NODE24, ZEPHYR_SDK_INSTALL_DIR, ZEPHYR_SDK_VERSION (+25 more)

### Community 19 - "WiFi Command Tests"
Cohesion: 0.06
Nodes (4): scanner(), async_cmd_queue_start(), k_poll(), sensors_i2c_scan_mask()

### Community 20 - "Display HAL and Screens"
Cohesion: 0.12
Nodes (8): draw_current_screen(), screen_actions_draw(), screen_boot_draw(), screen_calibrating_draw(), screen_confirm_draw(), screen_menu_draw(), screen_tests_draw(), screen_tests_running_draw()

### Community 21 - "Control Loop"
Cohesion: 0.19
Nodes (30): clamp_steer_cmd(), control_step(), control_taho_get_speed(), control_thread(), guarded_pid(), guarded_speed(), guarded_speed_ms(), guarded_steer() (+22 more)

### Community 22 - "HIL Bridge"
Cohesion: 0.13
Nodes (7): ClientHub, main(), run_dual(), run_real(), run_sim(), SerialEndpoint, TcpEndpoint

### Community 23 - "Car PID Control"
Cohesion: 0.23
Nodes (26): car_pid_control(), settings_get_copy(), taho_get_count(), taho_get_speed(), taho_reset(), taho_time_since_last_us(), test_pid_control(), test_sleep_ms() (+18 more)

### Community 24 - "ESP8266 CI Workflow"
Cohesion: 0.08
Nodes (26): runs-on, steps, defaults, run, env, FORCE_JAVASCRIPT_ACTIONS_TO_NODE24, jobs, build (+18 more)

### Community 25 - "QR Code API"
Cohesion: 0.07
Nodes (26): qrcodegen_Ecc, qrcodegen_Ecc_HIGH, qrcodegen_Ecc_LOW, qrcodegen_Ecc_MEDIUM, qrcodegen_Ecc_QUARTILE, qrcodegen_Mask, qrcodegen_Mask_0, qrcodegen_Mask_1 (+18 more)

### Community 26 - "Bench Fault Tests and Protocol Docs"
Cohesion: 0.11
Nodes (25): Bench Fault Tests, src/failsafe.c (failsafe_stop_stale_wdt), Fatal-error CPU fault test, Sensor degradation tests (ToF, IMU, tachometer), $TEST cancellation test (UMB-1), Watchdog hung-control-thread test, Run with 5 of 6 ToF sensors, auto-resume, 500 ms hardware watchdog fed only by control thread (+17 more)

### Community 27 - "HIL Runner"
Cohesion: 0.19
Nodes (18): Analysis, analyze_lines(), assert_analysis(), decode(), HilFailure, main(), parse_args(), parse_csv() (+10 more)

### Community 28 - "Usage-limit Hooks"
Cohesion: 0.16
Nodes (12): main(), newest_open(), deny(), hard_stop(), load_usage(), local_time(), main(), over() (+4 more)

### Community 29 - "Zephyr Host Fakes"
Cohesion: 0.10
Nodes (15): async_cmd_purge(), settings_init(), clamp_glitch_filter_us(), taho_init(), flash_area_close(), flash_area_open(), gpio_add_callback(), gpio_init_callback() (+7 more)

### Community 30 - "control / wifi_cmd"
Cohesion: 0.16
Nodes (23): bench_write(), control_bench_esc(), control_bench_servo(), control_bench_servo_cal(), control_cancel_start_request(), control_cmd_monitor(), control_is_countdown(), control_request_start() (+15 more)

### Community 31 - "test_web_ui / harness"
Cohesion: 0.11
Nodes (10): extractScript(), fs, load(), makeElement(), path, vm, assert, fs (+2 more)

### Community 33 - "uart_driver / wifi_cipher"
Cohesion: 0.16
Nodes (18): http_server_start(), led_task_start(), app_main(), dispatch_line(), drain_cmd_queue(), handle_line(), send_pending_stop(), uart_driver_init() (+10 more)

### Community 34 - "test_guard / wifi_cmd"
Cohesion: 0.19
Nodes (18): async_cmd_run_next(), control_try_begin_test(), test_guard_begin(), test_guard_cancel(), test_guard_end(), test_guard_epoch(), tests_run_boot_calibration(), tests_run_by_name() (+10 more)

### Community 35 - "car / pwm"
Cohesion: 0.17
Nodes (16): car_failsafe_neutral(), car_init(), car_pid_reset(), car_write_esc_us(), car_write_servo_raw(), car_write_speed(), car_write_speed_ms(), car_write_steer() (+8 more)

### Community 37 - "display_hal / async_cmd"
Cohesion: 0.16
Nodes (6): async_cmd_queue_start(), display_hal_error_count(), display_hal_init(), display_hal_is_present(), display_probe(), usb_console_init()

### Community 38 - "failsafe"
Cohesion: 0.12
Nodes (4): failsafe_prev_fault(), failsafe_reset_cause(), failsafe_reset_cause_name(), fatal_reboot()

### Community 39 - "coder-review-fixes / coder-sensor-acquis"
Cohesion: 0.13
Nodes (17): H-1 unsynchronized global cfg, Test targets: host, ztest, check-ui, Low-voltage cutoff inhibits starts, settings.c owns live config; atomic apply/edit under mutex, settings_validation.c shared parser/defaults/validation, September review: implemented contracts, Unverified on target (latency, stack, I2C recovery, NVS), wifi_status.c single receiver, mutex-protected struct (+9 more)

### Community 40 - "control-algorithm / ADR-002 Safety polic"
Cohesion: 0.13
Nodes (18): Control Algorithm, 25 Hz control loop (sense, decide, actuate, report), Manual drive mode with 500 ms timeout, Stuck detection and escape sequence, ToF acquisition thread (10 ms), Wrong-direction detection and recovery, Hardware safety working rules (wheels up, owner scope), ADR-002: Safety policy (+10 more)

### Community 41 - "TODO / porting-notes"
Cohesion: 0.12
Nodes (17): Thread architecture and inter-thread communication, 2S LiPo battery monitoring, SSD1306 OLED (u8g2), Porting Notes: Arduino to Zephyr, Arduino to Zephyr API translation, Concurrency model: single loop to Zephyr threads, Arduino to Zephyr source file mapping, Zephyr version migrations (v4.1 to v4.3 to v4.4) (+9 more)

### Community 42 - "test_vl53_driver / test_tests_guard"
Cohesion: 0.24
Nodes (16): vl53l0x_enh_set_progress_cb(), settings_save(), test_guard_commit_hooked(), api(), attr_set(), hook(), hook_between_steps_case(), hook_optional_case() (+8 more)

### Community 43 - "Open questions / 2026-12-11"
Cohesion: 0.19
Nodes (17): ADR-003: Launch tuning defaults MSP 1535, KOP 25, KOM 400, ADR-004: Stuck ToF I2C bus recovery, src/i2c_bus_recover.c (9-clock SCL recovery), i2c_recover_bus() is a no-op on RP2350 i2c_dw, Scan aborts after two consecutive slow bus faults, Step journal 2026-12-11, Step 1: bench check of FW 2.0.15 (UMB-34), Step 4: manual $DRV keeps mode state (UMB-43) (+9 more)

### Community 44 - "wifi_manager"
Cohesion: 0.13
Nodes (5): reconnect_timer_cb(), start_ap(), try_sta_connect(), wifi_event_handler(), wifi_manager_init()

### Community 45 - "test_tests_guard / test_wifi_cmd"
Cohesion: 0.29
Nodes (17): boot_calibration_abort(), boot_calibration_normal(), boot_calibration_stopped(), busy_and_names(), clear_log(), expect_cancelled(), logged(), main() (+9 more)

### Community 46 - "AGENTS / AGENTS.original"
Cohesion: 0.14
Nodes (16): Agent behavior: one skill then STOP, Debug Probe UART0 workflow, Evidence provenance tags VERIFIED/ASSUMED/UNKNOWN, Flash methods (UF2/CMSIS-DAP/ST-Link), HIL bridge make targets, Embedded and hardware safety rules, Build/flash/monitor commands (home-relative paths), HIL make targets (original) (+8 more)

### Community 47 - "vl53l0x_enhanced / vl53l0x"
Cohesion: 0.22
Nodes (9): apply_profile(), progress(), vl53l0x_enh_attr_set(), vl53l0x_enh_init(), vl53l0x_enh_restart(), vl53l0x_enh_sample_fetch(), vl53l0x_enh_set_progress_cb(), vl53l0x_enh_setup() (+1 more)

### Community 48 - "vl53l0x_platform"
Cohesion: 0.30
Nodes (12): VL53L0X_DEV, VL53L0X_Dev_t, VL53L0X_PollingDelay(), VL53L0X_RdByte(), VL53L0X_RdDWord(), VL53L0X_RdWord(), VL53L0X_ReadMulti(), VL53L0X_UpdateByte() (+4 more)

### Community 50 - "line_rx / test_line_rx"
Cohesion: 0.27
Nodes (11): end_line(), is_noise(), line_rx_feed(), line_rx_init(), line_rx_overrun(), feed(), feeds(), fill() (+3 more)

### Community 51 - "test_bridge_cmd / bridge_cmd"
Cohesion: 0.23
Nodes (11): bridge_cmd_frame(), bridge_cmd_is_stop(), trim_line_end(), test_bridge_cmd_size_matches_car_line_limit(), test_bridge_frame_appends_crlf(), test_bridge_frame_capacity(), test_bridge_frame_rejects_embedded_line_break_and_nul(), test_bridge_frame_rejects_empty() (+3 more)

### Community 52 - "ws_handshake / test_bridge_cmd"
Cohesion: 0.18
Nodes (11): recv_exact(), recv_http_headers(), send_rest_blocking(), ws_build_text_frame(), ws_classify_send(), ws_do_handshake(), ws_recv_frame(), ws_send_text() (+3 more)

### Community 53 - "ws_server / mock_freertos"
Cohesion: 0.32
Nodes (9): registry_init(), ws_add_client(), ws_broadcast(), ws_remove_client(), ws_server_task(), xQueueReceive(), xQueueSend(), xSemaphoreGive() (+1 more)

### Community 54 - "self-hosted-ci / wifi-protocol"
Cohesion: 0.18
Nodes (14): Debug console on UART0, ESP8266 WiFi bridge on UART1, Self-Hosted CI Runner on Proxmox VE, ESP8266 RTOS SDK on runner (umbreon_esp_web), GitHub Actions self-hosted runner, Optional HIL job (OpenOCD flash + UART smoke test), Proxmox LXC container for CI runner, ST-Link USB passthrough for HIL (+6 more)

### Community 56 - "display / encoder"
Cohesion: 0.35
Nodes (13): clamp_scroll(), display_thread_fn(), exec_action(), go_back(), go_screen(), handle_input(), param_get(), param_set() (+5 more)

### Community 57 - "test_wifi_cmd"
Cohesion: 0.36
Nodes (14): cfg_float_round_trip(), count(), feed(), feeds(), flush_tx(), framing_cases(), i2c_scan_cases(), isr_bytes() (+6 more)

### Community 58 - "CMakeLists / pinout"
Cohesion: 0.15
Nodes (13): ZEPHYR_EXTRA_MODULES: vl53l0x_enhanced, u8g2_zephyr, CONFIG_U8G2 guard + modules/u8g2 sources check, u8g2 Zephyr library (SSD1306 128x64), vl53l0x_enhanced Zephyr module, VL53L0X enhanced driver library, vl53l0x_platform.c Zephyr I2C bridge, ST HAL vl53l0x API sources (hal_st module), GPIO assignment table (+5 more)

### Community 59 - "control-algorithm / 2026-12-11"
Cohesion: 0.18
Nodes (13): Pulse-interval (instant) tachometer speed for PID, Launch windup cap (UMB-40), PID speed controller, Speed selection (SPD1/SPD2, slew SLW), Start kick (KOP/KOM), First tachometer pulse delay (94 mm per pulse), Launch overshoot at low speed targets (UMB-40), Optical tachometer (GP13) (+5 more)

### Community 60 - "test_led_logic / led_logic"
Cohesion: 0.24
Nodes (11): led_compute_level(), led_task(), xTaskGetTickCount(), test_led_client_data_solid_on(), test_led_client_idle_blinks_fast(), test_led_connecting_flashes(), test_led_idle_boundary_exactly_at_timeout(), test_led_idle_just_inside_timeout() (+3 more)

### Community 61 - "setup_zephyr"
Cohesion: 0.40
Nodes (11): apply_patch(), apply_patches(), error(), info(), init_workspace(), install_app_deps(), install_sdk(), install_system_deps() (+3 more)

### Community 62 - "uart / wifi_cmd"
Cohesion: 0.22
Nodes (12): uart_isr(), uart_fifo_fill(), uart_fifo_read(), uart_irq_callback_set(), uart_irq_rx_enable(), uart_irq_rx_ready(), uart_irq_tx_disable(), uart_irq_tx_enable() (+4 more)

### Community 63 - "west"
Cohesion: 0.15
Nodes (12): manifest, projects, remotes, self, import, name, path, remote (+4 more)

### Community 64 - "test_header_parser / ws_handshake"
Cohesion: 0.30
Nodes (11): get_header_value(), test_header_case_insensitive(), test_header_case_insensitive_mixed(), test_header_empty_value(), test_header_find_existing(), test_header_find_websocket_key(), test_header_host(), test_header_not_found() (+3 more)

### Community 65 - "wifi_cmd / tests"
Cohesion: 0.20
Nodes (12): async_cmd_request_test(), control_is_busy(), control_is_ready(), display_notify_test_state(), test_guard_active(), find_test(), tests_is_active(), tests_name_valid() (+4 more)

### Community 66 - "fake_zephyr / main"
Cohesion: 0.41
Nodes (12): battery_init(), buzzer_init(), control_init(), display_init(), encoder_init(), blink_led(), main(), wifi_cmd_init() (+4 more)

### Community 67 - "screen_dashboard / version"
Cohesion: 0.27
Nodes (8): bat_pct(), draw_imu_scale(), draw_imu_value_inline(), draw_sensor_bars(), draw_status_bar(), draw_wifi_strip(), rssi_to_bars(), screen_dashboard_draw()

### Community 68 - "screen_wifi"
Cohesion: 0.35
Nodes (11): build_web_url(), build_wifi_payload(), draw_qr_label(), draw_qr_payload(), draw_status_page(), draw_title(), draw_web_qr_page(), draw_wifi_qr_page() (+3 more)

### Community 69 - "bump_version"
Cohesion: 0.29
Nodes (5): bumped(), find_version(), main(), parse_args(), validate_version()

### Community 70 - "hardware / wifi-protocol"
Cohesion: 0.24
Nodes (11): Wall-following steering, Hardware Reference, MPU-6050 IMU (gyro Z), Piezo buzzer (GP18), GPIO pin map, RP2350A MCU (Pico 2 / Pico 2W), Servo (steering) and ESC (motor) PWM, 6x VL53L0X ToF sensors on I2C1 (+3 more)

### Community 71 - "test_base64 / ws_handshake"
Cohesion: 0.31
Nodes (9): base64_encode(), test_base64_binary_data(), test_base64_empty_input(), test_base64_exact_fit(), test_base64_one_byte(), test_base64_overflow_returns_minus1(), test_base64_standard_vectors(), test_base64_three_bytes() (+1 more)

### Community 72 - "test_ws_frame"
Cohesion: 0.35
Nodes (10): test_ws_frame_256_bytes(), test_ws_frame_640_bytes(), test_ws_frame_boundary_126(), test_ws_frame_empty_payload(), test_ws_frame_fin_bit_set(), test_ws_frame_max_16bit(), test_ws_frame_max_small_payload(), test_ws_frame_opcode_text() (+2 more)

### Community 73 - "CODE_REVIEW_2026-09-07 / CODE_AUDIT"
Cohesion: 0.22
Nodes (10): C-3 blocking maneuvers in control loop, M-2 parse_set_pair range validation (FIXED), H-1 manual-drive comms loss keeps motor running, H-2 $SET skips sanitize (NaN/cross-field), LOW findings L-1..L-4, M-1 $RECOVER does not stop control loop, M-2 maneuver_start_long missing mnv_deadline, M-3 sensors_poll() reentered from 3 threads (+2 more)

### Community 74 - "2026-04-29-u8g2-zephyr-oled-design / 202"
Cohesion: 0.20
Nodes (10): WiFi Status Strip implementation plan, u8g2 I2C HAL callbacks (byte_zephyr_hw_i2c, gpio_and_delay), i2c0_mutex shared by display and IMU/control threads, u8g2 Zephyr OLED UI design spec, u8g2 display library (replaces Zephyr CFB), modules/u8g2_zephyr out-of-tree Zephyr module, RSSI to signal bars mapping, WiFi Status Strip design spec (+2 more)

### Community 75 - "screen_settings"
Cohesion: 0.24
Nodes (6): param_fmt(), screen_edit_draw(), draw_list(), params_item_fn(), screen_settings_groups_draw(), screen_settings_list_draw()

### Community 76 - "buzzer / fake_zephyr"
Cohesion: 0.31
Nodes (7): buzzer_beep(), buzzer_play(), buzzer_set(), buzzer_thread(), note(), tone_blocking(), k_msgq_get()

### Community 77 - "tachometer / wifi_cmd"
Cohesion: 0.38
Nodes (9): cyc_delta_us(), instant_speed(), pulse_speed(), taho_get_instant_speed(), taho_peek_control_speed(), taho_peek_instant_speed(), taho_peek_pid_speed(), taho_peek_speed() (+1 more)

### Community 78 - "CMakeLists / AGENTS"
Cohesion: 0.25
Nodes (9): Build targets (race/bench/usb/hil/pico2w), app target sources (src/*.c, screens), fault_inject.c conditional on CONFIG_APP_FAULT_INJECTION, HIL_NO_SENSORS option -> hil_no_sensors.overlay, RACE_BUILD option -> race.conf, Root CMakeLists.txt (umbreon_zephyr app), USB_CONSOLE option, version_git.h generated (git hash, dirty flag, build label) (+1 more)

### Community 79 - "CODE_AUDIT / coder-review-fixes"
Cohesion: 0.28
Nodes (9): Full code audit 2026-03-25, C-1 k_cycle_get_32 overflow in IMU (FIXED), C-2 k_cycle_get_32 overflow in tachometer (FIXED), C-4 track_learn uint16 lap_dist_cm overflow, H-2/H-3 PID clamp and feedforward forward-only, H-4 tachometer masks acceleration, M-4 watchdog does not cover init (FIXED), Stack and heap budget table (+1 more)

### Community 80 - "architecture / AGENTS"
Cohesion: 0.22
Nodes (8): ESP8266 repository guidelines (AGENTS.md), ESP8266 API reference, ESP8266 architecture doc, g_line_queue_ws and g_cmd_queue (non-blocking, drop on full), FreeRTOS task graph (uart, ws_server, http_server, led), WiFi state machine STA1 -> STA2 -> AP fallback, wifi_config.h credentials (git-ignored, from example), ESP8266 configuration doc (app_config.h)

### Community 82 - "gen_umbreon_logo"
Cohesion: 0.28
Nodes (3): main(), mono_to_xbm(), pixel_on()

### Community 83 - "README"
Cohesion: 0.28
Nodes (9): HIL bring-up (bare controller), HIL health tests (smoke/endurance/motor), Umbreon Zephyr README, shared/settings_params.def single-source settings, setup_zephyr.sh one-command setup, Source files table, CSV telemetry stream ~25 Hz, Firmware version + git hash, install-hooks (+1 more)

### Community 84 - "sim_screens / umbreon_logo_source"
Cohesion: 0.22
Nodes (9): UMBREON logo (source, yellow pixel wordmark), UMBREON logo preview (white monochrome), WiFi mode footer (No WiFi / STA -65 dBm / AP mode), Simulator screen gallery (boot, menus, calibration, settings, tests, WiFi), Diagnostic tests screen (Lidar Scan, Servo Sweep, Tachometer, ESC Test), Gyro calibration flow (countdown then Done with bias), Main menu and settings hierarchy, Reset defaults confirmation (Yes/No) (+1 more)

### Community 85 - "i2c_bus_recover / fault_inject"
Cohesion: 0.39
Nodes (7): fault_inject_hang(), bit_bang_recover(), scl_release(), scl_set(), sda_is_high(), sda_set(), k_busy_wait()

### Community 86 - "fake_zephyr"
Cohesion: 0.28
Nodes (3): gpio_pin_configure(), gpio_pin_get_raw(), gpio_pin_set_raw()

### Community 87 - "hil_bridge_integration_18ace084.plan / R"
Cohesion: 0.29
Nodes (7): hil_bridge.py (real/sim/dual TCP bridge), Bridge modes real / sim / dual, HIL Bridge Integration plan, run_hil_real/sim/dual.sh scripts, HIL smoke verification (PING/PONG, STATUS), HIL transport without WiFi (real/sim/dual), pyserial dependency for HIL bridge

### Community 88 - "LOGGING_AUDIT / AGENTS"
Cohesion: 0.32
Nodes (6): Threads: control, wifi_cmd, battery, main, Logging audit: runtime impact, Blocking wifi_cmd_printf telemetry ~6ms of 40ms cycle, Thread architecture table, Zephyr LOG_* safe (init/error only), Threads table (control/display/wifi_cmd/battery)

### Community 89 - "ADR-001 Documentation and working proces"
Cohesion: 0.32
Nodes (7): ADR-001: Documentation and working process, graphify project knowledge graph, Obsidian vault in docs/ with step journal, Orchestrated development (Sonnet implements, Haiku+Sonnet review), Umbreon Vault Home (MOC), Umbreon autonomous RoboRace car (RP2350 + Zephyr v4.4), Step 9: knowledge base set up

### Community 90 - "encoder / gpio"
Cohesion: 0.36
Nodes (4): encoder_thread(), process_ab_state(), process_button_state(), read_ab_state()

### Community 91 - "2026-05-27-wifi-status-dashboard"
Cohesion: 0.33
Nodes (6): draw_wifi_strip(), Host unit tests for WiFi parser and rssi_to_bars (copy-of-function pattern), parse_wifi_status_line(), rssi_to_bars(), wifi_cmd_thread 10s k_poll re-poll of #WIFISTATUS, wifi_status getters (is_ready/is_ap/get_rssi)

### Community 92 - "2026-06-03-imu-calibration-menu / 2026-0"
Cohesion: 0.29
Nodes (6): enum cal_phase (COUNTDOWN/RUNNING/DONE), imu_get_gyro_bias / imu_get_accel_bias, imu_calibrate_accel(), process_calibration() state machine, screen_calibrating_draw(), SCR_CALIBRATING screen

### Community 93 - "building / CMakeLists"
Cohesion: 0.29
Nodes (7): esp8266 top-level CMakeLists (project umbreon_esp_web), ESP8266 building doc, ESP8266 RTOS SDK and Xtensa toolchain, Self-hosted CI runner for ESP8266 build, esp8266 main component CMakeLists, umbreon_esp_web README, ESP8266 WiFi-to-Serial bridge (umbreon_esp_web)

### Community 94 - "protocols / web-ui"
Cohesion: 0.38
Nodes (7): ESP8266 bridge protocols doc, HTTP server on port 80 serving single-page UI, WebSocket server on port 81 (RFC 6455, 4 clients), Car command set documented in docs/wifi-protocol.md, ESP8266 web UI doc, Manual drive with safety lock and anti-collision ($DRV), shared/settings_params.def generates web UI settings block

### Community 95 - "run_all_tests / unity"
Cohesion: 0.33
Nodes (3): setUp(), tearDown(), UnityDefaultTestRun()

### Community 96 - "uart"
Cohesion: 0.29
Nodes (7): fake_uart, rx, rx_len, rx_pos, tx, tx_irq, tx_len

### Community 97 - "testcase"
Cohesion: 0.29
Nodes (6): common, tags, tests, umbreon.unit, integration_platforms, platform_allow

### Community 98 - "2026-04-29-u8g2-zephyr-oled-design / 202 (98)"
Cohesion: 0.33
Nodes (6): IMU Calibration Menu implementation plan, Approved dashboard layout (status bar, sensor bars, IMU scale), Screen module interface (read-only renderers over ui_state), Dashboard layout 128x64 with WiFi strip at y=57..63, IMU Calibration Menu design spec, Servo calibration wizard ($SRVCAL)

### Community 99 - "AUDIT_REPORT / testing"
Cohesion: 0.33
Nodes (6): ESP8266 code audit report (2026-03-25), Finding S-2: no authentication on network services (accepted), Three-tier test strategy (host / mock / on-target), ESP8266 testing doc, Unity host-side unit tests (base64, header parser, LED logic, WS frame), esp8266 host-side Unity test CMakeLists

### Community 100 - "hardware / architecture"
Cohesion: 0.40
Nodes (5): $STOP priority path (g_stop_pending bypasses command queue), ESP8266 hardware doc (Wemos D1 Mini), Status LED states on GPIO2 (4 patterns), UART0 link to Pico (GP4/GP5, 115200 8N1), Transparent UART line bridge (car <-> WebSocket clients)

### Community 101 - "module"
Cohesion: 0.40
Nodes (4): build, cmake, kconfig, name

### Community 102 - "module (102)"
Cohesion: 0.40
Nodes (4): build, cmake, kconfig, name

### Community 103 - "uart (103)"
Cohesion: 0.40
Nodes (5): k_poll_event, mode, obj, state, type

### Community 104 - "test_wifi_status / test_wifi_cmd"
Cohesion: 0.60
Nodes (4): wifi_status_update(), main(), reader(), writer()

## Ambiguous Edges - Review These
- `i2c_recover_bus() is a no-op on RP2350 i2c_dw` → `Port motivation: persistent I2C hangs under Arduino`  [AMBIGUOUS]
  docs/porting-notes.md · relation: conceptually_related_to

## Knowledge Gaps
- **108 isolated node(s):** `qrcodegen_Ecc_LOW`, `qrcodegen_Ecc_MEDIUM`, `qrcodegen_Ecc_QUARTILE`, `qrcodegen_Ecc_HIGH`, `qrcodegen_Mask_AUTO` (+103 more)
  These have ≤1 connection - possible missing edges or undocumented components. (Counts symbols only; 483 node(s) total have ≤1 connection when file, concept and rationale nodes are included.)
- **11 thin communities (<3 nodes) omitted from report** — run `graphify query` to explore isolated nodes.

## Suggested Questions
_Questions this graph is uniquely positioned to answer:_

- **Why does `k_uptime_get()` connect `Control Loop` to `Black Box and Failsafe`, `ToF Sensor Acquisition and Bus Recovery`, `fake_zephyr / main`, `display_hal / async_cmd`, `Test Guard ($TEST) Tests`, `Control Commands and IMU`, `Debug Trace ($D1/$EV)`, `Maneuver Tests`, `buzzer / fake_zephyr`, `test_tests_guard / test_wifi_cmd`, `Battery and WiFi Commands`, `Manual Timeout and Back-off Stop`, `Display HAL and Screens`, `Car PID Control`, `display / encoder`, `encoder / gpio`, `Zephyr Host Fakes`, `control / wifi_cmd`?**
  _High betweenness centrality (0.027) - this node is a cross-community bridge._
- **Are the 71 inferred relationships involving `k_mutex_lock()` (e.g. with `bench_write()` and `check_battery_cutoff()`) actually correct?**
  _`k_mutex_lock()` has 71 INFERRED edges - model-reasoned connections that need verification._
- **What connects `qrcodegen_Ecc_LOW`, `qrcodegen_Ecc_MEDIUM`, `qrcodegen_Ecc_QUARTILE` to the rest of the system?**
  _108 weakly-connected nodes found - possible documentation gaps or missing edges._
- **Should `Black Box and Failsafe` be split into smaller, more focused modules?**
  _Cohesion score 0.05132788559754852 - nodes in this community are weakly interconnected._
- **Why does `Display` connect `sim_dashboard` to `Simulator Dashboard`?**
  _High betweenness centrality (0.015) - this node is a cross-community bridge._
- **Are the 71 inferred relationships involving `k_mutex_unlock()` (e.g. with `bench_write()` and `check_battery_cutoff()`) actually correct?**
  _`k_mutex_unlock()` has 71 INFERRED edges - model-reasoned connections that need verification._

### Low-confidence Hints
_AMBIGUOUS edges — the extractor was unsure. Verify before acting on these._

- **What is the exact relationship between `i2c_recover_bus() is a no-op on RP2350 i2c_dw` and `Port motivation: persistent I2C hangs under Arduino`?**
  _Edge tagged AMBIGUOUS (relation: conceptually_related_to) - confidence is low._