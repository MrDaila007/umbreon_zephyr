#include "unity/unity.h"

/* ── test_base64.c ────────────────────────────────────────────────────────── */
extern void test_base64_empty_input(void);
extern void test_base64_one_byte(void);
extern void test_base64_two_bytes(void);
extern void test_base64_three_bytes(void);
extern void test_base64_standard_vectors(void);
extern void test_base64_binary_data(void);
extern void test_base64_overflow_returns_minus1(void);
extern void test_base64_exact_fit(void);

/* ── test_header_parser.c ─────────────────────────────────────────────────── */
extern void test_header_find_existing(void);
extern void test_header_find_websocket_key(void);
extern void test_header_case_insensitive(void);
extern void test_header_case_insensitive_mixed(void);
extern void test_header_not_found(void);
extern void test_header_host(void);
extern void test_header_version(void);
extern void test_header_small_output_buffer(void);
extern void test_header_trailing_spaces(void);
extern void test_header_empty_value(void);

/* ── test_led_logic.c ─────────────────────────────────────────────────────── */
extern void test_led_connecting_flashes(void);
extern void test_led_ready_blinks_slow(void);
extern void test_led_client_idle_blinks_fast(void);
extern void test_led_client_data_solid_on(void);
extern void test_led_idle_transitions_to_data_on_recent_rx(void);
extern void test_led_idle_stays_idle_on_old_rx(void);
extern void test_led_idle_boundary_exactly_at_timeout(void);
extern void test_led_idle_just_inside_timeout(void);

/* ── test_ws_frame.c ──────────────────────────────────────────────────────── */
extern void test_ws_frame_empty_payload(void);
extern void test_ws_frame_small_payload(void);
extern void test_ws_frame_max_small_payload(void);
extern void test_ws_frame_boundary_126(void);
extern void test_ws_frame_256_bytes(void);
extern void test_ws_frame_max_16bit(void);
extern void test_ws_frame_640_bytes(void);
extern void test_ws_frame_fin_bit_set(void);
extern void test_ws_frame_opcode_text(void);

/* ── test_bridge_cmd.c ────────────────────────────────────────────────── */
extern void test_bridge_stop_exact(void);
extern void test_bridge_stop_rejects_others(void);
extern void test_bridge_stop_line_terminates_partial_line(void);
extern void test_bridge_frame_appends_crlf(void);
extern void test_bridge_frame_strips_client_line_end(void);
extern void test_bridge_frame_rejects_embedded_line_break_and_nul(void);
extern void test_bridge_frame_rejects_empty(void);
extern void test_bridge_frame_capacity(void);
extern void test_bridge_cmd_size_matches_car_line_limit(void);
extern void test_ws_frame_build_small(void);
extern void test_ws_frame_build_extended(void);
extern void test_ws_send_classify(void);
extern void test_bridge_espver_exact(void);
extern void test_status_worst_case_fits_and_keeps_status_line(void);
extern void test_status_sta_normal(void);
extern void test_status_truncation_keeps_essential_lines(void);
extern void test_heap_suffix_format(void);
extern void test_heap_suffix_worst_case_fits(void);
extern void test_heap_suffix_too_small_buffer(void);
extern void test_bridge_version_fallback_label(void);
extern void test_bridge_version_is_semver(void);
extern void test_bridge_version_label_format(void);

extern void test_ota_parse_ok_with_sha(void);
extern void test_ota_parse_case_insensitive_and_trims(void);
extern void test_ota_parse_not_ota(void);
extern void test_ota_parse_incomplete(void);
extern void test_ota_parse_content_length_strict(void);
extern void test_ota_parse_missing_length_and_chunked(void);
extern void test_ota_parse_bad_sha_header(void);
extern void test_ota_parse_malformed_request_line(void);
extern void test_ota_parse_lf_only_terminator(void);
extern void test_ota_parse_honours_len_not_nul(void);
extern void test_ota_hex_decode(void);
extern void test_ota_check_length(void);
extern void test_ota_first_byte_and_sha_equal(void);
extern void test_boot_valid_runs_normally(void);
extern void test_boot_pending_counts_attempts_then_rolls_back(void);
extern void test_boot_pending_for_other_slot_is_stale(void);
extern void test_boot_unknown_state_is_valid(void);
extern void test_boot_pending_constructor(void);
extern void test_validate_ok_after_soak(void);
extern void test_validate_needs_both_wifi_and_http(void);
extern void test_validate_soak_restarts_when_condition_drops(void);
extern void test_validate_times_out(void);

extern void test_ota_parse_missing_sha_or_auth(void);
extern void test_ota_parse_bad_auth_header(void);
extern void test_sha256_ref_vector(void);
extern void test_hmac_known_vectors(void);
extern void test_auth_accepts_correct_hmac_only(void);
extern void test_auth_disabled_for_unusable_key(void);
extern void test_key_usable(void);
extern void test_gate_ok_and_order(void);
extern void test_gate_rejects_garbage_auth_before_any_state_change(void);
extern void test_lkg_rollback_needs_matching_record(void);
extern void test_rollback_switches_before_touching_the_record(void);
extern void test_rollback_refused_or_failed_switch_keeps_pending_without_loop(void);
extern void test_boot_rec_sane(void);
extern void test_stop_timer_asserts_immediately_then_every_period(void);
extern void test_gate_consumes_nonce_on_any_attempt_that_presents_it(void);
extern void test_gate_nonce_missing_expired_reused(void);
extern void test_hmac_over_nonce_and_digest_vector(void);
extern void test_nonce_only_one_outstanding(void);
extern void test_nonce_request_path(void);
extern void test_nonce_single_use_and_expiry(void);
extern void test_parse_nonce_header(void);
extern void test_aborted_upload_never_becomes_a_rollback_target(void);
extern void test_verdict_replayed_headers_with_a_different_body_is_rejected(void);
extern void test_heal_requires_the_soak_to_pass(void);
extern void test_lkg_parse_drops_bad_records(void);
extern void test_rec_parse_accepts_only_the_current_layout(void);
extern void test_retry_is_bounded_and_logging_rate_limited(void);
extern void test_every_boot_of_a_pending_image_is_counted_at_start(void);
extern void test_power_boot_is_refunded_only_after_staying_up(void);
extern void test_reset_classification(void);
extern void test_user_power_cycling_a_stable_pending_image_never_rolls_back(void);
extern void test_nonce_issue_is_rate_limited_but_still_replaces(void);
extern void test_exhausted_retries_restart_only_when_the_counter_persisted(void);
extern void test_refund_skipped_on_stay_paths_and_exhausted_attempts(void);
extern void test_ext_reset_with_intent_counts_and_is_not_refunded(void);
extern void test_intent_marker_rejects_garbage(void);
extern void test_timeout_restart_loop_reaches_rollback(void);
extern void test_bridge_otastate_exact(void);
void setUp(void) {}
void tearDown(void) {}

int main(void)
{
    UNITY_BEGIN();

    /* Base64 */
    RUN_TEST(test_base64_empty_input);
    RUN_TEST(test_base64_one_byte);
    RUN_TEST(test_base64_two_bytes);
    RUN_TEST(test_base64_three_bytes);
    RUN_TEST(test_base64_standard_vectors);
    RUN_TEST(test_base64_binary_data);
    RUN_TEST(test_base64_overflow_returns_minus1);
    RUN_TEST(test_base64_exact_fit);

    /* Header parser */
    RUN_TEST(test_header_find_existing);
    RUN_TEST(test_header_find_websocket_key);
    RUN_TEST(test_header_case_insensitive);
    RUN_TEST(test_header_case_insensitive_mixed);
    RUN_TEST(test_header_not_found);
    RUN_TEST(test_header_host);
    RUN_TEST(test_header_version);
    RUN_TEST(test_header_small_output_buffer);
    RUN_TEST(test_header_trailing_spaces);
    RUN_TEST(test_header_empty_value);

    /* LED state machine */
    RUN_TEST(test_led_connecting_flashes);
    RUN_TEST(test_led_ready_blinks_slow);
    RUN_TEST(test_led_client_idle_blinks_fast);
    RUN_TEST(test_led_client_data_solid_on);
    RUN_TEST(test_led_idle_transitions_to_data_on_recent_rx);
    RUN_TEST(test_led_idle_stays_idle_on_old_rx);
    RUN_TEST(test_led_idle_boundary_exactly_at_timeout);
    RUN_TEST(test_led_idle_just_inside_timeout);

    /* WS frame header */
    RUN_TEST(test_ws_frame_empty_payload);
    RUN_TEST(test_ws_frame_small_payload);
    RUN_TEST(test_ws_frame_max_small_payload);
    RUN_TEST(test_ws_frame_boundary_126);
    RUN_TEST(test_ws_frame_256_bytes);
    RUN_TEST(test_ws_frame_max_16bit);
    RUN_TEST(test_ws_frame_640_bytes);
    RUN_TEST(test_ws_frame_fin_bit_set);
    RUN_TEST(test_ws_frame_opcode_text);

    /* Bridge command path: $STOP priority, framing, WS send */
    RUN_TEST(test_bridge_stop_exact);
    RUN_TEST(test_bridge_stop_rejects_others);
    RUN_TEST(test_bridge_stop_line_terminates_partial_line);
    RUN_TEST(test_bridge_frame_appends_crlf);
    RUN_TEST(test_bridge_frame_strips_client_line_end);
    RUN_TEST(test_bridge_frame_rejects_embedded_line_break_and_nul);
    RUN_TEST(test_bridge_frame_rejects_empty);
    RUN_TEST(test_bridge_frame_capacity);
    RUN_TEST(test_bridge_cmd_size_matches_car_line_limit);
    RUN_TEST(test_ws_frame_build_small);
    RUN_TEST(test_ws_frame_build_extended);
    RUN_TEST(test_ws_send_classify);
    RUN_TEST(test_bridge_espver_exact);

    /* Bridge version label (UMB-68) */
    RUN_TEST(test_bridge_version_is_semver);
    RUN_TEST(test_bridge_version_label_format);
    RUN_TEST(test_status_worst_case_fits_and_keeps_status_line);
    RUN_TEST(test_status_sta_normal);
    RUN_TEST(test_status_truncation_keeps_essential_lines);
    RUN_TEST(test_heap_suffix_format);
    RUN_TEST(test_heap_suffix_worst_case_fits);
    RUN_TEST(test_heap_suffix_too_small_buffer);
    RUN_TEST(test_bridge_version_fallback_label);

    /* OTA (pure logic) */
    RUN_TEST(test_ota_parse_ok_with_sha);
    RUN_TEST(test_ota_parse_case_insensitive_and_trims);
    RUN_TEST(test_ota_parse_not_ota);
    RUN_TEST(test_ota_parse_incomplete);
    RUN_TEST(test_ota_parse_content_length_strict);
    RUN_TEST(test_ota_parse_missing_length_and_chunked);
    RUN_TEST(test_ota_parse_bad_sha_header);
    RUN_TEST(test_ota_parse_malformed_request_line);
    RUN_TEST(test_ota_parse_lf_only_terminator);
    RUN_TEST(test_ota_parse_honours_len_not_nul);
    RUN_TEST(test_ota_hex_decode);
    RUN_TEST(test_ota_check_length);
    RUN_TEST(test_ota_first_byte_and_sha_equal);
    RUN_TEST(test_boot_valid_runs_normally);
    RUN_TEST(test_boot_pending_counts_attempts_then_rolls_back);
    RUN_TEST(test_boot_pending_for_other_slot_is_stale);
    RUN_TEST(test_boot_unknown_state_is_valid);
    RUN_TEST(test_boot_pending_constructor);
    RUN_TEST(test_validate_ok_after_soak);
    RUN_TEST(test_validate_needs_both_wifi_and_http);
    RUN_TEST(test_validate_soak_restarts_when_condition_drops);
    RUN_TEST(test_validate_times_out);

    RUN_TEST(test_ota_parse_missing_sha_or_auth);
    RUN_TEST(test_ota_parse_bad_auth_header);
    RUN_TEST(test_sha256_ref_vector);
    RUN_TEST(test_hmac_known_vectors);
    RUN_TEST(test_auth_accepts_correct_hmac_only);
    RUN_TEST(test_auth_disabled_for_unusable_key);
    RUN_TEST(test_key_usable);
    RUN_TEST(test_gate_ok_and_order);
    RUN_TEST(test_gate_rejects_garbage_auth_before_any_state_change);
    RUN_TEST(test_lkg_rollback_needs_matching_record);
    RUN_TEST(test_rollback_switches_before_touching_the_record);
    RUN_TEST(test_rollback_refused_or_failed_switch_keeps_pending_without_loop);
    RUN_TEST(test_boot_rec_sane);
    RUN_TEST(test_stop_timer_asserts_immediately_then_every_period);
    RUN_TEST(test_gate_consumes_nonce_on_any_attempt_that_presents_it);
    RUN_TEST(test_gate_nonce_missing_expired_reused);
    RUN_TEST(test_hmac_over_nonce_and_digest_vector);
    RUN_TEST(test_nonce_only_one_outstanding);
    RUN_TEST(test_nonce_request_path);
    RUN_TEST(test_nonce_single_use_and_expiry);
    RUN_TEST(test_parse_nonce_header);
    RUN_TEST(test_aborted_upload_never_becomes_a_rollback_target);
    RUN_TEST(test_verdict_replayed_headers_with_a_different_body_is_rejected);
    RUN_TEST(test_heal_requires_the_soak_to_pass);
    RUN_TEST(test_lkg_parse_drops_bad_records);
    RUN_TEST(test_rec_parse_accepts_only_the_current_layout);
    RUN_TEST(test_retry_is_bounded_and_logging_rate_limited);
    RUN_TEST(test_every_boot_of_a_pending_image_is_counted_at_start);
    RUN_TEST(test_power_boot_is_refunded_only_after_staying_up);
    RUN_TEST(test_reset_classification);
    RUN_TEST(test_user_power_cycling_a_stable_pending_image_never_rolls_back);
    RUN_TEST(test_nonce_issue_is_rate_limited_but_still_replaces);
    RUN_TEST(test_exhausted_retries_restart_only_when_the_counter_persisted);
    RUN_TEST(test_refund_skipped_on_stay_paths_and_exhausted_attempts);
    RUN_TEST(test_ext_reset_with_intent_counts_and_is_not_refunded);
    RUN_TEST(test_intent_marker_rejects_garbage);
    RUN_TEST(test_timeout_restart_loop_reaches_rollback);
    RUN_TEST(test_bridge_otastate_exact);
    return UNITY_END();
}
