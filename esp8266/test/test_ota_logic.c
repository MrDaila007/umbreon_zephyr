#include "unity/unity.h"
#include "ota_logic.h"
#include <stdio.h>
#include <string.h>

#define SHA64 "00112233445566778899aabbccddeeff00112233445566778899AABBCCDDEEFF"

static ota_parse_result_t parse(const char *s, ota_request_t *r)
{
    memset(r, 0xAA, sizeof(*r));
    return ota_parse_request(s, strlen(s), r);
}

void test_ota_parse_ok_with_sha(void)
{
    ota_request_t r;
    const char *req = "POST /ota HTTP/1.1\r\nHost: 192.168.4.1\r\n"
                      "Content-Length: 523120\r\nX-SHA256: " SHA64 "\r\n\r\n\xE9xyz";
    TEST_ASSERT_EQUAL_INT(OTA_PARSE_OK, parse(req, &r));
    TEST_ASSERT_EQUAL_UINT32(523120, r.content_length);
    TEST_ASSERT_TRUE(r.has_sha);
    TEST_ASSERT_EQUAL_UINT8(0x00, r.sha[0]);
    TEST_ASSERT_EQUAL_UINT8(0xFF, r.sha[31]);
    TEST_ASSERT_EQUAL_UINT8(0xEE, r.sha[14]);
    TEST_ASSERT_EQUAL_size_t(strlen(req) - 4, r.body_offset);
    TEST_ASSERT_EQUAL_UINT8(0xE9, (uint8_t)req[r.body_offset]);
}

void test_ota_parse_ok_without_sha_case_insensitive(void)
{
    ota_request_t r;
    TEST_ASSERT_EQUAL_INT(OTA_PARSE_OK,
        parse("POST /ota HTTP/1.0\r\ncontent-length:  42 \r\n\r\n", &r));
    TEST_ASSERT_EQUAL_UINT32(42, r.content_length);
    TEST_ASSERT_FALSE(r.has_sha);
    TEST_ASSERT_EQUAL_size_t(strlen("POST /ota HTTP/1.0\r\ncontent-length:  42 \r\n\r\n"), r.body_offset);
}

void test_ota_parse_not_ota(void)
{
    ota_request_t r;
    TEST_ASSERT_EQUAL_INT(OTA_PARSE_NOT_OTA, parse("GET / HTTP/1.1\r\n\r\n", &r));
    TEST_ASSERT_EQUAL_INT(OTA_PARSE_NOT_OTA, parse("GET /ota HTTP/1.1\r\n\r\n", &r));
    TEST_ASSERT_EQUAL_INT(OTA_PARSE_NOT_OTA, parse("POST /otax HTTP/1.1\r\n\r\n", &r));
    TEST_ASSERT_EQUAL_INT(OTA_PARSE_NOT_OTA, parse("POST /other HTTP/1.1\r\n\r\n", &r));
    TEST_ASSERT_EQUAL_INT(OTA_PARSE_NOT_OTA, parse("", &r));
}

void test_ota_parse_incomplete(void)
{
    ota_request_t r;
    TEST_ASSERT_EQUAL_INT(OTA_PARSE_INCOMPLETE,
        parse("POST /ota HTTP/1.1\r\nContent-Length: 5\r\n", &r));
}

void test_ota_parse_content_length_strict(void)
{
    ota_request_t r;
    const char *bad[] = {
        "Content-Length: \r\n", "Content-Length: 12a\r\n", "Content-Length: -5\r\n",
        "Content-Length: +5\r\n", "Content-Length: 0x10\r\n", "Content-Length: 1 2\r\n",
        "Content-Length: 1000000000\r\n", "Content-Length: 99999999999999999999\r\n",
        "Content-Length: 4294967297\r\n", "Content-Length: 5\r\nContent-Length: 5\r\n",
    };
    for (size_t i = 0; i < sizeof(bad) / sizeof(bad[0]); i++) {
        char req[160];
        snprintf(req, sizeof(req), "POST /ota HTTP/1.1\r\n%s\r\n", bad[i]);
        TEST_ASSERT_EQUAL_INT_MESSAGE(OTA_PARSE_BAD_LENGTH, parse(req, &r), bad[i]);
    }
    /* maximum accepted value */
    TEST_ASSERT_EQUAL_INT(OTA_PARSE_OK,
        parse("POST /ota HTTP/1.1\r\nContent-Length: 999999999\r\n\r\n", &r));
    TEST_ASSERT_EQUAL_UINT32(999999999UL, r.content_length);
}

void test_ota_parse_missing_length_and_chunked(void)
{
    ota_request_t r;
    TEST_ASSERT_EQUAL_INT(OTA_PARSE_NO_LENGTH, parse("POST /ota HTTP/1.1\r\nHost: x\r\n\r\n", &r));
    TEST_ASSERT_EQUAL_INT(OTA_PARSE_NO_LENGTH,
        parse("POST /ota HTTP/1.1\r\nTransfer-Encoding: chunked\r\nContent-Length: 5\r\n\r\n", &r));
}

void test_ota_parse_bad_sha_header(void)
{
    ota_request_t r;
    const char *bad[] = {
        "X-SHA256: 00\r\n",                                  /* too short */
        "X-SHA256: " SHA64 "0\r\n",                          /* too long */
        "X-SHA256: zz112233445566778899aabbccddeeff00112233445566778899aabbccddeeff\r\n",
        "X-SHA256: " SHA64 "\r\nX-SHA256: " SHA64 "\r\n",    /* repeated */
    };
    for (size_t i = 0; i < sizeof(bad) / sizeof(bad[0]); i++) {
        char req[300];
        snprintf(req, sizeof(req), "POST /ota HTTP/1.1\r\nContent-Length: 9\r\n%s\r\n", bad[i]);
        TEST_ASSERT_EQUAL_INT_MESSAGE(OTA_PARSE_BAD_REQUEST, parse(req, &r), bad[i]);
    }
}

void test_ota_parse_malformed_request_line(void)
{
    ota_request_t r;
    TEST_ASSERT_EQUAL_INT(OTA_PARSE_BAD_REQUEST, parse("POST /ota\r\n\r\n", &r));
    TEST_ASSERT_EQUAL_INT(OTA_PARSE_BAD_REQUEST, parse("POST /ota FTP/1.1\r\n\r\n", &r));
    TEST_ASSERT_EQUAL_INT(OTA_PARSE_BAD_REQUEST,
        parse("POST /ota HTTP/1.1\r\nNoColonHere\r\n\r\n", &r));
}

void test_ota_parse_lf_only_terminator(void)
{
    ota_request_t r;
    TEST_ASSERT_EQUAL_INT(OTA_PARSE_OK, parse("POST /ota HTTP/1.1\nContent-Length: 7\n\n", &r));
    TEST_ASSERT_EQUAL_UINT32(7, r.content_length);
}

void test_ota_parse_honours_len_not_nul(void)
{
    ota_request_t r;
    const char req[] = "POST /ota HTTP/1.1\r\nContent-Length: 77\r\n\r\n\0\0Content-Length: 5\r\n\r\n";
    TEST_ASSERT_EQUAL_INT(OTA_PARSE_OK, ota_parse_request(req, sizeof(req) - 1, &r));
    TEST_ASSERT_EQUAL_UINT32(77, r.content_length);
}

void test_ota_hex_decode(void)
{
    uint8_t out[4];
    TEST_ASSERT_TRUE(ota_hex_decode("DEadBe01", 8, out, 4));
    TEST_ASSERT_EQUAL_UINT8(0xDE, out[0]);
    TEST_ASSERT_EQUAL_UINT8(0x01, out[3]);
    TEST_ASSERT_FALSE(ota_hex_decode("DEadBe0", 7, out, 4));
    TEST_ASSERT_FALSE(ota_hex_decode("DEadBe0g", 8, out, 4));
}

void test_ota_check_length(void)
{
    TEST_ASSERT_EQUAL_INT(OTA_LEN_EMPTY, ota_check_length(0, 0xF0000));
    TEST_ASSERT_EQUAL_INT(OTA_LEN_OK, ota_check_length(1, 0xF0000));
    TEST_ASSERT_EQUAL_INT(OTA_LEN_OK, ota_check_length(0xF0000, 0xF0000));
    TEST_ASSERT_EQUAL_INT(OTA_LEN_TOO_BIG, ota_check_length(0xF0001, 0xF0000));
}

void test_ota_first_byte_and_sha_equal(void)
{
    TEST_ASSERT_TRUE(ota_first_byte_ok(0xE9));
    TEST_ASSERT_FALSE(ota_first_byte_ok(0x00));
    TEST_ASSERT_FALSE(ota_first_byte_ok('<'));
    uint8_t a[32], b[32];
    memset(a, 7, 32); memset(b, 7, 32);
    TEST_ASSERT_TRUE(ota_sha_equal(a, b));
    b[31] ^= 1;
    TEST_ASSERT_FALSE(ota_sha_equal(a, b));
}

/* ── Boot state machine ── */

#define SLOT0 0x10000u
#define SLOT1 0x110000u

void test_boot_valid_runs_normally(void)
{
    ota_boot_rec_t in = ota_boot_valid(), out;
    TEST_ASSERT_EQUAL_INT(OTA_BOOT_RUN, ota_boot_decide(&in, SLOT0, true, 3, &out));
    TEST_ASSERT_EQUAL_UINT8(OTA_STATE_VALID, out.state);
    TEST_ASSERT_EQUAL_UINT8(0, out.attempts);
}

void test_boot_pending_counts_attempts_then_rolls_back(void)
{
    ota_boot_rec_t rec = ota_boot_pending(SLOT1), out;
    for (int i = 1; i <= 3; i++) {
        TEST_ASSERT_EQUAL_INT(OTA_BOOT_RUN_PENDING, ota_boot_decide(&rec, SLOT1, true, 3, &out));
        TEST_ASSERT_EQUAL_UINT8(OTA_STATE_PENDING, out.state);
        TEST_ASSERT_EQUAL_UINT8(i, out.attempts);
        TEST_ASSERT_EQUAL_UINT32(SLOT1, out.target_offset);
        rec = out;
    }
    /* fourth pending boot: attempts exhausted */
    TEST_ASSERT_EQUAL_INT(OTA_BOOT_ROLLBACK, ota_boot_decide(&rec, SLOT1, true, 3, &out));
    TEST_ASSERT_EQUAL_UINT8(OTA_STATE_VALID, out.state);
    TEST_ASSERT_EQUAL_UINT8(0, out.attempts);
}

void test_boot_rollback_impossible_keeps_running_without_overflow(void)
{
    ota_boot_rec_t rec = ota_boot_pending(SLOT1), out;
    rec.attempts = 3;
    for (int i = 0; i < 300; i++) {
        TEST_ASSERT_EQUAL_INT(OTA_BOOT_RUN_PENDING, ota_boot_decide(&rec, SLOT1, false, 3, &out));
        TEST_ASSERT_EQUAL_UINT8(3, out.attempts);
        rec = out;
    }
}

void test_boot_pending_for_other_slot_is_stale(void)
{
    /* e.g. a serial flash put an image in slot 0 while the record is for slot 1 */
    ota_boot_rec_t rec = ota_boot_pending(SLOT1), out;
    rec.attempts = 3;
    TEST_ASSERT_EQUAL_INT(OTA_BOOT_RUN, ota_boot_decide(&rec, SLOT0, true, 3, &out));
    TEST_ASSERT_EQUAL_UINT8(OTA_STATE_VALID, out.state);
    TEST_ASSERT_EQUAL_UINT8(0, out.attempts);
}

void test_boot_unknown_state_is_valid(void)
{
    ota_boot_rec_t rec = { .state = 0x7F, .attempts = 200, .target_offset = SLOT1 }, out;
    TEST_ASSERT_EQUAL_INT(OTA_BOOT_RUN, ota_boot_decide(&rec, SLOT1, true, 3, &out));
    TEST_ASSERT_EQUAL_UINT8(OTA_STATE_VALID, out.state);
}

void test_boot_pending_constructor(void)
{
    ota_boot_rec_t p = ota_boot_pending(SLOT1);
    TEST_ASSERT_EQUAL_UINT8(OTA_STATE_PENDING, p.state);
    TEST_ASSERT_EQUAL_UINT8(0, p.attempts);
    TEST_ASSERT_EQUAL_UINT32(SLOT1, p.target_offset);
}

/* ── Self-validation poll ── */

void test_validate_ok_after_soak(void)
{
    ota_validate_state_t st = {0};
    TEST_ASSERT_EQUAL_INT(OTA_VALIDATE_WAIT, ota_validate_poll(&st, true, true, 1000, 5000, 60000));
    TEST_ASSERT_EQUAL_INT(OTA_VALIDATE_WAIT, ota_validate_poll(&st, true, true, 5999, 5000, 60000));
    TEST_ASSERT_EQUAL_INT(OTA_VALIDATE_OK, ota_validate_poll(&st, true, true, 6000, 5000, 60000));
}

void test_validate_needs_both_wifi_and_http(void)
{
    ota_validate_state_t st = {0};
    TEST_ASSERT_EQUAL_INT(OTA_VALIDATE_WAIT, ota_validate_poll(&st, true, false, 0, 1000, 60000));
    TEST_ASSERT_EQUAL_INT(OTA_VALIDATE_WAIT, ota_validate_poll(&st, true, false, 30000, 1000, 60000));
    TEST_ASSERT_EQUAL_INT(OTA_VALIDATE_WAIT, ota_validate_poll(&st, false, true, 40000, 1000, 60000));
}

void test_validate_soak_restarts_when_condition_drops(void)
{
    ota_validate_state_t st = {0};
    ota_validate_poll(&st, true, true, 1000, 5000, 60000);
    ota_validate_poll(&st, true, false, 4000, 5000, 60000);  /* dropped */
    TEST_ASSERT_EQUAL_INT(OTA_VALIDATE_WAIT, ota_validate_poll(&st, true, true, 5000, 5000, 60000));
    TEST_ASSERT_EQUAL_INT(OTA_VALIDATE_WAIT, ota_validate_poll(&st, true, true, 9999, 5000, 60000));
    TEST_ASSERT_EQUAL_INT(OTA_VALIDATE_OK, ota_validate_poll(&st, true, true, 10000, 5000, 60000));
}

void test_validate_times_out(void)
{
    ota_validate_state_t st = {0};
    TEST_ASSERT_EQUAL_INT(OTA_VALIDATE_WAIT, ota_validate_poll(&st, false, false, 59999, 5000, 60000));
    TEST_ASSERT_EQUAL_INT(OTA_VALIDATE_TIMEOUT, ota_validate_poll(&st, false, false, 60000, 5000, 60000));
    /* conditions met but soak not finished when the deadline hits: still a timeout */
    ota_validate_state_t st2 = {0};
    ota_validate_poll(&st2, true, true, 58000, 5000, 60000);
    TEST_ASSERT_EQUAL_INT(OTA_VALIDATE_TIMEOUT, ota_validate_poll(&st2, true, true, 60000, 5000, 60000));
}
