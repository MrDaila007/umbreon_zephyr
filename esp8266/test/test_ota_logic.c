#include "unity/unity.h"
#include "ota_logic.h"
#include "sha256_ref.h"
#include <stdio.h>
#include <string.h>

#define SHA64 "00112233445566778899aabbccddeeff00112233445566778899AABBCCDDEEFF"
#define AUTH64 "ffeeddccbbaa99887766554433221100ffeeddccbbaa99887766554433221100"
#define MAND "X-SHA256: " SHA64 "\r\nX-OTA-Auth: " AUTH64 "\r\n"

static ota_parse_result_t parse(const char *s, ota_request_t *r)
{
    memset(r, 0xAA, sizeof(*r));
    return ota_parse_request(s, strlen(s), r);
}

void test_ota_parse_ok_with_sha(void)
{
    ota_request_t r;
    const char *req = "POST /ota HTTP/1.1\r\nHost: 192.168.4.1\r\n"
                      "Content-Length: 523120\r\nX-SHA256: " SHA64 "\r\nx-ota-auth: " AUTH64 "\r\n\r\n\xE9xyz";
    TEST_ASSERT_EQUAL_INT(OTA_PARSE_OK, parse(req, &r));
    TEST_ASSERT_EQUAL_UINT32(523120, r.content_length);
    TEST_ASSERT_EQUAL_UINT8(0xFF, r.auth[0]);
    TEST_ASSERT_EQUAL_UINT8(0x00, r.auth[31]);
    TEST_ASSERT_EQUAL_UINT8(0x00, r.sha[0]);
    TEST_ASSERT_EQUAL_UINT8(0xFF, r.sha[31]);
    TEST_ASSERT_EQUAL_UINT8(0xEE, r.sha[14]);
    TEST_ASSERT_EQUAL_size_t(strlen(req) - 4, r.body_offset);
    TEST_ASSERT_EQUAL_UINT8(0xE9, (uint8_t)req[r.body_offset]);
}

void test_ota_parse_case_insensitive_and_trims(void)
{
    ota_request_t r;
    const char *req = "POST /ota HTTP/1.0\r\ncontent-length:  42 \r\n" MAND "\r\n";
    TEST_ASSERT_EQUAL_INT(OTA_PARSE_OK, parse(req, &r));
    TEST_ASSERT_EQUAL_UINT32(42, r.content_length);
    TEST_ASSERT_EQUAL_size_t(strlen(req), r.body_offset);
}

void test_ota_parse_missing_sha_or_auth(void)
{
    ota_request_t r;
    TEST_ASSERT_EQUAL_INT(OTA_PARSE_NO_SHA,
        parse("POST /ota HTTP/1.1\r\nContent-Length: 5\r\nX-OTA-Auth: " AUTH64 "\r\n\r\n", &r));
    TEST_ASSERT_EQUAL_INT(OTA_PARSE_NO_AUTH,
        parse("POST /ota HTTP/1.1\r\nContent-Length: 5\r\nX-SHA256: " SHA64 "\r\n\r\n", &r));
    TEST_ASSERT_EQUAL_INT(OTA_PARSE_NO_SHA, parse("POST /ota HTTP/1.1\r\nContent-Length: 5\r\n\r\n", &r));
}

void test_ota_parse_bad_auth_header(void)
{
    ota_request_t r;
    const char *bad[] = {
        "X-OTA-Auth: \r\n",
        "X-OTA-Auth: 00\r\n",                              /* short */
        "X-OTA-Auth: " AUTH64 "00\r\n",                    /* long */
        "X-OTA-Auth: zzeeddccbbaa99887766554433221100ffeeddccbbaa99887766554433221100\r\n", /* garbage */
        "X-OTA-Auth: " AUTH64 "\r\nX-OTA-Auth: " AUTH64 "\r\n", /* repeated */
    };
    for (size_t i = 0; i < sizeof(bad) / sizeof(bad[0]); i++) {
        char req[400];
        snprintf(req, sizeof(req), "POST /ota HTTP/1.1\r\nContent-Length: 9\r\nX-SHA256: " SHA64 "\r\n%s\r\n", bad[i]);
        TEST_ASSERT_EQUAL_INT_MESSAGE(OTA_PARSE_BAD_REQUEST, parse(req, &r), bad[i]);
    }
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
        char req[400];
        snprintf(req, sizeof(req), "POST /ota HTTP/1.1\r\n" MAND "%s\r\n", bad[i]);
        TEST_ASSERT_EQUAL_INT_MESSAGE(OTA_PARSE_BAD_LENGTH, parse(req, &r), bad[i]);
    }
    /* maximum accepted value */
    TEST_ASSERT_EQUAL_INT(OTA_PARSE_OK,
        parse("POST /ota HTTP/1.1\r\nContent-Length: 999999999\r\n" MAND "\r\n", &r));
    TEST_ASSERT_EQUAL_UINT32(999999999UL, r.content_length);
}

void test_ota_parse_missing_length_and_chunked(void)
{
    ota_request_t r;
    TEST_ASSERT_EQUAL_INT(OTA_PARSE_NO_LENGTH, parse("POST /ota HTTP/1.1\r\nHost: x\r\n" MAND "\r\n", &r));
    TEST_ASSERT_EQUAL_INT(OTA_PARSE_NO_LENGTH,
        parse("POST /ota HTTP/1.1\r\nTransfer-Encoding: chunked\r\nContent-Length: 5\r\n" MAND "\r\n", &r));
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
        snprintf(req, sizeof(req), "POST /ota HTTP/1.1\r\nContent-Length: 9\r\nX-OTA-Auth: " AUTH64 "\r\n%s\r\n", bad[i]);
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
    TEST_ASSERT_EQUAL_INT(OTA_PARSE_OK, parse("POST /ota HTTP/1.1\nContent-Length: 7\nX-SHA256: " SHA64 "\nX-OTA-Auth: " AUTH64 "\n\n", &r));
    TEST_ASSERT_EQUAL_UINT32(7, r.content_length);
}

void test_ota_parse_honours_len_not_nul(void)
{
    ota_request_t r;
    const char req[] = "POST /ota HTTP/1.1\r\nContent-Length: 77\r\n" MAND "\r\n\0\0Content-Length: 5\r\n\r\n";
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
    /* esp_ota_begin erases (len/4096+1)*4096: exactly the slot size already fails */
    TEST_ASSERT_EQUAL_INT(OTA_LEN_TOO_BIG, ota_check_length(0xF0000, 0xF0000));
    TEST_ASSERT_EQUAL_INT(OTA_LEN_OK, ota_check_length(0xEFFFF, 0xF0000));
    TEST_ASSERT_EQUAL_INT(OTA_LEN_OK, ota_check_length(0xEF000 - 1, 0xF0000));
    TEST_ASSERT_EQUAL_INT(OTA_LEN_TOO_BIG, ota_check_length(0xF0001, 0xF0000));
    TEST_ASSERT_EQUAL_INT(OTA_LEN_TOO_BIG, ota_check_length(0xFFFFFFFFu, 0xF0000));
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
    TEST_ASSERT_EQUAL_INT(OTA_BOOT_RUN, ota_boot_decide(&in, SLOT0, 3, &out));
    TEST_ASSERT_EQUAL_UINT8(OTA_STATE_VALID, out.state);
    TEST_ASSERT_EQUAL_UINT8(0, out.attempts);
}

void test_boot_pending_counts_attempts_then_rolls_back(void)
{
    ota_boot_rec_t rec = ota_boot_pending(SLOT1, 0, NULL), out;
    for (int i = 1; i <= 3; i++) {
        TEST_ASSERT_EQUAL_INT(OTA_BOOT_RUN_PENDING, ota_boot_decide(&rec, SLOT1, 3, &out));
        TEST_ASSERT_EQUAL_UINT8(OTA_STATE_PENDING, out.state);
        TEST_ASSERT_EQUAL_UINT8(i, out.attempts);
        TEST_ASSERT_EQUAL_UINT32(SLOT1, out.target_offset);
        rec = out;
    }
    /* fourth pending boot: attempts exhausted; the record is NOT touched here */
    TEST_ASSERT_EQUAL_INT(OTA_BOOT_ROLLBACK, ota_boot_decide(&rec, SLOT1, 3, &out));
    TEST_ASSERT_EQUAL_UINT8(OTA_STATE_PENDING, out.state);
    TEST_ASSERT_EQUAL_UINT8(3, out.attempts);
    TEST_ASSERT_EQUAL_UINT32(SLOT1, out.target_offset);
}

void test_every_boot_of_a_pending_image_is_counted_at_start(void)
{
    /* even after a power-type reset: a bad image that browns out the rail loops
     * through 3 counted boots and then rolls back */
    ota_boot_rec_t rec = ota_boot_pending(SLOT1, 0, NULL), out;
    for (int i = 1; i <= 3; i++) {
        TEST_ASSERT_EQUAL_INT(OTA_BOOT_RUN_PENDING, ota_boot_decide(&rec, SLOT1, 3, &out));
        TEST_ASSERT_EQUAL_UINT8(i, out.attempts);
        rec = out;                       /* no refund: it never stayed up 30 s */
    }
    TEST_ASSERT_EQUAL_INT(OTA_BOOT_ROLLBACK, ota_boot_decide(&rec, SLOT1, 3, &out));
}

void test_reset_classification(void)
{
    TEST_ASSERT_EQUAL_INT(OTA_RST_POWER, ota_classify_reset(OTA_RR_POWERON));
    TEST_ASSERT_EQUAL_INT(OTA_RST_POWER, ota_classify_reset(OTA_RR_EXT));
    TEST_ASSERT_EQUAL_INT(OTA_RST_POWER, ota_classify_reset(OTA_RR_BROWNOUT));
    TEST_ASSERT_EQUAL_INT(OTA_RST_OTHER, ota_classify_reset(OTA_RR_SW));
    TEST_ASSERT_EQUAL_INT(OTA_RST_OTHER, ota_classify_reset(OTA_RR_PANIC));
    TEST_ASSERT_EQUAL_INT(OTA_RST_OTHER, ota_classify_reset(OTA_RR_INT_WDT));
    TEST_ASSERT_EQUAL_INT(OTA_RST_OTHER, ota_classify_reset(OTA_RR_TASK_WDT));
    TEST_ASSERT_EQUAL_INT(OTA_RST_OTHER, ota_classify_reset(OTA_RR_WDT));
    TEST_ASSERT_EQUAL_INT(OTA_RST_OTHER, ota_classify_reset(OTA_RR_UNKNOWN));
    TEST_ASSERT_EQUAL_INT(OTA_RST_OTHER, ota_classify_reset(OTA_RR_DEEPSLEEP));
}

void test_power_boot_is_refunded_only_after_staying_up(void)
{
    TEST_ASSERT_FALSE(ota_refund_due(OTA_RST_POWER, 29999, 30000));   /* fast crash loop: no refund */
    TEST_ASSERT_TRUE(ota_refund_due(OTA_RST_POWER, 30000, 30000));
    TEST_ASSERT_TRUE(ota_refund_due(OTA_RST_POWER, 600000, 30000));
    TEST_ASSERT_FALSE(ota_refund_due(OTA_RST_OTHER, 600000, 30000));  /* a software/WDT reset never */
}

void test_user_power_cycling_a_stable_pending_image_never_rolls_back(void)
{
    /* each cycle: counted at start, refunded after 30 s of uptime, then the user
     * switches the car off. Ten cycles must leave the counter where it was. */
    ota_boot_rec_t rec = ota_boot_pending(SLOT1, 0, NULL), out;
    for (int i = 0; i < 10; i++) {
        TEST_ASSERT_EQUAL_INT(OTA_BOOT_RUN_PENDING, ota_boot_decide(&rec, SLOT1, 3, &out));
        TEST_ASSERT_TRUE(ota_refund_due(OTA_RST_POWER, 31000, 30000));
        rec = ota_boot_refund(&out);
        TEST_ASSERT_EQUAL_UINT8(0, rec.attempts);
    }
    /* saturating */
    TEST_ASSERT_EQUAL_UINT8(0, ota_boot_refund(&rec).attempts);
    /* a crash loop that never reaches 30 s rolls back after 3 boots */
    for (int i = 0; i < 3; i++) {
        TEST_ASSERT_EQUAL_INT(OTA_BOOT_RUN_PENDING, ota_boot_decide(&rec, SLOT1, 3, &out));
        rec = out;
    }
    TEST_ASSERT_EQUAL_INT(OTA_BOOT_ROLLBACK, ota_boot_decide(&rec, SLOT1, 3, &out));
}

void test_rollback_switches_before_touching_the_record(void)
{
    ota_boot_rec_t rec = ota_boot_pending(SLOT1, 77, NULL), out, after;
    rec.attempts = 3;
    TEST_ASSERT_EQUAL_INT(OTA_ROLLBACK_RESTART, ota_rollback_plan(&rec, true, true, 3, &out));
    /* record untouched: still PENDING for the slot being left */
    TEST_ASSERT_EQUAL_UINT8(OTA_STATE_PENDING, out.state);
    TEST_ASSERT_EQUAL_UINT32(SLOT1, out.target_offset);
    TEST_ASSERT_EQUAL_UINT8(3, out.attempts);
    /* next boot runs the other slot: the stale PENDING record means VALID */
    TEST_ASSERT_EQUAL_INT(OTA_BOOT_RUN, ota_boot_decide(&out, SLOT0, 3, &after));
    TEST_ASSERT_EQUAL_UINT8(OTA_STATE_VALID, after.state);
}

void test_rollback_refused_or_failed_switch_keeps_pending_without_loop(void)
{
    ota_boot_rec_t rec = ota_boot_pending(SLOT1, 77, NULL), out;
    rec.attempts = 3;
    TEST_ASSERT_EQUAL_INT(OTA_ROLLBACK_REFUSED_STAY, ota_rollback_plan(&rec, false, false, 3, &out));
    TEST_ASSERT_EQUAL_UINT8(OTA_STATE_PENDING, out.state);
    TEST_ASSERT_EQUAL_UINT8(3, out.attempts);
    TEST_ASSERT_EQUAL_INT(OTA_ROLLBACK_SWITCH_FAILED_STAY, ota_rollback_plan(&rec, true, false, 3, &out));
    TEST_ASSERT_EQUAL_UINT8(OTA_STATE_PENDING, out.state);
    TEST_ASSERT_EQUAL_UINT8(3, out.attempts);
    /* over-large counters are capped, never wrapped */
    rec.attempts = 200;
    TEST_ASSERT_EQUAL_INT(OTA_ROLLBACK_REFUSED_STAY, ota_rollback_plan(&rec, false, false, 3, &out));
    TEST_ASSERT_EQUAL_UINT8(3, out.attempts);
    /* and the next (counted) boot asks for a rollback again, never RUN/VALID */
    TEST_ASSERT_EQUAL_INT(OTA_BOOT_ROLLBACK, ota_boot_decide(&out, SLOT1, 3, &rec));
}

void test_boot_rec_sane(void)
{
    ota_boot_rec_t r = ota_boot_valid();
    TEST_ASSERT_TRUE(ota_boot_rec_sane(&r));
    r = ota_boot_pending(SLOT1, 0, NULL);
    TEST_ASSERT_TRUE(ota_boot_rec_sane(&r));
    r.state = 0x7F;
    TEST_ASSERT_FALSE(ota_boot_rec_sane(&r));
    r = ota_boot_pending(SLOT1, 0, NULL);
    r.attempts = 251;
    TEST_ASSERT_FALSE(ota_boot_rec_sane(&r));
}

void test_boot_pending_for_other_slot_is_stale(void)
{
    /* e.g. a serial flash put an image in slot 0 while the record is for slot 1 */
    ota_boot_rec_t rec = ota_boot_pending(SLOT1, 0, NULL), out;
    rec.attempts = 3;
    TEST_ASSERT_EQUAL_INT(OTA_BOOT_RUN, ota_boot_decide(&rec, SLOT0, 3, &out));
    TEST_ASSERT_EQUAL_UINT8(OTA_STATE_VALID, out.state);
    TEST_ASSERT_EQUAL_UINT8(0, out.attempts);
}

void test_boot_unknown_state_is_valid(void)
{
    ota_boot_rec_t rec = { .state = 0x7F, .attempts = 200, .target_offset = SLOT1 }, out;
    TEST_ASSERT_EQUAL_INT(OTA_BOOT_RUN, ota_boot_decide(&rec, SLOT1, 3, &out));
    TEST_ASSERT_EQUAL_UINT8(OTA_STATE_VALID, out.state);
}

void test_boot_pending_constructor(void)
{
    ota_boot_rec_t p = ota_boot_pending(SLOT1, 0, NULL);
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
    /* conditions met and soaking when the deadline hits: no timeout mid-soak */
    ota_validate_state_t st2 = {0};
    ota_validate_poll(&st2, true, true, 58000, 5000, 60000);
    TEST_ASSERT_EQUAL_INT(OTA_VALIDATE_WAIT, ota_validate_poll(&st2, true, true, 60000, 5000, 60000));
    TEST_ASSERT_EQUAL_INT(OTA_VALIDATE_OK, ota_validate_poll(&st2, true, true, 63000, 5000, 60000));
    /* a drop after the deadline times out at once */
    ota_validate_state_t st3 = {0};
    ota_validate_poll(&st3, true, true, 58000, 5000, 60000);
    TEST_ASSERT_EQUAL_INT(OTA_VALIDATE_TIMEOUT, ota_validate_poll(&st3, true, false, 61000, 5000, 60000));
}

/* ── Authentication ── */

static void hex32(const char *h, uint8_t *o) { TEST_ASSERT_TRUE(ota_hex_decode(h, 64, o, 32)); }

void test_sha256_ref_vector(void)
{
    uint8_t out[32], want[32];
    sha256_ref((const uint8_t *)"abc", 3, out);
    hex32("ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad", want);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(want, out, 32);
}

void test_hmac_known_vectors(void)
{
    uint8_t msg[32], out[32], want[32], longkey[100];
    for (int i = 0; i < 32; i++) msg[i] = (uint8_t)i;
    ota_hmac_sha256(sha256_ref, (const uint8_t *)"test-key-1234", 13, msg, 32, out);
    hex32("4cd8d50917ece72954e2f05d0425fe38a455648c1c3f510f7e7052bd29b706be", want);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(want, out, 32);
    memset(longkey, 0xaa, sizeof(longkey)); /* longer than the block size */
    ota_hmac_sha256(sha256_ref, longkey, sizeof(longkey), msg, 32, out);
    hex32("5ec3b680944108f0aaf49c58c01e54cf18af1617e2c17225b6264ab03591b211", want);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(want, out, 32);
}

static void test_nonce_bytes(uint8_t n[16]) { for (int i = 0; i < 16; i++) n[i] = (uint8_t)(100 + i); }

void test_hmac_over_nonce_and_digest_vector(void)
{
    uint8_t msg[48], out[32], want[32];
    test_nonce_bytes(msg);
    for (int i = 0; i < 32; i++) msg[16 + i] = (uint8_t)i;
    ota_hmac_sha256(sha256_ref, (const uint8_t *)"test-key-1234", 13, msg, 48, out);
    hex32("238d46cf158c2e3fa6aab2624b1d29e9433978bce1ed53ae51cec7342aa52752", want);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(want, out, 32);
    ota_hmac_sha256(sha256_ref, (const uint8_t *)"k", 1, msg, 65, out); /* too long */
    uint8_t zero[32] = { 0 };
    TEST_ASSERT_EQUAL_UINT8_ARRAY(zero, out, 32);
}

void test_auth_accepts_correct_hmac_only(void)
{
    uint8_t img[32], nonce[16], good[32], bad[32];
    for (int i = 0; i < 32; i++) img[i] = (uint8_t)i;
    test_nonce_bytes(nonce);
    hex32("238d46cf158c2e3fa6aab2624b1d29e9433978bce1ed53ae51cec7342aa52752", good);
    TEST_ASSERT_TRUE(ota_auth_ok(sha256_ref, "test-key-1234", nonce, img, good));
    memcpy(bad, good, 32); bad[31] ^= 1;
    TEST_ASSERT_FALSE(ota_auth_ok(sha256_ref, "test-key-1234", nonce, img, bad));
    memset(bad, 0, 32);
    TEST_ASSERT_FALSE(ota_auth_ok(sha256_ref, "test-key-1234", nonce, img, bad));
    TEST_ASSERT_FALSE(ota_auth_ok(sha256_ref, "other-key", nonce, img, good));      /* wrong key */
    img[0] ^= 1;
    TEST_ASSERT_FALSE(ota_auth_ok(sha256_ref, "test-key-1234", nonce, img, good));  /* different image */
    img[0] ^= 1;
    nonce[0] ^= 1;
    TEST_ASSERT_FALSE(ota_auth_ok(sha256_ref, "test-key-1234", nonce, img, good));  /* different nonce */
}

void test_auth_disabled_for_unusable_key(void)
{
    uint8_t img[32] = { 0 }, nonce[16] = { 0 }, auth[32], msg[48] = { 0 };
    /* even a correct HMAC for the placeholder/empty key must be refused */
    ota_hmac_sha256(sha256_ref, (const uint8_t *)OTA_KEY_PLACEHOLDER, strlen(OTA_KEY_PLACEHOLDER), msg, 48, auth);
    TEST_ASSERT_FALSE(ota_auth_ok(sha256_ref, OTA_KEY_PLACEHOLDER, nonce, img, auth));
    ota_hmac_sha256(sha256_ref, (const uint8_t *)"", 0, msg, 48, auth);
    TEST_ASSERT_FALSE(ota_auth_ok(sha256_ref, "", nonce, img, auth));
    TEST_ASSERT_FALSE(ota_auth_ok(sha256_ref, NULL, nonce, img, auth));
}

void test_key_usable(void)
{
    TEST_ASSERT_FALSE(ota_key_usable(NULL));
    TEST_ASSERT_FALSE(ota_key_usable(""));
    TEST_ASSERT_FALSE(ota_key_usable(OTA_KEY_PLACEHOLDER));
    TEST_ASSERT_TRUE(ota_key_usable(OTA_KEY_PLACEHOLDER "x"));
    TEST_ASSERT_TRUE(ota_key_usable("k"));
}

/* ── Nonce ── */

void test_nonce_single_use_and_expiry(void)
{
    ota_nonce_state_t st = { 0 };
    uint8_t n[16], other[16];
    test_nonce_bytes(n);
    memcpy(other, n, 16); other[15] ^= 1;
    TEST_ASSERT_FALSE(ota_nonce_consume(&st, n, 0));            /* none issued */
    ota_nonce_issue(&st, n, 1000);
    TEST_ASSERT_FALSE(ota_nonce_consume(&st, other, 1100));     /* wrong value ...  */
    TEST_ASSERT_TRUE(ota_nonce_consume(&st, n, 1200));          /* ... does not burn it */
    TEST_ASSERT_FALSE(ota_nonce_consume(&st, n, 1300));         /* reuse */
    ota_nonce_issue(&st, n, 5000);
    TEST_ASSERT_TRUE(ota_nonce_consume(&st, n, 5000 + OTA_NONCE_TTL_MS));  /* last valid ms */
    ota_nonce_issue(&st, n, 5000);
    TEST_ASSERT_FALSE(ota_nonce_consume(&st, n, 5000 + OTA_NONCE_TTL_MS + 1)); /* expired */
    TEST_ASSERT_FALSE(ota_nonce_consume(&st, n, 5001));         /* and consumed */
}

void test_nonce_only_one_outstanding(void)
{
    ota_nonce_state_t st = { 0 };
    uint8_t a[16], b[16];
    memset(a, 1, 16); memset(b, 2, 16);
    ota_nonce_issue(&st, a, 0);
    ota_nonce_issue(&st, b, 10);
    TEST_ASSERT_FALSE(ota_nonce_consume(&st, a, 20));
    TEST_ASSERT_TRUE(ota_nonce_consume(&st, b, 20));
}

void test_nonce_request_path(void)
{
    TEST_ASSERT_TRUE(ota_is_nonce_request("GET /ota/nonce HTTP/1.1\r\n", strlen("GET /ota/nonce HTTP/1.1\r\n")));
    TEST_ASSERT_TRUE(ota_is_nonce_request("GET /ota/nonce?x=1 HTTP/1.1", strlen("GET /ota/nonce?x=1 HTTP/1.1")));
    TEST_ASSERT_FALSE(ota_is_nonce_request("GET /ota/noncex HTTP/1.1", strlen("GET /ota/noncex HTTP/1.1")));
    TEST_ASSERT_FALSE(ota_is_nonce_request("GET /ota HTTP/1.1", strlen("GET /ota HTTP/1.1")));
    TEST_ASSERT_FALSE(ota_is_nonce_request("POST /ota/nonce HTTP/1.1", strlen("POST /ota/nonce HTTP/1.1")));
    TEST_ASSERT_FALSE(ota_is_nonce_request("GET /ota/non", strlen("GET /ota/non")));
}

void test_parse_nonce_header(void)
{
    ota_request_t r;
    const char *ok = "POST /ota HTTP/1.1\r\nContent-Length: 5\r\n" MAND
                     "X-OTA-Nonce: 000102030405060708090a0b0c0d0e0f\r\n\r\n";
    TEST_ASSERT_EQUAL_INT(OTA_PARSE_OK, parse(ok, &r));
    TEST_ASSERT_TRUE(r.has_nonce);
    TEST_ASSERT_EQUAL_UINT8(0x0f, r.nonce[15]);
    /* absent: the parser accepts, the gate rejects (403) */
    TEST_ASSERT_EQUAL_INT(OTA_PARSE_OK, parse("POST /ota HTTP/1.1\r\nContent-Length: 5\r\n" MAND "\r\n", &r));
    TEST_ASSERT_FALSE(r.has_nonce);
    const char *bad[] = { "X-OTA-Nonce: 00\r\n", "X-OTA-Nonce: zz0102030405060708090a0b0c0d0e0f\r\n",
        "X-OTA-Nonce: 000102030405060708090a0b0c0d0e0f00\r\n",
        "X-OTA-Nonce: 000102030405060708090a0b0c0d0e0f\r\nX-OTA-Nonce: 000102030405060708090a0b0c0d0e0f\r\n" };
    for (size_t i = 0; i < sizeof(bad) / sizeof(bad[0]); i++) {
        char req[400];
        snprintf(req, sizeof(req), "POST /ota HTTP/1.1\r\nContent-Length: 5\r\n" MAND "%s\r\n", bad[i]);
        TEST_ASSERT_EQUAL_INT_MESSAGE(OTA_PARSE_BAD_REQUEST, parse(req, &r), bad[i]);
    }
}

/* ── Upload gate and last-known-good ── */

static ota_nonce_state_t g_ns;
#define NOW 10000u

/* A client-side request for `body`: fresh nonce issued by the device, headers
 * built the way tools/esp_ota.py builds them. */
static void make_req(ota_request_t *rq, const char *key, const uint8_t *body, size_t n)
{
    uint8_t msg[48];
    memset(rq, 0, sizeof(*rq));
    test_nonce_bytes(rq->nonce);
    rq->has_nonce = true;
    ota_nonce_issue(&g_ns, rq->nonce, NOW);
    sha256_ref(body, n, rq->sha);
    memcpy(msg, rq->nonce, 16);
    memcpy(msg + 16, rq->sha, 32);
    ota_hmac_sha256(sha256_ref, (const uint8_t *)key, strlen(key), msg, 48, rq->auth);
}

static ota_gate_t gate(const char *key, ota_request_t *rq, uint32_t now, bool state_ok, bool pending, bool busy)
{
    return ota_upload_gate(sha256_ref, key, rq, &g_ns, now, state_ok, pending, busy);
}

void test_gate_ok_and_order(void)
{
    ota_request_t rq;
    make_req(&rq, "k1", (const uint8_t *)"image", 5);
    TEST_ASSERT_EQUAL_INT(OTA_GATE_OK, gate("k1", &rq, NOW + 5, true, false, false));

    make_req(&rq, "k1", (const uint8_t *)"image", 5);
    TEST_ASSERT_EQUAL_INT(OTA_GATE_DISABLED, gate(OTA_KEY_PLACEHOLDER, &rq, NOW, false, true, true));
    TEST_ASSERT_EQUAL_INT(OTA_GATE_STATE_BAD, gate("k1", &rq, NOW, false, true, true));
    TEST_ASSERT_EQUAL_INT(OTA_GATE_BAD_AUTH, gate("other", &rq, NOW, true, true, true));
    make_req(&rq, "k1", (const uint8_t *)"image", 5);
    TEST_ASSERT_EQUAL_INT(OTA_GATE_PENDING, gate("k1", &rq, NOW, true, true, true));
    make_req(&rq, "k1", (const uint8_t *)"image", 5);
    TEST_ASSERT_EQUAL_INT(OTA_GATE_BUSY, gate("k1", &rq, NOW, true, false, true));
}

void test_gate_rejects_garbage_auth_before_any_state_change(void)
{
    ota_request_t rq;
    make_req(&rq, "k1", (const uint8_t *)"image", 5);
    rq.auth[0] ^= 0x80;
    TEST_ASSERT_EQUAL_INT(OTA_GATE_BAD_AUTH, gate("k1", &rq, NOW, true, false, false));
    make_req(&rq, "k1", (const uint8_t *)"image", 5);
    memset(rq.auth, 0, 32);
    TEST_ASSERT_EQUAL_INT(OTA_GATE_BAD_AUTH, gate("k1", &rq, NOW, true, false, false));
}

void test_gate_nonce_missing_expired_reused(void)
{
    ota_request_t rq;
    make_req(&rq, "k1", (const uint8_t *)"image", 5);
    rq.has_nonce = false;
    TEST_ASSERT_EQUAL_INT(OTA_GATE_BAD_NONCE, gate("k1", &rq, NOW, true, false, false));

    make_req(&rq, "k1", (const uint8_t *)"image", 5);              /* expired */
    TEST_ASSERT_EQUAL_INT(OTA_GATE_BAD_NONCE, gate("k1", &rq, NOW + OTA_NONCE_TTL_MS + 1, true, false, false));

    make_req(&rq, "k1", (const uint8_t *)"image", 5);              /* reused: replay of a good upload */
    TEST_ASSERT_EQUAL_INT(OTA_GATE_OK, gate("k1", &rq, NOW + 1, true, false, false));
    TEST_ASSERT_EQUAL_INT(OTA_GATE_BAD_NONCE, gate("k1", &rq, NOW + 2, true, false, false));

    make_req(&rq, "k1", (const uint8_t *)"image", 5);              /* never issued / unknown value */
    rq.nonce[3] ^= 0xFF;
    TEST_ASSERT_EQUAL_INT(OTA_GATE_BAD_NONCE, gate("k1", &rq, NOW, true, false, false));
}

void test_gate_consumes_nonce_on_any_attempt_that_presents_it(void)
{
    ota_request_t rq;
    make_req(&rq, "k1", (const uint8_t *)"image", 5);
    TEST_ASSERT_EQUAL_INT(OTA_GATE_PENDING, gate("k1", &rq, NOW, true, true, false));
    TEST_ASSERT_EQUAL_INT(OTA_GATE_BAD_NONCE, gate("k1", &rq, NOW, true, false, false));
    make_req(&rq, "k1", (const uint8_t *)"image", 5);
    rq.auth[5] ^= 1;                                               /* bad auth also burns it */
    TEST_ASSERT_EQUAL_INT(OTA_GATE_BAD_AUTH, gate("k1", &rq, NOW, true, false, false));
    rq.auth[5] ^= 1;
    TEST_ASSERT_EQUAL_INT(OTA_GATE_BAD_NONCE, gate("k1", &rq, NOW, true, false, false));
}

void test_lkg_rollback_needs_matching_record(void)
{
    uint8_t good[32], other[32];
    memset(good, 1, 32); memset(other, 2, 32);
    ota_boot_rec_t pend = ota_boot_pending(SLOT0, 4000, good);
    ota_lkg_rec_t lkg = ota_lkg_from_pending(&pend);
    TEST_ASSERT_EQUAL_UINT32(SLOT0, lkg.offset);
    TEST_ASSERT_EQUAL_UINT32(4000, lkg.length);
    TEST_ASSERT_TRUE(ota_lkg_matches(&lkg, true, SLOT0, good));
    /* no record */
    TEST_ASSERT_FALSE(ota_lkg_matches(&lkg, false, SLOT0, good));
    /* slot holds different bytes: aborted/replayed upload with a valid magic */
    TEST_ASSERT_FALSE(ota_lkg_matches(&lkg, true, SLOT0, other));
    /* record is for the other slot */
    TEST_ASSERT_FALSE(ota_lkg_matches(&lkg, true, SLOT1, good));
    lkg.length = 0;
    TEST_ASSERT_FALSE(ota_lkg_matches(&lkg, true, SLOT0, good));
}


void test_stop_timer_asserts_immediately_then_every_period(void)
{
    ota_stop_timer_t t = { 0 };
    TEST_ASSERT_TRUE(ota_stop_due(&t, 5000, 1000));
    TEST_ASSERT_FALSE(ota_stop_due(&t, 5050, 1000));
    TEST_ASSERT_FALSE(ota_stop_due(&t, 5999, 1000));
    TEST_ASSERT_TRUE(ota_stop_due(&t, 6000, 1000));
    TEST_ASSERT_FALSE(ota_stop_due(&t, 6500, 1000));
    TEST_ASSERT_TRUE(ota_stop_due(&t, 7000, 1000));
    /* tick counter wrap */
    ota_stop_timer_t w = { .armed = true, .last_ms = 0xFFFFFF00u };
    TEST_ASSERT_FALSE(ota_stop_due(&w, 0xFFFFFF80u, 1000));
    TEST_ASSERT_TRUE(ota_stop_due(&w, 0x000003F0u, 1000));
}

/* ── Verdict, replay and aborted uploads ── */

void test_verdict_replayed_headers_with_a_different_body_is_rejected(void)
{
    /* genuine, still-valid headers (fresh nonce, correct HMAC) for image A ... */
    static const uint8_t body_a[] = { 0xE9, 'g', 'e', 'n', 'u', 'i', 'n', 'e', ' ', 'i', 'm', 'g' };
    /* ... but the attacker streams a different body of the same length */
    static const uint8_t body_b[] = { 0xE9, 'e', 'v', 'i', 'l', ' ', ' ', ' ', ' ', 'i', 'm', 'g' };
    ota_request_t rq;
    make_req(&rq, "k1", body_a, sizeof(body_a));
    TEST_ASSERT_EQUAL_INT(OTA_GATE_OK, gate("k1", &rq, NOW + 1, true, false, false));
    uint8_t got[32];
    sha256_ref(body_b, sizeof(body_b), got);
    TEST_ASSERT_EQUAL_INT(OTA_VERDICT_DIGEST_MISMATCH, ota_upload_verdict(true, &rq, got));
    sha256_ref(body_a, sizeof(body_a), got);
    TEST_ASSERT_EQUAL_INT(OTA_VERDICT_OK, ota_upload_verdict(true, &rq, got));
    /* a flash/transfer error is never OK, even when the digest happens to match */
    TEST_ASSERT_EQUAL_INT(OTA_VERDICT_IO_ERROR, ota_upload_verdict(false, &rq, got));
    /* one flipped bit in the body is caught */
    uint8_t flipped[sizeof(body_a)];
    memcpy(flipped, body_a, sizeof(flipped));
    flipped[5] ^= 1;
    sha256_ref(flipped, sizeof(flipped), got);
    TEST_ASSERT_EQUAL_INT(OTA_VERDICT_DIGEST_MISMATCH, ota_upload_verdict(true, &rq, got));
}

void test_aborted_upload_never_becomes_a_rollback_target(void)
{
    /* slot 0 runs the good image A (lkg describes it); an upload into slot 1
     * is aborted half-way: the slot holds partial bytes that still start with
     * 0xE9 but hash to something else */
    uint8_t a_sha[32], partial[32];
    memset(a_sha, 0xA1, 32);
    memset(partial, 0xB2, 32);
    ota_boot_rec_t committed = ota_boot_pending(SLOT0, 5000, a_sha);
    ota_lkg_rec_t lkg = ota_lkg_from_pending(&committed);
    TEST_ASSERT_FALSE(ota_lkg_matches(&lkg, true, SLOT1, partial)); /* partial slot: refused */
    TEST_ASSERT_FALSE(ota_lkg_matches(&lkg, true, SLOT1, a_sha));   /* even a copy of A elsewhere: record is for slot 0 */
    TEST_ASSERT_TRUE(ota_lkg_matches(&lkg, true, SLOT0, a_sha));    /* the real one stays valid */
    /* and an IO error verdict aborts before any record would be stored */
    ota_request_t rq;
    memset(&rq, 0, sizeof(rq));
    TEST_ASSERT_EQUAL_INT(OTA_VERDICT_IO_ERROR, ota_upload_verdict(false, &rq, partial));
}

/* ── Record versioning and self-heal ── */

void test_rec_parse_accepts_only_the_current_layout(void)
{
    ota_boot_rec_t good = ota_boot_pending(SLOT1, 99, NULL), out;
    good.attempts = 2;
    TEST_ASSERT_EQUAL_INT(OTA_REC_PARSE_OK, ota_rec_parse(&good, sizeof(good), &out));
    TEST_ASSERT_EQUAL_UINT32(SLOT1, out.target_offset);
    TEST_ASSERT_EQUAL_UINT8(2, out.attempts);
    /* old / future / truncated layouts: wrong size */
    uint8_t big[sizeof(good) + 8];
    memset(big, 0, sizeof(big));
    memcpy(big, &good, sizeof(good));
    TEST_ASSERT_EQUAL_INT(OTA_REC_PARSE_BAD_SIZE, ota_rec_parse(big, sizeof(good) + 8, &out));
    TEST_ASSERT_EQUAL_INT(OTA_REC_PARSE_BAD_SIZE, ota_rec_parse(&good, sizeof(good) - 1, &out));
    TEST_ASSERT_EQUAL_INT(OTA_REC_PARSE_BAD_SIZE, ota_rec_parse(&good, 0, &out));
    TEST_ASSERT_EQUAL_INT(OTA_REC_PARSE_BAD_SIZE, ota_rec_parse(NULL, sizeof(good), &out));
    /* same size, other version byte */
    ota_boot_rec_t v2 = good;
    v2.version = OTA_REC_VERSION + 1;
    TEST_ASSERT_EQUAL_INT(OTA_REC_PARSE_BAD_VERSION, ota_rec_parse(&v2, sizeof(v2), &out));
    /* right version, garbage contents */
    ota_boot_rec_t bad = good;
    bad.state = 0x55;
    TEST_ASSERT_EQUAL_INT(OTA_REC_PARSE_INSANE, ota_rec_parse(&bad, sizeof(bad), &out));
}

void test_lkg_parse_drops_bad_records(void)
{
    uint8_t sha[32];
    memset(sha, 3, 32);
    ota_boot_rec_t p = ota_boot_pending(SLOT0, 1234, sha);
    ota_lkg_rec_t l = ota_lkg_from_pending(&p), out;
    TEST_ASSERT_EQUAL_INT(OTA_REC_PARSE_OK, ota_lkg_parse(&l, sizeof(l), &out));
    TEST_ASSERT_EQUAL_UINT32(1234, out.length);
    TEST_ASSERT_EQUAL_INT(OTA_REC_PARSE_BAD_SIZE, ota_lkg_parse(&l, sizeof(l) - 4, &out));
    ota_lkg_rec_t v = l;
    v.version = 9;
    TEST_ASSERT_EQUAL_INT(OTA_REC_PARSE_BAD_VERSION, ota_lkg_parse(&v, sizeof(v), &out));
    ota_lkg_rec_t z = l;
    z.length = 0;
    TEST_ASSERT_EQUAL_INT(OTA_REC_PARSE_INSANE, ota_lkg_parse(&z, sizeof(z), &out));
    /* a dropped record never matches: rollback refused until ensure_lkg recomputes it */
    TEST_ASSERT_FALSE(ota_lkg_matches(&z, false, SLOT0, sha));
}

void test_heal_requires_the_soak_to_pass(void)
{
    TEST_ASSERT_EQUAL_INT(OTA_HEAL_WAIT, ota_heal_next(OTA_VALIDATE_WAIT));
    TEST_ASSERT_EQUAL_INT(OTA_HEAL_COMMIT_VALID, ota_heal_next(OTA_VALIDATE_OK));
    TEST_ASSERT_EQUAL_INT(OTA_HEAL_GIVE_UP, ota_heal_next(OTA_VALIDATE_TIMEOUT));
    /* end to end with the poll: no commit before the soak, commit after it */
    ota_validate_state_t st = { 0 };
    TEST_ASSERT_EQUAL_INT(OTA_HEAL_WAIT, ota_heal_next(ota_validate_poll(&st, true, true, 1000, 5000, 60000)));
    TEST_ASSERT_EQUAL_INT(OTA_HEAL_WAIT, ota_heal_next(ota_validate_poll(&st, true, false, 3000, 5000, 60000)));
    TEST_ASSERT_EQUAL_INT(OTA_HEAL_WAIT, ota_heal_next(ota_validate_poll(&st, true, true, 4000, 5000, 60000)));
    TEST_ASSERT_EQUAL_INT(OTA_HEAL_COMMIT_VALID, ota_heal_next(ota_validate_poll(&st, true, true, 9000, 5000, 60000)));
}

void test_retry_is_bounded_and_logging_rate_limited(void)
{
    unsigned fails = 0;
    bool log_now;
    int logs = 0;
    for (int i = 1; i <= 9; i++) {
        TEST_ASSERT_FALSE(ota_retry_failed(&fails, 10, &log_now));
        if (log_now) logs++;
    }
    TEST_ASSERT_EQUAL_INT(1, logs);                         /* only the first failure logged */
    TEST_ASSERT_TRUE(ota_retry_failed(&fails, 10, &log_now)); /* 10th: exhausted */
    TEST_ASSERT_TRUE(log_now);                              /* and logged once more */
    TEST_ASSERT_EQUAL_UINT(10, fails);
}

void test_nonce_issue_is_rate_limited_but_still_replaces(void)
{
    ota_nonce_state_t st = { 0 };
    uint8_t a[16], b[16];
    memset(a, 1, 16); memset(b, 2, 16);
    TEST_ASSERT_TRUE(ota_nonce_may_issue(&st, 0, OTA_NONCE_MIN_GAP_MS));      /* first ever */
    ota_nonce_issue(&st, a, 5000);
    TEST_ASSERT_FALSE(ota_nonce_may_issue(&st, 5000, OTA_NONCE_MIN_GAP_MS));
    TEST_ASSERT_FALSE(ota_nonce_may_issue(&st, 5999, OTA_NONCE_MIN_GAP_MS));
    TEST_ASSERT_TRUE(ota_nonce_may_issue(&st, 6000, OTA_NONCE_MIN_GAP_MS));
    /* still limited after the nonce was consumed */
    TEST_ASSERT_TRUE(ota_nonce_consume(&st, a, 5100));
    TEST_ASSERT_FALSE(ota_nonce_may_issue(&st, 5200, OTA_NONCE_MIN_GAP_MS));
    /* replace semantics: a later issue invalidates the earlier nonce */
    ota_nonce_issue(&st, a, 7000);
    ota_nonce_issue(&st, b, 8000);
    TEST_ASSERT_FALSE(ota_nonce_consume(&st, a, 8100));
    TEST_ASSERT_TRUE(ota_nonce_consume(&st, b, 8100));
    /* tick wrap */
    ota_nonce_state_t w = { .issued_once = true, .issued_ms = 0xFFFFFF00u };
    TEST_ASSERT_FALSE(ota_nonce_may_issue(&w, 0xFFFFFF80u, OTA_NONCE_MIN_GAP_MS));
    TEST_ASSERT_TRUE(ota_nonce_may_issue(&w, 0x000003F0u, OTA_NONCE_MIN_GAP_MS));
}

void test_exhausted_retries_restart_only_when_the_counter_persisted(void)
{
    TEST_ASSERT_EQUAL_INT(OTA_EXHAUST_RESTART, ota_exhaust_action(true, false));
    /* boot-time counter write failed: a restart would loop forever without rollback */
    TEST_ASSERT_EQUAL_INT(OTA_EXHAUST_STAY, ota_exhaust_action(false, false));
    /* self-heal has no counter: never restart */
    TEST_ASSERT_EQUAL_INT(OTA_EXHAUST_STAY, ota_exhaust_action(true, true));
    TEST_ASSERT_EQUAL_INT(OTA_EXHAUST_STAY, ota_exhaust_action(false, true));
}

void test_refund_skipped_on_stay_paths_and_exhausted_attempts(void)
{
    TEST_ASSERT_TRUE(ota_refund_permitted(false, 1, 3));
    TEST_ASSERT_TRUE(ota_refund_permitted(false, 0, 3));
    TEST_ASSERT_FALSE(ota_refund_permitted(true, 1, 3));    /* rollback refused / switch failed */
    TEST_ASSERT_FALSE(ota_refund_permitted(false, 3, 3));   /* already at the maximum at boot */
    TEST_ASSERT_FALSE(ota_refund_permitted(false, 200, 3));
    /* combined with the time rule: needs both */
    TEST_ASSERT_FALSE(ota_refund_permitted(true, 3, 3) && ota_refund_due(OTA_RST_POWER, 31000, 30000));
    TEST_ASSERT_TRUE(ota_refund_permitted(false, 2, 3) && ota_refund_due(OTA_RST_POWER, 31000, 30000));
}

void test_intent_marker_rejects_garbage(void)
{
    ota_intent_t m;
    ota_intent_make(&m, OTA_INTENT_VALIDATE_TIMEOUT);
    TEST_ASSERT_TRUE(ota_intent_valid(&m));
    ota_intent_t z = { 0, 0, 0 };
    TEST_ASSERT_FALSE(ota_intent_valid(&z));
    ota_intent_t ff = { 0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu };
    TEST_ASSERT_FALSE(ota_intent_valid(&ff));
    ota_intent_t a = m; a.magic_inv = m.magic;       /* magic without its inverse */
    TEST_ASSERT_FALSE(ota_intent_valid(&a));
    ota_intent_t b = m; b.kind = 99;
    TEST_ASSERT_FALSE(ota_intent_valid(&b));
    ota_intent_t c = m; c.kind = OTA_INTENT_NONE;
    TEST_ASSERT_FALSE(ota_intent_valid(&c));
}

void test_ext_reset_with_intent_counts_and_is_not_refunded(void)
{
    /* the observed hardware failure: esp_restart() reports EXT */
    ota_rst_kind_t k = ota_classify_boot(true, OTA_RR_EXT);
    TEST_ASSERT_EQUAL_INT(OTA_RST_OTHER, k);
    TEST_ASSERT_FALSE(ota_refund_due(k, 600000, 30000));
    /* without the marker EXT/POWERON/BROWNOUT stay refundable, panic/wdt count */
    TEST_ASSERT_EQUAL_INT(OTA_RST_POWER, ota_classify_boot(false, OTA_RR_EXT));
    TEST_ASSERT_EQUAL_INT(OTA_RST_POWER, ota_classify_boot(false, OTA_RR_POWERON));
    TEST_ASSERT_EQUAL_INT(OTA_RST_POWER, ota_classify_boot(false, OTA_RR_BROWNOUT));
    TEST_ASSERT_EQUAL_INT(OTA_RST_OTHER, ota_classify_boot(false, OTA_RR_PANIC));
    TEST_ASSERT_EQUAL_INT(OTA_RST_OTHER, ota_classify_boot(false, OTA_RR_WDT));
}

void test_timeout_restart_loop_reaches_rollback(void)
{
    ota_boot_rec_t rec = ota_boot_pending(SLOT0, 0, NULL), out;
    for (int i = 1; i <= 3; i++) {
        TEST_ASSERT_EQUAL_INT(OTA_BOOT_RUN_PENDING, ota_boot_decide(&rec, SLOT0, 3, &out));
        TEST_ASSERT_FALSE(ota_refund_due(ota_classify_boot(true, OTA_RR_EXT), 120000, 30000));
        rec = out;
        TEST_ASSERT_EQUAL_UINT8(i, rec.attempts);
    }
    TEST_ASSERT_EQUAL_INT(OTA_BOOT_ROLLBACK, ota_boot_decide(&rec, SLOT0, 3, &out));
}
