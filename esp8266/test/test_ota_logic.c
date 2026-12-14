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
    TEST_ASSERT_EQUAL_INT(OTA_BOOT_RUN, ota_boot_decide(&in, SLOT0, true, 3, &out));
    TEST_ASSERT_EQUAL_UINT8(OTA_STATE_VALID, out.state);
    TEST_ASSERT_EQUAL_UINT8(0, out.attempts);
}

void test_boot_pending_counts_attempts_then_rolls_back(void)
{
    ota_boot_rec_t rec = ota_boot_pending(SLOT1, 0, NULL), out;
    for (int i = 1; i <= 3; i++) {
        TEST_ASSERT_EQUAL_INT(OTA_BOOT_RUN_PENDING, ota_boot_decide(&rec, SLOT1, true, 3, &out));
        TEST_ASSERT_EQUAL_UINT8(OTA_STATE_PENDING, out.state);
        TEST_ASSERT_EQUAL_UINT8(i, out.attempts);
        TEST_ASSERT_EQUAL_UINT32(SLOT1, out.target_offset);
        rec = out;
    }
    /* fourth pending boot: attempts exhausted; the record is NOT touched here */
    TEST_ASSERT_EQUAL_INT(OTA_BOOT_ROLLBACK, ota_boot_decide(&rec, SLOT1, true, 3, &out));
    TEST_ASSERT_EQUAL_UINT8(OTA_STATE_PENDING, out.state);
    TEST_ASSERT_EQUAL_UINT8(3, out.attempts);
    TEST_ASSERT_EQUAL_UINT32(SLOT1, out.target_offset);
}

void test_boot_power_on_resets_are_not_counted(void)
{
    ota_boot_rec_t rec = ota_boot_pending(SLOT1, 0, NULL), out;
    rec.attempts = 3;
    /* three battery power cycles must never roll a good image back */
    for (int i = 0; i < 10; i++) {
        TEST_ASSERT_EQUAL_INT(OTA_BOOT_RUN_PENDING, ota_boot_decide(&rec, SLOT1, false, 3, &out));
        TEST_ASSERT_EQUAL_UINT8(3, out.attempts);
        TEST_ASSERT_EQUAL_UINT8(OTA_STATE_PENDING, out.state);
    }
    rec.attempts = 1;
    TEST_ASSERT_EQUAL_INT(OTA_BOOT_RUN_PENDING, ota_boot_decide(&rec, SLOT1, false, 3, &out));
    TEST_ASSERT_EQUAL_UINT8(1, out.attempts);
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
    TEST_ASSERT_EQUAL_INT(OTA_BOOT_RUN, ota_boot_decide(&out, SLOT0, true, 3, &after));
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
    TEST_ASSERT_EQUAL_INT(OTA_BOOT_ROLLBACK, ota_boot_decide(&out, SLOT1, true, 3, &rec));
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
    ota_hmac_sha256(sha256_ref, (const uint8_t *)"test-key-1234", 13, msg, out);
    hex32("4cd8d50917ece72954e2f05d0425fe38a455648c1c3f510f7e7052bd29b706be", want);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(want, out, 32);
    memset(longkey, 0xaa, sizeof(longkey)); /* longer than the block size */
    ota_hmac_sha256(sha256_ref, longkey, sizeof(longkey), msg, out);
    hex32("5ec3b680944108f0aaf49c58c01e54cf18af1617e2c17225b6264ab03591b211", want);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(want, out, 32);
}

void test_auth_accepts_correct_hmac_only(void)
{
    uint8_t img[32], good[32], bad[32];
    for (int i = 0; i < 32; i++) img[i] = (uint8_t)i;
    hex32("4cd8d50917ece72954e2f05d0425fe38a455648c1c3f510f7e7052bd29b706be", good);
    TEST_ASSERT_TRUE(ota_auth_ok(sha256_ref, "test-key-1234", img, good));
    memcpy(bad, good, 32); bad[31] ^= 1;
    TEST_ASSERT_FALSE(ota_auth_ok(sha256_ref, "test-key-1234", img, bad));
    memset(bad, 0, 32);
    TEST_ASSERT_FALSE(ota_auth_ok(sha256_ref, "test-key-1234", img, bad));
    TEST_ASSERT_FALSE(ota_auth_ok(sha256_ref, "other-key", img, good));      /* wrong key */
    img[0] ^= 1;
    TEST_ASSERT_FALSE(ota_auth_ok(sha256_ref, "test-key-1234", img, good));  /* different image */
}

void test_auth_disabled_for_unusable_key(void)
{
    uint8_t img[32] = { 0 }, auth[32];
    /* even a correct HMAC for the placeholder/empty key must be refused */
    ota_hmac_sha256(sha256_ref, (const uint8_t *)OTA_KEY_PLACEHOLDER, strlen(OTA_KEY_PLACEHOLDER), img, auth);
    TEST_ASSERT_FALSE(ota_auth_ok(sha256_ref, OTA_KEY_PLACEHOLDER, img, auth));
    ota_hmac_sha256(sha256_ref, (const uint8_t *)"", 0, img, auth);
    TEST_ASSERT_FALSE(ota_auth_ok(sha256_ref, "", img, auth));
    TEST_ASSERT_FALSE(ota_auth_ok(sha256_ref, NULL, img, auth));
}

void test_key_usable(void)
{
    TEST_ASSERT_FALSE(ota_key_usable(NULL));
    TEST_ASSERT_FALSE(ota_key_usable(""));
    TEST_ASSERT_FALSE(ota_key_usable(OTA_KEY_PLACEHOLDER));
    TEST_ASSERT_TRUE(ota_key_usable(OTA_KEY_PLACEHOLDER "x"));
    TEST_ASSERT_TRUE(ota_key_usable("k"));
}

/* ── Upload gate and last-known-good ── */

static void make_req(ota_request_t *rq, const char *key, const uint8_t *body, size_t n)
{
    memset(rq, 0, sizeof(*rq));
    sha256_ref(body, n, rq->sha);
    ota_hmac_sha256(sha256_ref, (const uint8_t *)key, strlen(key), rq->sha, rq->auth);
}

void test_gate_ok_and_order(void)
{
    ota_request_t rq;
    make_req(&rq, "k1", (const uint8_t *)"image", 5);
    TEST_ASSERT_EQUAL_INT(OTA_GATE_OK, ota_upload_gate(sha256_ref, "k1", &rq, true, false, false));
    TEST_ASSERT_EQUAL_INT(OTA_GATE_DISABLED, ota_upload_gate(sha256_ref, OTA_KEY_PLACEHOLDER, &rq, true, true, true));
    TEST_ASSERT_EQUAL_INT(OTA_GATE_BAD_AUTH, ota_upload_gate(sha256_ref, "other", &rq, true, true, true));
    TEST_ASSERT_EQUAL_INT(OTA_GATE_PENDING, ota_upload_gate(sha256_ref, "k1", &rq, true, true, true));
    TEST_ASSERT_EQUAL_INT(OTA_GATE_BUSY, ota_upload_gate(sha256_ref, "k1", &rq, true, false, true));
}

void test_gate_rejects_garbage_auth_before_any_state_change(void)
{
    ota_request_t rq;
    make_req(&rq, "k1", (const uint8_t *)"image", 5);
    rq.auth[0] ^= 0x80;
    TEST_ASSERT_EQUAL_INT(OTA_GATE_BAD_AUTH, ota_upload_gate(sha256_ref, "k1", &rq, true, false, false));
    memset(rq.auth, 0, 32);
    TEST_ASSERT_EQUAL_INT(OTA_GATE_BAD_AUTH, ota_upload_gate(sha256_ref, "k1", &rq, true, false, false));
}

void test_replayed_headers_with_wrong_body_pass_gate_but_fail_digest(void)
{
    /* attacker replays a captured sha+auth pair: the gate passes (the pair is
     * genuine) but the digest of the body they actually send does not match */
    ota_request_t rq;
    make_req(&rq, "k1", (const uint8_t *)"genuine image", 13);
    TEST_ASSERT_EQUAL_INT(OTA_GATE_OK, ota_upload_gate(sha256_ref, "k1", &rq, true, false, false));
    uint8_t evil[32];
    sha256_ref((const uint8_t *)"\xE9 evil image", 13, evil);
    TEST_ASSERT_FALSE(ota_sha_equal(evil, rq.sha));
    uint8_t good[32];
    sha256_ref((const uint8_t *)"genuine image", 13, good);
    TEST_ASSERT_TRUE(ota_sha_equal(good, rq.sha));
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
