#include "ota_logic.h"

#include <string.h>

/* ── Request parsing ──────────────────────────────────────────────────────── */

static bool name_is(const char *name, size_t n, const char *want)
{
    size_t wl = strlen(want);
    if (n != wl) {
        return false;
    }
    for (size_t i = 0; i < n; i++) {
        char c = name[i];
        if (c >= 'A' && c <= 'Z') {
            c = (char)(c - 'A' + 'a');
        }
        if (c != want[i]) {
            return false;
        }
    }
    return true;
}

static bool parse_content_length(const char *v, size_t n, uint32_t *out)
{
    if (n < 1 || n > 9) {
        return false;
    }
    uint32_t val = 0;
    for (size_t i = 0; i < n; i++) {
        if (v[i] < '0' || v[i] > '9') {
            return false;
        }
        val = val * 10U + (uint32_t)(v[i] - '0');
    }
    *out = val;
    return true;
}

static bool request_line_ok(const char *l, size_t n)
{
    /* "POST /ota " already matched by the caller */
    const char *rest = l + 10;
    size_t rn = n - 10;
    return rn == 8 && (memcmp(rest, "HTTP/1.1", 8) == 0 || memcmp(rest, "HTTP/1.0", 8) == 0);
}

ota_parse_result_t ota_parse_request(const char *buf, size_t len, ota_request_t *out)
{
    static const char prefix[] = "POST /ota";
    const size_t plen = sizeof(prefix) - 1;
    if (len < plen || memcmp(buf, prefix, plen) != 0) {
        return OTA_PARSE_NOT_OTA;
    }
    if (len == plen || (buf[plen] != ' ' && buf[plen] != '\r' && buf[plen] != '\n')) {
        return len == plen ? OTA_PARSE_INCOMPLETE : OTA_PARSE_NOT_OTA;
    }

    memset(out, 0, sizeof(*out));
    bool have_len = false, have_te = false, first = true;
    size_t pos = 0;

    for (;;) {
        size_t end = pos;
        while (end < len && buf[end] != '\n') {
            end++;
        }
        if (end >= len) {
            return OTA_PARSE_INCOMPLETE;
        }
        size_t ll = end - pos;
        if (ll > 0 && buf[pos + ll - 1] == '\r') {
            ll--;
        }
        const char *line = buf + pos;
        pos = end + 1;

        if (memchr(line, '\0', ll) != NULL) {
            return OTA_PARSE_BAD_REQUEST;
        }
        if (first) {
            if (ll != 18 || line[9] != ' ' || !request_line_ok(line, ll)) {
                return OTA_PARSE_BAD_REQUEST;
            }
            first = false;
            continue;
        }
        if (ll == 0) {
            break; /* blank line: end of headers */
        }

        const char *colon = memchr(line, ':', ll);
        if (colon == NULL || colon == line) {
            return OTA_PARSE_BAD_REQUEST;
        }
        size_t nl = (size_t)(colon - line);
        const char *v = colon + 1;
        size_t vl = ll - nl - 1;
        while (vl > 0 && (*v == ' ' || *v == '\t')) { v++; vl--; }
        while (vl > 0 && (v[vl - 1] == ' ' || v[vl - 1] == '\t')) { vl--; }

        if (name_is(line, nl, "content-length")) {
            if (have_len || !parse_content_length(v, vl, &out->content_length)) {
                return OTA_PARSE_BAD_LENGTH;
            }
            have_len = true;
        } else if (name_is(line, nl, "transfer-encoding")) {
            have_te = true;
        } else if (name_is(line, nl, "x-sha256")) {
            if (out->has_sha || !ota_hex_decode(v, vl, out->sha, OTA_SHA256_LEN)) {
                return OTA_PARSE_BAD_REQUEST;
            }
            out->has_sha = true;
        }
    }

    if (have_te || !have_len) {
        return OTA_PARSE_NO_LENGTH;
    }
    out->body_offset = pos;
    return OTA_PARSE_OK;
}

bool ota_hex_decode(const char *hex, size_t hex_len, uint8_t *out, size_t n)
{
    if (hex_len != 2 * n) {
        return false;
    }
    for (size_t i = 0; i < n; i++) {
        uint8_t byte = 0;
        for (size_t k = 0; k < 2; k++) {
            char c = hex[2 * i + k];
            uint8_t d;
            if (c >= '0' && c <= '9') d = (uint8_t)(c - '0');
            else if (c >= 'a' && c <= 'f') d = (uint8_t)(c - 'a' + 10);
            else if (c >= 'A' && c <= 'F') d = (uint8_t)(c - 'A' + 10);
            else return false;
            byte = (uint8_t)((byte << 4) | d);
        }
        out[i] = byte;
    }
    return true;
}

ota_len_result_t ota_check_length(uint32_t len, uint32_t partition_size)
{
    if (len == 0) return OTA_LEN_EMPTY;
    if (len > partition_size) return OTA_LEN_TOO_BIG;
    return OTA_LEN_OK;
}

bool ota_first_byte_ok(uint8_t b)
{
    return b == OTA_IMAGE_MAGIC;
}

bool ota_sha_equal(const uint8_t *a, const uint8_t *b)
{
    uint8_t diff = 0;
    for (size_t i = 0; i < OTA_SHA256_LEN; i++) {
        diff |= (uint8_t)(a[i] ^ b[i]);
    }
    return diff == 0;
}

/* ── Boot state machine ───────────────────────────────────────────────────── */

ota_boot_rec_t ota_boot_pending(uint32_t target_offset)
{
    ota_boot_rec_t r = { .state = OTA_STATE_PENDING, .attempts = 0, .target_offset = target_offset };
    return r;
}

ota_boot_rec_t ota_boot_valid(void)
{
    ota_boot_rec_t r = { .state = OTA_STATE_VALID, .attempts = 0, .target_offset = 0 };
    return r;
}

ota_boot_action_t ota_boot_decide(const ota_boot_rec_t *in, uint32_t running_offset,
                                  bool prev_slot_ok, uint8_t max_attempts,
                                  ota_boot_rec_t *out)
{
    if (in->state != OTA_STATE_PENDING || in->target_offset != running_offset) {
        *out = ota_boot_valid();
        return OTA_BOOT_RUN;
    }
    *out = *in;
    if (in->attempts >= max_attempts) {
        if (prev_slot_ok) {
            *out = ota_boot_valid();
            return OTA_BOOT_ROLLBACK;
        }
        out->attempts = max_attempts;
        return OTA_BOOT_RUN_PENDING;
    }
    out->attempts = (uint8_t)(in->attempts + 1U);
    return OTA_BOOT_RUN_PENDING;
}

/* ── Self-validation ──────────────────────────────────────────────────────── */

ota_validate_result_t ota_validate_poll(ota_validate_state_t *st, bool wifi_up,
                                        bool http_up, uint32_t now_ms,
                                        uint32_t soak_ms, uint32_t timeout_ms)
{
    if (wifi_up && http_up) {
        if (!st->ready) {
            st->ready = true;
            st->ready_since = now_ms;
        }
        if ((uint32_t)(now_ms - st->ready_since) >= soak_ms) {
            return OTA_VALIDATE_OK;
        }
    } else {
        st->ready = false;
    }
    return now_ms >= timeout_ms ? OTA_VALIDATE_TIMEOUT : OTA_VALIDATE_WAIT;
}
