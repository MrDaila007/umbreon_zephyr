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
    bool have_len = false, have_te = false, first = true, have_sha = false, have_auth = false;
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
            if (have_sha || !ota_hex_decode(v, vl, out->sha, OTA_SHA256_LEN)) {
                return OTA_PARSE_BAD_REQUEST;
            }
            have_sha = true;
        } else if (name_is(line, nl, "x-ota-nonce")) {
            if (out->has_nonce || !ota_hex_decode(v, vl, out->nonce, OTA_NONCE_LEN)) {
                return OTA_PARSE_BAD_REQUEST;
            }
            out->has_nonce = true;
        } else if (name_is(line, nl, "x-ota-auth")) {
            if (have_auth || !ota_hex_decode(v, vl, out->auth, OTA_SHA256_LEN)) {
                return OTA_PARSE_BAD_REQUEST;
            }
            have_auth = true;
        }
    }

    if (have_te || !have_len) {
        return OTA_PARSE_NO_LENGTH;
    }
    if (!have_sha) {
        return OTA_PARSE_NO_SHA;
    }
    if (!have_auth) {
        return OTA_PARSE_NO_AUTH;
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
    /* esp_ota_begin erases (len / 4096 + 1) * 4096 bytes: an image whose
     * rounded-up erase range exceeds the slot (len == slot size included) would
     * only fail after the car was stopped and the flash touched */
    uint64_t erase = ((uint64_t)len / OTA_SECTOR_SIZE + 1U) * OTA_SECTOR_SIZE;
    if (erase > partition_size) return OTA_LEN_TOO_BIG;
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

/* ── Authentication ───────────────────────────────────────────────────────── */

bool ota_key_usable(const char *key)
{
    return key != NULL && key[0] != '\0' && strcmp(key, OTA_KEY_PLACEHOLDER) != 0;
}

void ota_hmac_sha256(ota_sha256_fn sha, const uint8_t *key, size_t key_len,
                     const uint8_t *msg, size_t msg_len, uint8_t out[OTA_SHA256_LEN])
{
    uint8_t k[64] = { 0 };
    uint8_t buf[64 + 64];
    uint8_t inner[OTA_SHA256_LEN];

    if (msg_len > 64) {
        memset(out, 0, OTA_SHA256_LEN);
        return;
    }
    if (key_len > sizeof(k)) {
        sha(key, key_len, k); /* remaining bytes stay zero */
    } else if (key_len > 0) {
        memcpy(k, key, key_len);
    }
    for (size_t i = 0; i < 64; i++) buf[i] = (uint8_t)(k[i] ^ 0x36);
    memcpy(buf + 64, msg, msg_len);
    sha(buf, 64 + msg_len, inner);
    for (size_t i = 0; i < 64; i++) buf[i] = (uint8_t)(k[i] ^ 0x5c);
    memcpy(buf + 64, inner, OTA_SHA256_LEN);
    sha(buf, 64 + OTA_SHA256_LEN, out);
    memset(k, 0, sizeof(k));
    memset(buf, 0, sizeof(buf));
}

bool ota_auth_ok(ota_sha256_fn sha, const char *key, const uint8_t nonce[OTA_NONCE_LEN],
                 const uint8_t image_sha[OTA_SHA256_LEN], const uint8_t auth[OTA_SHA256_LEN])
{
    if (!ota_key_usable(key)) {
        return false;
    }
    uint8_t msg[OTA_NONCE_LEN + OTA_SHA256_LEN];
    uint8_t expect[OTA_SHA256_LEN];
    memcpy(msg, nonce, OTA_NONCE_LEN);
    memcpy(msg + OTA_NONCE_LEN, image_sha, OTA_SHA256_LEN);
    ota_hmac_sha256(sha, (const uint8_t *)key, strlen(key), msg, sizeof(msg), expect);
    bool ok = ota_sha_equal(expect, auth);
    memset(expect, 0, sizeof(expect));
    return ok;
}

void ota_nonce_issue(ota_nonce_state_t *st, const uint8_t rnd[OTA_NONCE_LEN], uint32_t now_ms)
{
    memcpy(st->val, rnd, OTA_NONCE_LEN);
    st->issued_ms = now_ms;
    st->valid = true;
    st->issued_once = true;
}

bool ota_nonce_may_issue(const ota_nonce_state_t *st, uint32_t now_ms, uint32_t min_gap_ms)
{
    return !st->issued_once || (uint32_t)(now_ms - st->issued_ms) >= min_gap_ms;
}

bool ota_nonce_consume(ota_nonce_state_t *st, const uint8_t presented[OTA_NONCE_LEN],
                       uint32_t now_ms)
{
    if (!st->valid) {
        return false;
    }
    uint8_t diff = 0;
    for (size_t i = 0; i < OTA_NONCE_LEN; i++) {
        diff |= (uint8_t)(st->val[i] ^ presented[i]);
    }
    if (diff != 0) {
        return false; /* a wrong guess does not burn the outstanding nonce */
    }
    st->valid = false; /* consumed by this attempt, whatever happens next */
    return (uint32_t)(now_ms - st->issued_ms) <= OTA_NONCE_TTL_MS;
}

bool ota_is_nonce_request(const char *buf, size_t len)
{
    static const char want[] = "GET /ota/nonce";
    const size_t n = sizeof(want) - 1;
    if (len < n || memcmp(buf, want, n) != 0) {
        return false;
    }
    return len == n || buf[n] == ' ' || buf[n] == '?' || buf[n] == '\r' || buf[n] == '\n';
}

ota_verdict_t ota_upload_verdict(bool received_ok, const ota_request_t *rq,
                                 const uint8_t computed_sha[OTA_SHA256_LEN])
{
    if (!received_ok) return OTA_VERDICT_IO_ERROR;
    if (!ota_sha_equal(computed_sha, rq->sha)) return OTA_VERDICT_DIGEST_MISMATCH;
    return OTA_VERDICT_OK;
}

/* ── Boot state machine ───────────────────────────────────────────────────── */

ota_boot_rec_t ota_boot_pending(uint32_t target_offset, uint32_t image_len,
                                const uint8_t *image_sha)
{
    ota_boot_rec_t r;
    memset(&r, 0, sizeof(r));
    r.version = OTA_REC_VERSION;
    r.state = OTA_STATE_PENDING;
    r.target_offset = target_offset;
    r.image_len = image_len;
    if (image_sha != NULL) {
        memcpy(r.image_sha, image_sha, OTA_SHA256_LEN);
    }
    return r;
}

ota_boot_rec_t ota_boot_valid(void)
{
    ota_boot_rec_t r;
    memset(&r, 0, sizeof(r));
    r.version = OTA_REC_VERSION;
    r.state = OTA_STATE_VALID;
    return r;
}

ota_lkg_rec_t ota_lkg_from_pending(const ota_boot_rec_t *pending)
{
    ota_lkg_rec_t l;
    memset(&l, 0, sizeof(l));
    l.version = OTA_REC_VERSION;
    l.offset = pending->target_offset;
    l.length = pending->image_len;
    memcpy(l.sha, pending->image_sha, OTA_SHA256_LEN);
    return l;
}

bool ota_lkg_matches(const ota_lkg_rec_t *lkg, bool has_lkg, uint32_t slot_offset,
                     const uint8_t computed_sha[OTA_SHA256_LEN])
{
    return has_lkg && lkg->length > 0 && lkg->offset == slot_offset &&
           ota_sha_equal(lkg->sha, computed_sha);
}

ota_gate_t ota_upload_gate(ota_sha256_fn sha, const char *key, const ota_request_t *rq,
                           ota_nonce_state_t *nonce, uint32_t now_ms, bool state_ok,
                           bool running_is_pending, bool busy)
{
    if (!ota_key_usable(key)) return OTA_GATE_DISABLED;
    if (!state_ok) return OTA_GATE_STATE_BAD;
    if (!rq->has_nonce || !ota_nonce_consume(nonce, rq->nonce, now_ms)) {
        return OTA_GATE_BAD_NONCE;
    }
    if (!ota_auth_ok(sha, key, rq->nonce, rq->sha, rq->auth)) return OTA_GATE_BAD_AUTH;
    if (running_is_pending) return OTA_GATE_PENDING;
    if (busy) return OTA_GATE_BUSY;
    return OTA_GATE_OK;
}

ota_boot_action_t ota_boot_decide(const ota_boot_rec_t *in, uint32_t running_offset,
                                  uint8_t max_attempts, ota_boot_rec_t *out)
{
    if (in->state != OTA_STATE_PENDING || in->target_offset != running_offset) {
        *out = ota_boot_valid();
        return OTA_BOOT_RUN;
    }
    *out = *in;
    if (in->attempts >= max_attempts) {
        return OTA_BOOT_ROLLBACK;
    }
    out->attempts = (uint8_t)(in->attempts + 1U);
    return OTA_BOOT_RUN_PENDING;
}

ota_rst_kind_t ota_classify_reset(ota_reset_reason_t reason)
{
    return (reason == OTA_RR_POWERON || reason == OTA_RR_EXT || reason == OTA_RR_BROWNOUT)
               ? OTA_RST_POWER : OTA_RST_OTHER;
}

bool ota_refund_due(ota_rst_kind_t kind, uint32_t uptime_ms, uint32_t min_uptime_ms)
{
    return kind == OTA_RST_POWER && uptime_ms >= min_uptime_ms;
}

ota_boot_rec_t ota_boot_refund(const ota_boot_rec_t *rec)
{
    ota_boot_rec_t r = *rec;
    if (r.attempts > 0) r.attempts--;
    return r;
}

ota_rec_parse_t ota_rec_parse(const void *blob, size_t n, ota_boot_rec_t *out)
{
    if (blob == NULL || n != sizeof(*out)) return OTA_REC_PARSE_BAD_SIZE;
    memcpy(out, blob, sizeof(*out));
    if (out->version != OTA_REC_VERSION) return OTA_REC_PARSE_BAD_VERSION;
    if (!ota_boot_rec_sane(out)) return OTA_REC_PARSE_INSANE;
    return OTA_REC_PARSE_OK;
}

ota_rec_parse_t ota_lkg_parse(const void *blob, size_t n, ota_lkg_rec_t *out)
{
    if (blob == NULL || n != sizeof(*out)) return OTA_REC_PARSE_BAD_SIZE;
    memcpy(out, blob, sizeof(*out));
    if (out->version != OTA_REC_VERSION) return OTA_REC_PARSE_BAD_VERSION;
    if (out->length == 0) return OTA_REC_PARSE_INSANE;
    return OTA_REC_PARSE_OK;
}

ota_heal_action_t ota_heal_next(ota_validate_result_t validate)
{
    switch (validate) {
    case OTA_VALIDATE_OK:      return OTA_HEAL_COMMIT_VALID;
    case OTA_VALIDATE_TIMEOUT: return OTA_HEAL_GIVE_UP;
    default:                   return OTA_HEAL_WAIT;
    }
}

bool ota_boot_rec_sane(const ota_boot_rec_t *rec)
{
    return (rec->state == OTA_STATE_VALID || rec->state == OTA_STATE_PENDING) &&
           rec->attempts <= 250;
}

ota_rollback_result_t ota_rollback_plan(const ota_boot_rec_t *in, bool prev_proven,
                                        bool switch_ok, uint8_t max_attempts,
                                        ota_boot_rec_t *out)
{
    *out = *in;
    if (prev_proven && switch_ok) {
        return OTA_ROLLBACK_RESTART;
    }
    out->attempts = max_attempts;
    return prev_proven ? OTA_ROLLBACK_SWITCH_FAILED_STAY : OTA_ROLLBACK_REFUSED_STAY;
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
        /* soak in progress: the timeout does not apply, a restart at the
         * deadline could otherwise land in the middle of a good soak */
        return OTA_VALIDATE_WAIT;
    }
    st->ready = false;
    return now_ms >= timeout_ms ? OTA_VALIDATE_TIMEOUT : OTA_VALIDATE_WAIT;
}

bool ota_stop_due(ota_stop_timer_t *t, uint32_t now_ms, uint32_t period_ms)
{
    if (!t->armed || (uint32_t)(now_ms - t->last_ms) >= period_ms) {
        t->armed = true;
        t->last_ms = now_ms;
        return true;
    }
    return false;
}

bool ota_retry_failed(unsigned *fails, unsigned max, bool *log_now)
{
    (*fails)++;
    bool exhausted = *fails >= max;
    *log_now = (*fails == 1) || exhausted;
    return exhausted;
}

ota_exhaust_action_t ota_exhaust_action(bool boot_counter_persisted, bool heal_mode)
{
    return (boot_counter_persisted && !heal_mode) ? OTA_EXHAUST_RESTART : OTA_EXHAUST_STAY;
}

bool ota_refund_permitted(bool rollback_stay, uint8_t attempts_at_boot, uint8_t max_attempts)
{
    return !rollback_stay && attempts_at_boot < max_attempts;
}

void ota_intent_make(ota_intent_t *m, ota_intent_kind_t kind)
{
    m->magic = OTA_INTENT_MAGIC;
    m->kind = (uint32_t)kind;
    m->magic_inv = ~OTA_INTENT_MAGIC;
}

bool ota_intent_valid(const ota_intent_t *m)
{
    return m->magic == OTA_INTENT_MAGIC && m->magic_inv == (uint32_t)~OTA_INTENT_MAGIC &&
           m->kind > OTA_INTENT_NONE && m->kind <= OTA_INTENT_OTHER;
}

ota_rst_kind_t ota_classify_boot(bool intent_valid, ota_reset_reason_t reason)
{
    if (intent_valid) return OTA_RST_OTHER;
    return ota_classify_reset(reason);
}
