#pragma once

/* Pure OTA logic (host-tested): upload request parsing and validation, the
 * boot-time pending/valid/rollback state machine and the self-validation
 * poll. No ESP-IDF dependency; the flash/NVS/HTTP glue lives in ota_update.c
 * and ota_boot.c. */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* ── Upload request ─────────────────────────────────────────────────────────
 * POST /ota with a strict Content-Length and these headers:
 *   X-SHA256:    64 hex digits, SHA-256 of the .bin (mandatory)
 *   X-OTA-Nonce: 32 hex digits, from GET /ota/nonce (single use, 30 s)
 *   X-OTA-Auth:  64 hex digits, HMAC-SHA256(OTA_KEY, nonce || sha256 of the .bin)
 * A missing nonce is rejected by the gate (403), not by the parser. */
#define OTA_NONCE_LEN     16
#define OTA_NONCE_TTL_MS  30000

/* OTA_KEY value shipped in wifi_config_example.h: the endpoint stays disabled
 * while the key is empty or still this placeholder. */
#define OTA_KEY_PLACEHOLDER "CHANGE-ME-OTA-KEY"

#define OTA_SHA256_LEN     32
#define OTA_MAX_CONTENT_LEN 0x3B9AC9FFUL /* 9 decimal digits: no overflow */
#define OTA_IMAGE_MAGIC    0xE9          /* first byte of an ESP image */

typedef enum {
    OTA_PARSE_OK = 0,
    OTA_PARSE_NOT_OTA,     /* not "POST /ota": caller handles as other request */
    OTA_PARSE_INCOMPLETE,  /* no end of headers inside the buffer */
    OTA_PARSE_BAD_REQUEST, /* malformed request line / header / sha */
    OTA_PARSE_NO_LENGTH,   /* Content-Length missing, or Transfer-Encoding used */
    OTA_PARSE_BAD_LENGTH,  /* Content-Length not strictly 1..9 digits, or repeated */
    OTA_PARSE_NO_SHA,      /* X-SHA256 missing */
    OTA_PARSE_NO_AUTH,     /* X-OTA-Auth missing */
} ota_parse_result_t;

typedef struct {
    uint32_t content_length;
    uint8_t  sha[OTA_SHA256_LEN];   /* X-SHA256 (mandatory) */
    uint8_t  auth[OTA_SHA256_LEN];  /* X-OTA-Auth (mandatory) */
    bool     has_nonce;
    uint8_t  nonce[OTA_NONCE_LEN];  /* X-OTA-Nonce */
    size_t   body_offset;  /* index of the first body byte inside the buffer */
} ota_request_t;

ota_parse_result_t ota_parse_request(const char *buf, size_t len, ota_request_t *out);

/* True when the compile-time key may be used: non-NULL, non-empty and not the
 * example placeholder. When false /ota answers 403 (fail closed). */
bool ota_key_usable(const char *key);

/* One-shot SHA-256 over a buffer (mbedtls in the firmware, a reference
 * implementation in the host tests). */
typedef void (*ota_sha256_fn)(const uint8_t *data, size_t len, uint8_t out[OTA_SHA256_LEN]);

/* HMAC-SHA256 of a message of at most 64 bytes (nonce || image digest = 48).
 * Keys longer than 64 bytes are hashed first, as in RFC 2104. A longer message
 * yields an all-zero MAC. */
void ota_hmac_sha256(ota_sha256_fn sha, const uint8_t *key, size_t key_len,
                     const uint8_t *msg, size_t msg_len, uint8_t out[OTA_SHA256_LEN]);

/* True when `auth` equals HMAC(key, nonce || image_sha) (constant-time compare);
 * false for an unusable key. */
bool ota_auth_ok(ota_sha256_fn sha, const char *key, const uint8_t nonce[OTA_NONCE_LEN],
                 const uint8_t image_sha[OTA_SHA256_LEN], const uint8_t auth[OTA_SHA256_LEN]);

/* ── Nonce (replay protection) ──────────────────────────────────────────────
 * Exactly one outstanding nonce. Issuing replaces it. It is consumed by the
 * first upload attempt that presents it (success or failure) and expires after
 * OTA_NONCE_TTL_MS. A wrong nonce does not burn the outstanding one. */
typedef struct {
    bool     valid;
    bool     issued_once;   /* issued_ms is meaningful (kept after consumption) */
    uint8_t  val[OTA_NONCE_LEN];
    uint32_t issued_ms;
} ota_nonce_state_t;

/* Issuing is rate-limited globally to one nonce per OTA_NONCE_MIN_GAP_MS so an
 * AP client cannot flood-replace the nonce a legitimate client is using. When
 * allowed, the new nonce still REPLACES the old one (an attacker can never hold
 * the only nonce for its whole 30 s). */
#define OTA_NONCE_MIN_GAP_MS 1000
bool ota_nonce_may_issue(const ota_nonce_state_t *st, uint32_t now_ms, uint32_t min_gap_ms);

void ota_nonce_issue(ota_nonce_state_t *st, const uint8_t rnd[OTA_NONCE_LEN], uint32_t now_ms);
bool ota_nonce_consume(ota_nonce_state_t *st, const uint8_t presented[OTA_NONCE_LEN],
                       uint32_t now_ms);

/* True for "GET /ota/nonce" followed by space, '?' or end of the request line. */
bool ota_is_nonce_request(const char *buf, size_t len);

/* Decode exactly 2*n hex digits (either case). False on any other input. */
bool ota_hex_decode(const char *hex, size_t hex_len, uint8_t *out, size_t n);

typedef enum {
    OTA_LEN_OK = 0,
    OTA_LEN_EMPTY,
    OTA_LEN_TOO_BIG,
} ota_len_result_t;

/* Flash erase granularity used by esp_ota_begin. */
#define OTA_SECTOR_SIZE 4096U

/* Largest accepted image is partition_size - 1 for a sector-multiple slot
 * (esp_ota_begin rounds the erase range up by one extra sector). */
ota_len_result_t ota_check_length(uint32_t len, uint32_t partition_size);
bool ota_first_byte_ok(uint8_t b);
bool ota_sha_equal(const uint8_t *a, const uint8_t *b);

/* ── End-of-upload verdict ──────────────────────────────────────────────────
 * The headers were authenticated up front; the received bytes are bound to
 * them here: the SHA-256 computed while streaming must equal the authenticated
 * X-SHA256 (constant-time compare). `received_ok` is false when the transfer or
 * a flash write failed. Anything but OK aborts: boot slot untouched, target
 * slot invalidated, no pending record. */
typedef enum {
    OTA_VERDICT_OK = 0,
    OTA_VERDICT_IO_ERROR,
    OTA_VERDICT_DIGEST_MISMATCH,
} ota_verdict_t;

ota_verdict_t ota_upload_verdict(bool received_ok, const ota_request_t *rq,
                                 const uint8_t computed_sha[OTA_SHA256_LEN]);

/* ── Boot state machine ─────────────────────────────────────────────────────
 * Persisted record (NVS "ota"/"rec"). After a successful upload the record
 * is PENDING for the new slot's flash offset. Every boot of that slot while
 * PENDING bumps attempts; the image becomes VALID once the self-check passes.
 * More than max_attempts pending boots roll back to the previous slot. */

#define OTA_STATE_VALID    0
#define OTA_STATE_PENDING  1
#define OTA_MAX_BOOT_ATTEMPTS 3

/* Layout version stored as the first byte of both NVS records. Any blob of
 * another size or version is discarded explicitly (no migration is needed so
 * far: version 1 is the first layout that ever shipped). */
#define OTA_REC_VERSION 1

typedef struct {
    uint8_t  version;        /* OTA_REC_VERSION */
    uint8_t  state;          /* OTA_STATE_* */
    uint8_t  attempts;       /* pending boots seen so far */
    uint32_t target_offset;  /* flash offset of the slot written by the OTA */
    uint32_t image_len;      /* length of the uploaded image (PENDING only) */
    uint8_t  image_sha[OTA_SHA256_LEN]; /* its SHA-256 (PENDING only) */
} ota_boot_rec_t;

/* Last-known-good record (NVS "ota"/"lkg"): the one slot a rollback may boot.
 * Rollback only happens when that slot still hashes (over `length` bytes) to
 * `sha`; anything else in the other slot (aborted or replayed uploads, which
 * keep a valid magic byte) is never booted. */
typedef struct {
    uint8_t  version;        /* OTA_REC_VERSION */
    uint32_t offset;
    uint32_t length;
    uint8_t  sha[OTA_SHA256_LEN];
} ota_lkg_rec_t;

/* The slot of a PENDING record, as a last-known-good record once it validated. */
ota_lkg_rec_t ota_lkg_from_pending(const ota_boot_rec_t *pending);

/* True only with a stored record for exactly this slot whose digest equals the
 * freshly computed one. */
bool ota_lkg_matches(const ota_lkg_rec_t *lkg, bool has_lkg, uint32_t slot_offset,
                     const uint8_t computed_sha[OTA_SHA256_LEN]);

/* ── Upload gate ────────────────────────────────────────────────────────────
 * Evaluated right after parsing, BEFORE any state change (stop flag, partition
 * lookup, esp_ota_begin which erases flash). The pre-auth HMAC covers the
 * X-SHA256 header value; the body is bound to it by the end-of-upload digest
 * comparison. Order: key, state, nonce (consumed here), auth, pending, busy. */
typedef enum {
    OTA_GATE_OK = 0,
    OTA_GATE_DISABLED,   /* 403: no usable key */
    OTA_GATE_STATE_BAD,  /* 503: OTA state in NVS unreadable (fail closed) */
    OTA_GATE_BAD_NONCE,  /* 403: nonce missing, expired, reused or unknown */
    OTA_GATE_BAD_AUTH,   /* 403 */
    OTA_GATE_PENDING,    /* 409: running image not validated yet (only good slot) */
    OTA_GATE_BUSY,       /* 409: another upload running */
} ota_gate_t;

ota_gate_t ota_upload_gate(ota_sha256_fn sha, const char *key, const ota_request_t *rq,
                           ota_nonce_state_t *nonce, uint32_t now_ms, bool state_ok, bool running_is_pending, bool busy);

typedef enum {
    OTA_BOOT_RUN = 0,          /* nothing pending: run normally */
    OTA_BOOT_RUN_PENDING,      /* pending image: run, validate, record changed */
    OTA_BOOT_ROLLBACK,         /* attempts exhausted: try to boot the previous slot */
} ota_boot_action_t;

/* Decide what app_main does. `running_offset` is the flash offset of the
 * running slot. Every boot of a pending image is counted at start, whatever the
 * reset reason (a bad image that browns out the rail must still roll back);
 * power-type resets are refunded later if the boot stays up (ota_refund_due).
 * `out` is the record to persist. For
 * OTA_BOOT_ROLLBACK `out` equals `in`: the record is NOT changed before the
 * boot slot is switched (see ota_rollback_plan). Unknown state values and a
 * record for a different slot are treated as VALID (callers reject unreadable
 * or insane records before this, see ota_boot_rec_sane). */
ota_boot_action_t ota_boot_decide(const ota_boot_rec_t *in, uint32_t running_offset,
                                  uint8_t max_attempts, ota_boot_rec_t *out);

/* Reset reasons (mirror of esp_reset_reason_t, kept here so the classification
 * is host-testable) and their class. */
typedef enum {
    OTA_RR_UNKNOWN = 0, OTA_RR_POWERON, OTA_RR_EXT, OTA_RR_SW, OTA_RR_PANIC,
    OTA_RR_INT_WDT, OTA_RR_TASK_WDT, OTA_RR_WDT, OTA_RR_DEEPSLEEP, OTA_RR_BROWNOUT,
    OTA_RR_OTHER
} ota_reset_reason_t;

typedef enum {
    OTA_RST_OTHER = 0,   /* software/panic/watchdog/unknown: a real failed boot */
    OTA_RST_POWER,       /* power-on, reset pin, brownout: maybe just a power cycle */
} ota_rst_kind_t;

ota_rst_kind_t ota_classify_reset(ota_reset_reason_t reason);

/* A power-type boot that then stays up for min_uptime_ms is not a failed boot
 * (the user switched the car off later): its attempt is refunded. A fast crash
 * or brownout loop never reaches that uptime, so it still rolls back. */
bool ota_refund_due(ota_rst_kind_t kind, uint32_t uptime_ms, uint32_t min_uptime_ms);

/* The record with one attempt given back (saturating at 0). */
ota_boot_rec_t ota_boot_refund(const ota_boot_rec_t *rec);

/* Parse an NVS blob into a record. Anything that is not exactly the current
 * layout is rejected (and the caller drops it): wrong size (old or future
 * layout, truncation), wrong version byte, or insane contents. */
typedef enum {
    OTA_REC_PARSE_OK = 0,
    OTA_REC_PARSE_BAD_SIZE,
    OTA_REC_PARSE_BAD_VERSION,
    OTA_REC_PARSE_INSANE,
} ota_rec_parse_t;

ota_rec_parse_t ota_rec_parse(const void *blob, size_t n, ota_boot_rec_t *out);
ota_rec_parse_t ota_lkg_parse(const void *blob, size_t n, ota_lkg_rec_t *out);

/* False for a record that must not be trusted (unknown state byte, absurd
 * attempt count): fail closed instead of defaulting to VALID. */
bool ota_boot_rec_sane(const ota_boot_rec_t *rec);

/* What to do after OTA_BOOT_ROLLBACK. `prev_proven`: the other slot matches the
 * last-known-good record; `switch_ok`: esp_ota_set_boot_partition(other)
 * succeeded (only attempted when prev_proven). The record is never rewritten
 * before the switch: after RESTART it still says PENDING for the slot we leave,
 * which the next boot (running the other slot) treats as stale. When staying,
 * the record keeps PENDING with attempts at the maximum (no loop, no
 * overflow). */
typedef enum {
    OTA_ROLLBACK_RESTART = 0,       /* boot slot switched: reboot now */
    OTA_ROLLBACK_REFUSED_STAY,      /* previous slot not proven good: keep running */
    OTA_ROLLBACK_SWITCH_FAILED_STAY /* switch failed: keep running */
} ota_rollback_result_t;

ota_rollback_result_t ota_rollback_plan(const ota_boot_rec_t *in, bool prev_proven,
                                        bool switch_ok, uint8_t max_attempts,
                                        ota_boot_rec_t *out);

ota_boot_rec_t ota_boot_pending(uint32_t target_offset, uint32_t image_len,
                                const uint8_t *image_sha /* may be NULL */);
ota_boot_rec_t ota_boot_valid(void);

/* ── Self-validation poll ───────────────────────────────────────────────────
 * Called periodically while the image is pending. The image is VALID once
 * WiFi is up AND the HTTP server listens continuously for soak_ms (inputs are
 * live, a drop restarts the soak); TIMEOUT (reboot, counts as a failed attempt)
 * when it is not ready at timeout_ms after boot. The timeout is only evaluated
 * while NOT ready, never in the middle of a soak. The car is deliberately not
 * required. */

typedef enum {
    OTA_VALIDATE_WAIT = 0,
    OTA_VALIDATE_OK,
    OTA_VALIDATE_TIMEOUT,
} ota_validate_result_t;

typedef struct {
    bool     ready;        /* condition held at the previous poll */
    uint32_t ready_since;  /* now_ms when it started to hold */
} ota_validate_state_t;

ota_validate_result_t ota_validate_poll(ota_validate_state_t *st, bool wifi_up,
                                        bool http_up, uint32_t now_ms,
                                        uint32_t soak_ms, uint32_t timeout_ms);

/* ── $STOP re-assertion during an upload ────────────────────────────────────
 * While an upload runs the UART task sends nothing but $STOP, immediately and
 * then every `period_ms`. */
typedef struct {
    bool     armed;
    uint32_t last_ms;
} ota_stop_timer_t;

/* True when a $STOP is due now (first call after reset, then every period). */
bool ota_stop_due(ota_stop_timer_t *t, uint32_t now_ms, uint32_t period_ms);

/* Self-heal after an unreadable boot record (OTA_REC_PARSE_* != OK): no
 * rollback and no pending state; the running image just has to pass the normal
 * validation soak, and only then is the record overwritten with VALID. */
typedef enum {
    OTA_HEAL_WAIT = 0,
    OTA_HEAL_COMMIT_VALID,   /* soak passed: overwrite the record, clear the lockout */
    OTA_HEAL_GIVE_UP,        /* soak never passed: leave the state bad */
} ota_heal_action_t;

ota_heal_action_t ota_heal_next(ota_validate_result_t validate);

/* Bounded retry of a failing persistent write (marking an image valid). Call
 * once per failure; returns true when `max` failures were reached (caller
 * restarts, or gives up, so the boot is counted and rollback stays possible).
 * `*log_now` is set only for the first failure and at exhaustion, so the log
 * is rate-limited instead of repeating every retry. */
bool ota_retry_failed(unsigned *fails, unsigned max, bool *log_now);

/* What to do once `OTA_VALIDATE_STORE_RETRIES` writes of VALID failed.
 * Restarting is only safe when this boot's attempt-counter write succeeded at
 * startup: otherwise the counter never persists, the restart loops forever and
 * no rollback can happen. Then (and in self-heal mode, which has no counter)
 * the task stays running instead. */
typedef enum {
    OTA_EXHAUST_RESTART = 0,
    OTA_EXHAUST_STAY,
} ota_exhaust_action_t;

ota_exhaust_action_t ota_exhaust_action(bool boot_counter_persisted, bool heal_mode);

/* The 30 s power-boot refund is skipped on the stay paths (rollback refused or
 * the boot switch failed) and when the attempts were already at the maximum at
 * boot: refunding there would delay a needed rollback retry by a boot. */
bool ota_refund_permitted(bool rollback_stay, uint8_t attempts_at_boot, uint8_t max_attempts);

/* ── Restart intent marker ──────────────────────────────────────────────────
 * On the ESP8266 esp_restart() is reported by the hardware as an EXTERNAL
 * reset (ROM "rst cause:2"; get_reset_reason() ignores the software hint), so
 * esp_reset_reason() cannot tell our own restarts from a reset-pin/power event.
 * Before every restart we issue, a marker is left in RTC no-init RAM; the next
 * boot reads and clears it. Power-on garbage never validates (magic plus its
 * bitwise inverse). */
#define OTA_INTENT_MAGIC 0x4F544152u /* "OTAR" */

typedef enum {
    OTA_INTENT_NONE = 0,
    OTA_INTENT_VALIDATE_TIMEOUT,
    OTA_INTENT_STORE_EXHAUSTED,
    OTA_INTENT_ROLLBACK,
    OTA_INTENT_OTA_REBOOT,
    OTA_INTENT_OTHER,       /* non-OTA restarts (credential change) */
} ota_intent_kind_t;

typedef struct {
    uint32_t magic;
    uint32_t kind;          /* ota_intent_kind_t */
    uint32_t magic_inv;     /* ~magic */
} ota_intent_t;

void ota_intent_make(ota_intent_t *m, ota_intent_kind_t kind);
bool ota_intent_valid(const ota_intent_t *m);

/* Classify a boot: a valid intent marker means our own software restart (a
 * real boot, never refunded) whatever the chip reports (EXT on ESP8266). */
ota_rst_kind_t ota_classify_boot(bool intent_valid, ota_reset_reason_t reason);
