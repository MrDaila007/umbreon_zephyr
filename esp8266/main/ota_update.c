#include "ota_update.h"
#include "ota_boot.h"
#include "ota_key.h"
#include "app_config.h"
#include "shared_state.h"
#include "ws_server.h"

#include "esp_log.h"
#include "esp_system.h"
#include "esp_ota_ops.h"
#include "mbedtls/sha256.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>

static const char *TAG = "ota";

/* Heap block allocated per upload, freed afterwards: the idle RAM cost of OTA
 * is zero. */
typedef struct {
    mbedtls_sha256_context sha;
    uint8_t                buf[OTA_CHUNK_SIZE];
} ota_work_t;

static void sha256_oneshot(const uint8_t *data, size_t len, uint8_t out[OTA_SHA256_LEN])
{
    mbedtls_sha256_ret(data, len, out, 0);
}

static volatile bool s_busy = false;

static void respond(int fd, int code, const char *reason, const char *msg);

/* Single outstanding upload nonce; touched by the HTTP task only. */
static ota_nonce_state_t s_nonce;

static uint32_t now_ms(void)
{
    return (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
}

void ota_handle_nonce(int fd)
{
    if (!ota_key_usable(ota_key())) {
        respond(fd, 403, "Forbidden", "OTA disabled: no OTA_KEY configured");
        return;
    }
    if (!ota_boot_state_ok()) {
        respond(fd, 503, "Service Unavailable", "OTA state unreadable, refusing updates");
        return;
    }
    if (!ota_nonce_may_issue(&s_nonce, now_ms(), OTA_NONCE_MIN_GAP_MS)) {
        static const char busy[] =
            "HTTP/1.1 429 Too Many Requests\r\nRetry-After: 1\r\nContent-Type: text/plain\r\n"
            "Content-Length: 19\r\nConnection: close\r\n\r\nnonce rate limited\n";
        send(fd, busy, sizeof(busy) - 1, 0);
        return;
    }
    /* Hygiene: do not hand out raw RNG output. Mix three separate hardware RNG
     * reads, the tick counter and the previous nonce through SHA-256 and keep
     * 16 bytes. */
    uint8_t mix[3 * OTA_NONCE_LEN + 4 + OTA_NONCE_LEN];
    esp_fill_random(mix, 3 * OTA_NONCE_LEN);
    uint32_t t = now_ms();
    memcpy(mix + 3 * OTA_NONCE_LEN, &t, 4);
    memcpy(mix + 3 * OTA_NONCE_LEN + 4, s_nonce.val, OTA_NONCE_LEN);
    uint8_t digest[OTA_SHA256_LEN];
    sha256_oneshot(mix, sizeof(mix), digest);
    uint8_t rnd[OTA_NONCE_LEN];
    memcpy(rnd, digest, OTA_NONCE_LEN);
    memset(mix, 0, sizeof(mix));
    ota_nonce_issue(&s_nonce, rnd, now_ms());
    char hex[2 * OTA_NONCE_LEN + 1];
    for (size_t i = 0; i < OTA_NONCE_LEN; i++) {
        static const char d[] = "0123456789abcdef";
        hex[2 * i] = d[rnd[i] >> 4];
        hex[2 * i + 1] = d[rnd[i] & 0xF];
    }
    hex[2 * OTA_NONCE_LEN] = '\0';
    respond(fd, 200, "OK", hex);
}

static void respond(int fd, int code, const char *reason, const char *msg)
{
    char out[192];
    int n = snprintf(out, sizeof(out),
        "HTTP/1.1 %d %s\r\nContent-Type: text/plain\r\nContent-Length: %u\r\n"
        "Connection: close\r\n\r\n%s\n",
        code, reason, (unsigned)strlen(msg) + 1U, msg);
    if (n > 0 && (size_t)n < sizeof(out)) {
        send(fd, out, (size_t)n, 0);
    }
}

static void announce(const char *text)
{
    ws_announce(text); /* the WS task sends it: never touch client sockets from here */
}

/* `slot` (may be NULL) is made unbootable: an aborted or rejected upload leaves
 * partial bytes, possibly with a valid magic byte, in the inactive slot. */
static void fail(int fd, const esp_partition_t *slot, int code, const char *reason,
                 const char *msg)
{
    ota_boot_invalidate_slot(slot);
    char line[96];
    snprintf(line, sizeof(line), "# OTA: failed: %s", msg);
    respond(fd, code, reason, msg);
    g_ota_active = false;
    announce(line);
    ota_announce_stack("http", NULL);
    ESP_LOGE(TAG, "upload failed: %s", msg);
}

static void to_hex(const uint8_t *in, char *out)
{
    static const char d[] = "0123456789abcdef";
    for (size_t i = 0; i < OTA_SHA256_LEN; i++) {
        out[2 * i] = d[in[i] >> 4];
        out[2 * i + 1] = d[in[i] & 0xF];
    }
    out[2 * OTA_SHA256_LEN] = '\0';
}

void ota_handle_upload(int fd, const ota_request_t *rq, const uint8_t *prefix,
                       size_t prefix_len)
{
    /* Gate FIRST, before any state change (stop flag, partition lookup,
     * esp_ota_begin which erases flash): key present, HMAC over the X-SHA256
     * value valid, running image validated (it is the only known-good slot and
     * must never be overwritten while pending), no other upload running. */
    switch (ota_upload_gate(sha256_oneshot, ota_key(), rq, &s_nonce, now_ms(), ota_boot_state_ok(),
                       ota_boot_is_pending(), s_busy)) {
    case OTA_GATE_OK:
        break;
    case OTA_GATE_DISABLED:
        respond(fd, 403, "Forbidden", "OTA disabled: no OTA_KEY configured");
        return;
    case OTA_GATE_STATE_BAD:
        respond(fd, 503, "Service Unavailable", "OTA state unreadable, refusing updates");
        return;
    case OTA_GATE_BAD_NONCE:
        respond(fd, 403, "Forbidden", "nonce missing, expired or already used (GET /ota/nonce)");
        return;
    case OTA_GATE_BAD_AUTH:
        respond(fd, 403, "Forbidden", "authentication failed");
        return;
    case OTA_GATE_PENDING:
        respond(fd, 409, "Conflict", "running image not validated yet");
        return;
    default:
        respond(fd, 409, "Conflict", "another update is in progress");
        return;
    }
    s_busy = true;

    const esp_partition_t *part = esp_ota_get_next_update_partition(NULL);
    if (part == NULL) {
        respond(fd, 500, "Internal Server Error", "no update partition (old partition table?)");
        goto done;
    }
    ota_len_result_t lc = ota_check_length(rq->content_length, part->size);
    if (lc == OTA_LEN_EMPTY) {
        respond(fd, 400, "Bad Request", "empty image");
        goto done;
    }
    if (lc == OTA_LEN_TOO_BIG) {
        respond(fd, 413, "Payload Too Large", "image larger than the update partition");
        goto done;
    }

    ota_work_t *w = malloc(sizeof(*w));
    if (w == NULL) {
        respond(fd, 503, "Service Unavailable", "out of memory");
        goto done;
    }

    struct timeval tv = { .tv_sec = OTA_RECV_TIMEOUT_S, .tv_usec = 0 };
    setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

    /* First chunk: the body bytes that arrived with the headers, else recv */
    size_t have = prefix_len < rq->content_length ? prefix_len : rq->content_length;
    if (have > sizeof(w->buf)) {
        have = sizeof(w->buf);
    }
    memcpy(w->buf, prefix, have);
    if (have == 0) {
        int n = recv(fd, w->buf, 1, 0);
        if (n <= 0) {
            respond(fd, 408, "Request Timeout", "no body received");
            free(w);
            goto done;
        }
        have = (size_t)n;
    }
    if (!ota_first_byte_ok(w->buf[0])) {
        respond(fd, 422, "Unprocessable Entity", "not an ESP image (bad magic byte)");
        free(w);
        goto done;
    }

    /* The rollback target must be provable: record/refresh the digest of the
     * running image before anything is erased. */
    if (ota_boot_ensure_lkg() != ESP_OK) {
        respond(fd, 500, "Internal Server Error", "cannot record the running image");
        free(w);
        goto done;
    }

    /* From here on the flash is modified. Order matters: g_ota_active first (the
     * WS task then stops enqueueing, the UART task sends nothing but $STOP),
     * then flush what was already queued, then the first $STOP; the UART task
     * re-asserts it every OTA_STOP_REASSERT_MS for the whole upload. */
    g_ota_active = true;
    xQueueReset(g_cmd_queue);
    g_stop_pending = true;
    announce("# OTA: begin");

    esp_ota_handle_t handle;
    esp_err_t err = esp_ota_begin(part, rq->content_length, &handle);
    if (err != ESP_OK) {
        fail(fd, part, 500, "Internal Server Error", "esp_ota_begin failed");
        free(w);
        goto done;
    }
    mbedtls_sha256_init(&w->sha);
    mbedtls_sha256_starts_ret(&w->sha, 0);

    uint32_t got = 0;
    uint32_t deadline = now_ms() + OTA_TOTAL_TIMEOUT_MS;
    const char *why = NULL;
    for (;;) {
        mbedtls_sha256_update_ret(&w->sha, w->buf, have);
        if (esp_ota_write(handle, w->buf, have) != ESP_OK) {
            why = "flash write failed";
            break;
        }
        got += (uint32_t)have;
        if (got >= rq->content_length) {
            break;
        }
        if ((int32_t)(now_ms() - deadline) > 0) {
            why = "upload took too long";
            break;
        }
        size_t want = rq->content_length - got;
        if (want > sizeof(w->buf)) {
            want = sizeof(w->buf);
        }
        int n = recv(fd, w->buf, want, 0);
        if (n <= 0) {
            why = "upload stalled or connection lost";
            break;
        }
        have = (size_t)n;
    }

    uint8_t digest[OTA_SHA256_LEN];
    mbedtls_sha256_finish_ret(&w->sha, digest);
    mbedtls_sha256_free(&w->sha);
    free(w);

    /* The pre-auth HMAC authenticated rq->sha; binding the received bytes to
     * it is this constant-time digest comparison (replayed headers with a
     * different body fail here). */
    if (ota_upload_verdict(why == NULL, rq, digest) == OTA_VERDICT_DIGEST_MISMATCH) {
        why = "sha256 mismatch";
    }
    /* On any failure esp_ota_end is called only to free the OTA handle (SDK
     * 3.4 has no esp_ota_abort); it never changes the boot partition. */
    if (why != NULL) {
        esp_ota_end(handle);
        fail(fd, part, 422, "Rejected", why);
        goto done;
    }
    err = esp_ota_end(handle);
    if (err != ESP_OK) {
        fail(fd, part, 422, "Rejected", "image validation failed");
        goto done;
    }

    /* Record PENDING before switching the boot slot: a stale record for a
     * slot that never became the boot slot is ignored by ota_boot_decide. */
    if (ota_boot_set_pending(part, got, digest) != ESP_OK) {
        fail(fd, part, 500, "Internal Server Error", "cannot store OTA state");
        goto done;
    }
    if (esp_ota_set_boot_partition(part) != ESP_OK) {
        fail(fd, part, 500, "Internal Server Error", "cannot select new boot slot");
        goto done;
    }

    char hex[2 * OTA_SHA256_LEN + 1];
    to_hex(digest, hex);
    char msg[128];
    snprintf(msg, sizeof(msg), "OK %u bytes sha256=%s, rebooting", (unsigned)got, hex);
    respond(fd, 200, "OK", msg);
    announce("# OTA: ok, rebooting");
    ota_announce_stack("http", NULL);
    close(fd);
    vTaskDelay(pdMS_TO_TICKS(500));
    ota_restart(OTA_INTENT_OTA_REBOOT);

done:
    s_busy = false;
}
