#include "http_server.h"
#include "app_config.h"
#include "web_ui.h"
#include "ota_logic.h"
#include "ota_update.h"
#include "ota_key.h"

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <errno.h>

static const char *TAG = "http";

static volatile bool s_listening = false;
static TaskHandle_t s_task = NULL;

TaskHandle_t http_server_task_handle(void)
{
    return s_task;
}

bool http_server_is_listening(void)
{
    return s_listening;
}

/* ── Helpers ──────────────────────────────────────────────────────────────── */

/* Read HTTP request headers into caller's buffer until blank line or timeout.
 * Returns bytes read, or -1 on error/timeout with no data. */
static int read_request(int fd, char *buf, size_t buf_size)
{
    struct timeval tv = { .tv_sec = 3, .tv_usec = 0 };
    setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

    int pos = 0;
    while (1) {
        int n = recv(fd, buf + pos, (int)(buf_size - 1) - pos, 0);
        if (n <= 0) { pos = (pos > 0) ? pos : -1; break; }
        pos += n;
        if (pos >= 4) {
            buf[pos] = '\0';
            if (strstr(buf, "\r\n\r\n") || strstr(buf, "\n\n")) break;
        }
        if (pos >= (int)buf_size - 1) break;
    }
    if (pos > 0) buf[pos] = '\0';

    tv.tv_sec = 0;
    setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    return pos;
}

static void send_error(int fd, int code, const char *reason, const char *msg)
{
    char out[160];
    int n = snprintf(out, sizeof(out),
        "HTTP/1.1 %d %s\r\nContent-Type: text/plain\r\nContent-Length: %u\r\n"
        "Connection: close\r\n\r\n%s\n", code, reason, (unsigned)strlen(msg) + 1U, msg);
    if (n > 0 && (size_t)n < sizeof(out)) send(fd, out, (size_t)n, 0);
}

/* POST /ota: returns true when the request was an OTA one and was answered. */
static bool try_ota(int fd, const char *req, int req_len)
{
    ota_request_t rq;
    ota_parse_result_t pr = ota_parse_request(req, (size_t)req_len, &rq);
    if (pr == OTA_PARSE_NOT_OTA) {
        return false;
    }
    if (!ota_key_usable(ota_key())) { /* fail closed: no usable key, no OTA */
        send_error(fd, 403, "Forbidden", "OTA disabled: no OTA_KEY configured");
        return true;
    }
    switch (pr) {
    case OTA_PARSE_NOT_OTA:
        return false;
    case OTA_PARSE_OK:
        ota_handle_upload(fd, &rq, (const uint8_t *)req + rq.body_offset,
                          (size_t)req_len - rq.body_offset);
        break;
    case OTA_PARSE_INCOMPLETE:
        send_error(fd, 431, "Request Header Fields Too Large", "incomplete or oversized headers");
        break;
    case OTA_PARSE_NO_SHA:
        send_error(fd, 400, "Bad Request", "X-SHA256 header required");
        break;
    case OTA_PARSE_NO_AUTH:
        send_error(fd, 401, "Unauthorized", "X-OTA-Auth header required");
        break;
    case OTA_PARSE_NO_LENGTH:
        send_error(fd, 411, "Length Required", "Content-Length required (no chunked)");
        break;
    default:
        send_error(fd, 400, "Bad Request", "malformed request");
        break;
    }
    return true;
}

/* Close after an error/short reply without losing it to a TCP reset: half-close
 * the send side, then swallow what the client is still sending for a bounded
 * time/size (a client streaming a firmware image would otherwise get an RST
 * for unread data and may never see the 4xx). */
#define DRAIN_MAX_BYTES  4096
#define DRAIN_MAX_MS     1000
static void close_after_reply(int fd)
{
    shutdown(fd, SHUT_WR);
    struct timeval tv = { .tv_sec = 0, .tv_usec = 200000 };
    setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    uint32_t start = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
    char tmp[128];
    int total = 0;
    while (total < DRAIN_MAX_BYTES &&
           (uint32_t)((uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS) - start) < DRAIN_MAX_MS) {
        int n = recv(fd, tmp, sizeof(tmp), 0);
        if (n <= 0) break;
        total += n;
    }
    close(fd);
}

static const char RESP_405[] =
    "HTTP/1.1 405 Method Not Allowed\r\n"
    "Allow: GET, POST\r\n"
    "Content-Length: 0\r\n"
    "Connection: close\r\n"
    "\r\n";

/* ── Server task ──────────────────────────────────────────────────────────── */

static void http_server_task(void *arg)
{
    (void)arg;

    int server_fd = socket(AF_INET, SOCK_STREAM, 0);
    if (server_fd < 0) {
        ESP_LOGE(TAG, "socket() failed: %d", errno);
        vTaskDelete(NULL);
        return;
    }

    int yes = 1;
    setsockopt(server_fd, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));

    struct sockaddr_in addr = {
        .sin_family      = AF_INET,
        .sin_port        = htons(HTTP_PORT),
        .sin_addr.s_addr = htonl(INADDR_ANY),
    };
    if (bind(server_fd, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
        ESP_LOGE(TAG, "bind() failed: %d", errno);
        close(server_fd);
        vTaskDelete(NULL);
        return;
    }
    if (listen(server_fd, 2) < 0) { /* backlog 2: second browser tab queued */
        ESP_LOGE(TAG, "listen() failed: %d", errno);
        s_listening = false;
        close(server_fd);
        vTaskDelete(NULL);
        return;
    }
    s_listening = true;
    ESP_LOGI(TAG, "Listening on port %d", HTTP_PORT);

    size_t page_len = strlen(PAGE_HTML);

    for (;;) {
        int client_fd = accept(server_fd, NULL, NULL);
        if (client_fd < 0) {
            ESP_LOGW(TAG, "accept() error: %d", errno);
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }

        int nd = 1;
        setsockopt(client_fd, IPPROTO_TCP, TCP_NODELAY, &nd, sizeof(nd));

        static char req[HTTP_REQ_MAX]; /* HTTP task only; OTA headers need more than 256 */
        int req_len = read_request(client_fd, req, sizeof(req));

        if (req_len > 0 && ota_is_nonce_request(req, (size_t)req_len)) {
            ota_handle_nonce(client_fd);
            close_after_reply(client_fd);
            continue;
        }
        if (req_len > 0 && try_ota(client_fd, req, req_len)) {
            close_after_reply(client_fd);
            continue;
        }

        /* Reject non-GET methods */
        if (req_len < 4 || memcmp(req, "GET ", 4) != 0) {
            send(client_fd, RESP_405, sizeof(RESP_405) - 1, 0);
            close_after_reply(client_fd);
            continue;
        }

        /* Send HTTP response header */
        char hdr[128];
        int hdr_len = snprintf(hdr, sizeof(hdr),
            "HTTP/1.1 200 OK\r\n"
            "Content-Type: text/html; charset=utf-8\r\n"
            "Content-Length: %u\r\n"
            "Connection: close\r\n"
            "\r\n",
            (unsigned)page_len);
        if (send(client_fd, hdr, hdr_len, 0) < 0) {
            close(client_fd);
            continue;
        }

        /* Stream PAGE_HTML in chunks to avoid blocking for 25KB at once */
        const char *p = PAGE_HTML;
        size_t remaining = page_len;
        while (remaining > 0) {
            size_t chunk = remaining < HTTP_CHUNK_SIZE ? remaining : HTTP_CHUNK_SIZE;
            int sent = send(client_fd, p, chunk, 0);
            if (sent <= 0) break;
            p += sent;
            remaining -= sent;
        }

        close(client_fd);
    }
}

/* ── Public API ───────────────────────────────────────────────────────────── */

void http_server_start(void)
{
    xTaskCreate(http_server_task, "http", STACK_HTTP, NULL, PRI_HTTP, &s_task);
}
