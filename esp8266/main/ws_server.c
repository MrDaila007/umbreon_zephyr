#include "ws_server.h"
#include "ws_handshake.h"
#include "shared_state.h"
#include "app_config.h"
#include "bridge_cmd.h"
#include "ota_boot.h"
#include "bridge_version.h"
#include "status_format.h"

#include "esp_system.h"

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include <string.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <fcntl.h>
#include <errno.h>

static const char *TAG = "ws";

/* "<prefix><ESP label> heap=<free>/<min>" into out; the heap suffix is
 * dropped if it does not fit. Returns the text length. */
#define WS_HELLO_MAX 112

static uint16_t format_with_heap(char *out, size_t cap, const char *prefix)
{
    int n = snprintf(out, cap, "%s%s", prefix, ESP_VERSION_LABEL);
    if (n < 0 || (size_t)n >= cap) {
        out[0] = '\0';
        return 0;
    }
    char suffix[HEAP_SUFFIX_MAX];
    int m = heap_suffix_format(suffix, sizeof(suffix), esp_get_free_heap_size(),
                               esp_get_minimum_free_heap_size());
    if (m > 0 && (size_t)(n + m) < cap) {
        memcpy(out + n, suffix, (size_t)m + 1);
        n += m;
    }
    return (uint16_t)n;
}

/* ── Announce queue (status lines from other tasks) ───────────────────────── */

typedef struct {
    char    text[WS_ANN_MAX];
    uint8_t len;
} ws_ann_t;

static QueueHandle_t s_ann_queue = NULL;

void ws_announce_init(void)
{
    s_ann_queue = xQueueCreate(4, sizeof(ws_ann_t));
}

void ws_announce(const char *text)
{
    if (s_ann_queue == NULL) return;
    ws_ann_t a;
    size_t n = strlen(text);
    if (n > WS_ANN_MAX - 1) n = WS_ANN_MAX - 1;
    memcpy(a.text, text, n);
    a.text[n] = '\0';
    a.len = (uint8_t)n;
    xQueueSend(s_ann_queue, &a, 0);
}

/* ── Client registry ──────────────────────────────────────────────────────── */

static int s_ws_fds[WS_MAX_CLIENTS];

static void registry_init(void)
{
    for (int i = 0; i < WS_MAX_CLIENTS; i++) s_ws_fds[i] = -1;
}

static void ws_add_client(int fd)
{
    xSemaphoreTake(g_ws_clients_mutex, portMAX_DELAY);
    for (int i = 0; i < WS_MAX_CLIENTS; i++) {
        if (s_ws_fds[i] == -1) {
            s_ws_fds[i] = fd;
            break;
        }
    }
    /* Count active */
    int count = 0;
    for (int i = 0; i < WS_MAX_CLIENTS; i++) if (s_ws_fds[i] != -1) count++;
    xSemaphoreGive(g_ws_clients_mutex);

    g_ws_has_client = (count > 0);
    g_led_state = LED_STATE_CLIENT_IDLE;
    ESP_LOGI(TAG, "WS client added fd=%d (total=%d)", fd, count);
}

static void ws_remove_client(int fd)
{
    xSemaphoreTake(g_ws_clients_mutex, portMAX_DELAY);
    for (int i = 0; i < WS_MAX_CLIENTS; i++) {
        if (s_ws_fds[i] == fd) s_ws_fds[i] = -1;
    }
    int count = 0;
    for (int i = 0; i < WS_MAX_CLIENTS; i++) if (s_ws_fds[i] != -1) count++;
    xSemaphoreGive(g_ws_clients_mutex);

    g_ws_has_client = (count > 0);
    if (!g_ws_has_client) {
        g_led_state = LED_STATE_READY;
    }
    ESP_LOGI(TAG, "WS client removed fd=%d (total=%d)", fd, count);
}

/* ── Public broadcast ─────────────────────────────────────────────────────── */

void ws_broadcast(const char *text, uint16_t len)
{
    xSemaphoreTake(g_ws_clients_mutex, portMAX_DELAY);
    for (int i = 0; i < WS_MAX_CLIENTS; i++) {
        if (s_ws_fds[i] == -1) continue;
        int r = ws_send_text(s_ws_fds[i], text, len);
        if (r > 0) {
            /* Socket buffer full (e.g. $DBG:2, $BBOX): drop this line for
             * this client only, keep the connection (and its $DRV stream). */
            g_ws_frame_drops++;
        } else if (r < 0) {
            /* Client gone — close and clear slot */
            close(s_ws_fds[i]);
            s_ws_fds[i] = -1;
            ESP_LOGW(TAG, "Removed dead WS client during broadcast");
        }
    }
    /* Recount after potential removals */
    int count = 0;
    for (int i = 0; i < WS_MAX_CLIENTS; i++) if (s_ws_fds[i] != -1) count++;
    xSemaphoreGive(g_ws_clients_mutex);

    g_ws_has_client = (count > 0);
}

/* ── Server task ──────────────────────────────────────────────────────────── */

static void ws_server_task(void *arg)
{
    (void)arg;
    registry_init();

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
        .sin_port        = htons(WS_PORT),
        .sin_addr.s_addr = htonl(INADDR_ANY),
    };
    if (bind(server_fd, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
        ESP_LOGE(TAG, "bind() failed: %d", errno);
        close(server_fd);
        vTaskDelete(NULL);
        return;
    }
    listen(server_fd, WS_MAX_CLIENTS);

    /* Make server_fd non-blocking for select()-based accept */
    fcntl(server_fd, F_SETFL, O_NONBLOCK);

    ESP_LOGI(TAG, "Listening on port %d", WS_PORT);

    for (;;) {
        /* Build fd_set: server + all active clients */
        fd_set rfds;
        FD_ZERO(&rfds);
        FD_SET(server_fd, &rfds);
        int maxfd = server_fd;

        xSemaphoreTake(g_ws_clients_mutex, portMAX_DELAY);
        for (int i = 0; i < WS_MAX_CLIENTS; i++) {
            if (s_ws_fds[i] != -1) {
                FD_SET(s_ws_fds[i], &rfds);
                if (s_ws_fds[i] > maxfd) maxfd = s_ws_fds[i];
            }
        }
        xSemaphoreGive(g_ws_clients_mutex);

        struct timeval tv = { .tv_sec = 0, .tv_usec = 20000 }; /* 20ms */
        int sel = select(maxfd + 1, &rfds, NULL, NULL, &tv);

        /* Use do-while(0) so we can break out to the broadcast drain
         * on select error, skipping accept/receive handling. */
        do {
            if (sel < 0) {
                ESP_LOGW(TAG, "select() error: %d", errno);
                vTaskDelay(pdMS_TO_TICKS(10));
                break; /* skip to broadcast drain */
            }

            /* ── Accept new connections ──────────────────────────────────── */
            if (FD_ISSET(server_fd, &rfds)) {
                int client_fd = accept(server_fd, NULL, NULL);
                if (client_fd >= 0) {
                    int count = 0;
                    xSemaphoreTake(g_ws_clients_mutex, portMAX_DELAY);
                    for (int i = 0; i < WS_MAX_CLIENTS; i++)
                        if (s_ws_fds[i] != -1) count++;
                    xSemaphoreGive(g_ws_clients_mutex);

                    if (count >= WS_MAX_CLIENTS) {
                        ESP_LOGW(TAG, "Max WS clients, rejecting fd=%d", client_fd);
                        close(client_fd);
                    } else {
                        int nd = 1;
                        setsockopt(client_fd, IPPROTO_TCP, TCP_NODELAY, &nd, sizeof(nd));
                        fcntl(client_fd, F_SETFL, 0); /* blocking for handshake */
                        if (ws_do_handshake(client_fd) == 0) {
                            ws_add_client(client_fd);
                            char welcome[WS_HELLO_MAX];
                            uint16_t wl = format_with_heap(welcome, sizeof(welcome),
                                "# Umbreon WiFi Bridge \xe2\x80\x94 connected, ESP=");
                            ws_send_text(client_fd, welcome, wl);
                            fcntl(client_fd, F_SETFL, O_NONBLOCK);
                        } else {
                            close(client_fd);
                        }
                    }
                }
            }

            /* ── Receive from active clients ─────────────────────────────── */
            {
                int snapshot[WS_MAX_CLIENTS];
                xSemaphoreTake(g_ws_clients_mutex, portMAX_DELAY);
                memcpy(snapshot, s_ws_fds, sizeof(snapshot));
                xSemaphoreGive(g_ws_clients_mutex);

                for (int i = 0; i < WS_MAX_CLIENTS; i++) {
                    int fd = snapshot[i];
                    if (fd == -1 || !FD_ISSET(fd, &rfds)) continue;

                    char frame_buf[CMD_SIZE];
                    uint16_t frame_len = 0;
                    fcntl(fd, F_SETFL, 0); /* blocking for frame read */
                    int ret = ws_recv_frame(fd, frame_buf, sizeof(frame_buf), &frame_len);
                    fcntl(fd, F_SETFL, O_NONBLOCK);

                    if (ret < 0) {
                        ws_remove_client(fd);
                        close(fd);
                    } else if (frame_len > 0) {
                        if (bridge_cmd_is_stop(frame_buf, frame_len)) {
                            g_stop_pending = true; /* bypasses the queue */
                        } else if (g_ota_active) {
                            /* firmware upload in progress: nothing reaches the car */
                            g_cmd_drops++;
                        } else if (bridge_cmd_is_otastate(frame_buf, frame_len)) {
                            char d[WS_ANN_MAX + 16];
                            ota_boot_diag(d, sizeof(d));
                            ws_send_text(fd, d, (uint16_t)strlen(d));
                        } else if (bridge_cmd_is_espver(frame_buf, frame_len)) {
                            /* bridge-local query: answer this client only */
                            char ver[WS_HELLO_MAX];
                            uint16_t vl = format_with_heap(ver, sizeof(ver), "#ESPVER:");
                            ws_send_text(fd, ver, vl);
                        } else {
                            static cmd_t cmd; /* WS task only: keep it off the stack */
                            cmd.len = frame_len;
                            memcpy(cmd.data, frame_buf, frame_len);
                            cmd.data[frame_len] = '\0';
                            if (xQueueSend(g_cmd_queue, &cmd, 0) != pdTRUE) {
                                g_cmd_drops++;
                            }
                        }
                    }
                }
            }
        } while (0);

        /* ── Announce lines from other tasks (OTA status): sent here only ─ */
        if (s_ann_queue != NULL) {
            ws_ann_t a;
            while (xQueueReceive(s_ann_queue, &a, 0) == pdTRUE) {
                ws_broadcast(a.text, a.len);
            }
        }

        /* ── Drain broadcast queue → send to all WS clients ─────────────── */
        {
            uart_line_t msg;
            while (xQueueReceive(g_line_queue_ws, &msg, 0) == pdTRUE) {
                /* telemetry fan-out is paused during an OTA upload: it costs
                 * lwIP buffers the upload needs; lines are discarded */
                if (!g_ota_active) ws_broadcast(msg.data, msg.len);
            }
        }
    }
}

/* ── Public API ───────────────────────────────────────────────────────────── */

void ws_server_start(void)
{
    xTaskCreate(ws_server_task, "ws", STACK_WS, NULL, PRI_WS, NULL);
}
