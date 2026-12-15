#include "unity/unity.h"
#include "bridge_cmd.h"
#include "ws_handshake.h"
#include <errno.h>
#include <string.h>

/* ── $STOP detection: STOP bypasses the command queue (UMB-33) ─────────── */

void test_bridge_stop_exact(void)
{
    TEST_ASSERT_TRUE(bridge_cmd_is_stop("$STOP", 5));
    TEST_ASSERT_TRUE(bridge_cmd_is_stop("$STOP\r\n", 7));
    TEST_ASSERT_TRUE(bridge_cmd_is_stop("$STOP\n", 6));
}

void test_bridge_stop_rejects_others(void)
{
    TEST_ASSERT_FALSE(bridge_cmd_is_stop("$STO", 4));
    TEST_ASSERT_FALSE(bridge_cmd_is_stop("$STOPX", 6));
    TEST_ASSERT_FALSE(bridge_cmd_is_stop(" $STOP", 6));
    TEST_ASSERT_FALSE(bridge_cmd_is_stop("$STATUS", 7));
    TEST_ASSERT_FALSE(bridge_cmd_is_stop("", 0));
    TEST_ASSERT_FALSE(bridge_cmd_is_stop("$STOP\r\n$START", 14));
}

/* The STOP line starts with CRLF so a partial line already in the car's
 * assembler is terminated first and cannot swallow the STOP. */
void test_bridge_stop_line_terminates_partial_line(void)
{
    TEST_ASSERT_EQUAL_STRING("\r\n$STOP\r\n", BRIDGE_STOP_LINE);
}

/* ── Command framing: one buffer, one uart_write_bytes() ───────────────── */

void test_bridge_frame_appends_crlf(void)
{
    char out[16];
    TEST_ASSERT_EQUAL_UINT16(7, bridge_cmd_frame("$PING", 5, out, sizeof(out)));
    TEST_ASSERT_EQUAL_MEMORY("$PING\r\n", out, 7);
}

void test_bridge_frame_strips_client_line_end(void)
{
    char out[16];
    TEST_ASSERT_EQUAL_UINT16(7, bridge_cmd_frame("$PING\r\n", 7, out, sizeof(out)));
    TEST_ASSERT_EQUAL_MEMORY("$PING\r\n", out, 7);
}

void test_bridge_frame_rejects_embedded_line_break_and_nul(void)
{
    char out[32];
    TEST_ASSERT_EQUAL_UINT16(0, bridge_cmd_frame("$SET:KP=1\n$SAVE", 16, out, sizeof(out)));
    TEST_ASSERT_EQUAL_UINT16(0, bridge_cmd_frame("$SET:KP=1\r$SAVE", 16, out, sizeof(out)));
    TEST_ASSERT_EQUAL_UINT16(0, bridge_cmd_frame("$PI\0NG", 6, out, sizeof(out)));
}

void test_bridge_frame_rejects_empty(void)
{
    char out[8];
    TEST_ASSERT_EQUAL_UINT16(0, bridge_cmd_frame("", 0, out, sizeof(out)));
    TEST_ASSERT_EQUAL_UINT16(0, bridge_cmd_frame("\r\n", 2, out, sizeof(out)));
}

void test_bridge_frame_capacity(void)
{
    char out[7];
    TEST_ASSERT_EQUAL_UINT16(7, bridge_cmd_frame("$PING", 5, out, sizeof(out))); /* exact */
    TEST_ASSERT_EQUAL_UINT16(0, bridge_cmd_frame("$PINGS", 6, out, sizeof(out)));
}

/* The car accepts lines of up to 511 characters: so must the bridge. */
void test_bridge_cmd_size_matches_car_line_limit(void)
{
    TEST_ASSERT_EQUAL_INT(512, CMD_SIZE);
    static char cmd[511], out[CMD_SIZE + 2];
    memset(cmd, 'A', sizeof(cmd));
    cmd[0] = '$';
    TEST_ASSERT_EQUAL_UINT16(513, bridge_cmd_frame(cmd, sizeof(cmd), out, sizeof(out)));
}

/* ── WebSocket send: full frame in one send(), EAGAIN drops the frame ──── */

void test_ws_frame_build_small(void)
{
    uint8_t out[16];
    TEST_ASSERT_EQUAL_INT(7, ws_build_text_frame(out, sizeof(out), "hello", 5));
    TEST_ASSERT_EQUAL_HEX8(0x81, out[0]);
    TEST_ASSERT_EQUAL_HEX8(5, out[1]);
    TEST_ASSERT_EQUAL_MEMORY("hello", out + 2, 5);
}

void test_ws_frame_build_extended(void)
{
    static uint8_t out[4 + 511];
    static char text[511];
    memset(text, 'x', sizeof(text));
    TEST_ASSERT_EQUAL_INT(515, ws_build_text_frame(out, sizeof(out), text, 511));
    TEST_ASSERT_EQUAL_HEX8(126, out[1]);
    TEST_ASSERT_EQUAL_HEX8(0x01, out[2]);
    TEST_ASSERT_EQUAL_HEX8(0xFF, out[3]);
    TEST_ASSERT_EQUAL_INT(-1, ws_build_text_frame(out, 514, text, 511));
}

void test_ws_send_classify(void)
{
    TEST_ASSERT_EQUAL_INT(WS_SEND_OK, ws_classify_send(10, 0, 10));
    TEST_ASSERT_EQUAL_INT(WS_SEND_SKIPPED, ws_classify_send(-1, EAGAIN, 10));
    TEST_ASSERT_EQUAL_INT(WS_SEND_SKIPPED, ws_classify_send(-1, EWOULDBLOCK, 10));
    TEST_ASSERT_EQUAL_INT(WS_SEND_PARTIAL, ws_classify_send(4, 0, 10));
    TEST_ASSERT_EQUAL_INT(WS_SEND_FAILED, ws_classify_send(-1, ECONNRESET, 10));
    TEST_ASSERT_EQUAL_INT(WS_SEND_FAILED, ws_classify_send(-1, EPIPE, 10));
}

/* ── #ESPVER is answered by the bridge itself (UMB-68) ──────────────────── */

void test_bridge_espver_exact(void)
{
    TEST_ASSERT_TRUE(bridge_cmd_is_espver("#ESPVER", 7));
    TEST_ASSERT_TRUE(bridge_cmd_is_espver("#ESPVER\r\n", 9));
    TEST_ASSERT_FALSE(bridge_cmd_is_espver("#ESPVERX", 8));
    TEST_ASSERT_FALSE(bridge_cmd_is_espver("#ESPVE", 6));
    TEST_ASSERT_FALSE(bridge_cmd_is_espver("$ESPVER", 7));
    TEST_ASSERT_FALSE(bridge_cmd_is_espver("", 0));
    TEST_ASSERT_FALSE(bridge_cmd_is_espver("#WIFISTATUS", 11));
}

void test_bridge_otastate_exact(void)
{
    TEST_ASSERT_TRUE(bridge_cmd_is_otastate("#OTASTATE", 9));
    TEST_ASSERT_TRUE(bridge_cmd_is_otastate("#OTASTATE\r\n", 11));
    TEST_ASSERT_FALSE(bridge_cmd_is_otastate("#OTASTATEX", 10));
    TEST_ASSERT_FALSE(bridge_cmd_is_otastate("#ESPVER", 7));
}
