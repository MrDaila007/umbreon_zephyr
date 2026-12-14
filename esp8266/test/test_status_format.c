#include "unity/unity.h"
#include "status_format.h"
#include <string.h>

static void fill(char *s, size_t n, char c) { memset(s, c, n); s[n] = '\0'; }

void test_status_worst_case_fits_and_keeps_status_line(void)
{
    char label[ESP_LABEL_MAX + 1], ssid[STATUS_SSID_HEX_MAX + 1],
         pass[STATUS_PASS_HEX_MAX + 1];
    char buf[WIFI_STATUS_MAX];
    fill(label, ESP_LABEL_MAX, 'L');
    fill(ssid, STATUS_SSID_HEX_MAX, 'A');
    fill(pass, STATUS_PASS_HEX_MAX, 'B');
    int n = status_format(buf, sizeof(buf), true, label, ssid, pass, "255.255.255.255", 0);
    TEST_ASSERT_GREATER_THAN_INT(0, n);
    TEST_ASSERT_EQUAL_INT((int)strlen(buf), n);
    TEST_ASSERT_TRUE((size_t)n < sizeof(buf));
    TEST_ASSERT_NOT_NULL(strstr(buf, "# Status: ready\r\n"));
    TEST_ASSERT_NOT_NULL(strstr(buf, "# AP Pass: "));
    /* The worst case is tight: the bound is exact, not padded. */
    TEST_ASSERT_EQUAL_INT((int)sizeof(buf) - 1, n);
}

void test_status_sta_normal(void)
{
    char buf[WIFI_STATUS_MAX];
    int n = status_format(buf, sizeof(buf), false, "1.0.0 (abc1234) dev", "AB", "",
                          "192.168.1.5", -60);
    TEST_ASSERT_GREATER_THAN_INT(0, n);
    TEST_ASSERT_NOT_NULL(strstr(buf, "# ESP: 1.0.0 (abc1234) dev\r\n"));
    TEST_ASSERT_NOT_NULL(strstr(buf, "# RSSI: -60\r\n"));
}

void test_status_truncation_keeps_essential_lines(void)
{
    char buf[WIFI_STATUS_MAX - 100];
    char ssid[STATUS_SSID_HEX_MAX + 1], pass[STATUS_PASS_HEX_MAX + 1];
    fill(ssid, STATUS_SSID_HEX_MAX, 'A');
    fill(pass, STATUS_PASS_HEX_MAX, 'B');
    int n = status_format(buf, sizeof(buf), true, "1.0.0 (abc1234) dev", ssid, pass,
                          "192.168.4.1", 0);
    TEST_ASSERT_EQUAL_INT(-1, n);
    TEST_ASSERT_EQUAL_STRING("# Mode: AP\r\n# Status: ready\r\n", buf);
}

void test_heap_suffix_format(void)
{
    char buf[HEAP_SUFFIX_MAX];
    int n = heap_suffix_format(buf, sizeof(buf), 23456u, 19000u);
    TEST_ASSERT_EQUAL_INT(17, n);
    TEST_ASSERT_EQUAL_STRING(" heap=23456/19000", buf);
}

void test_heap_suffix_worst_case_fits(void)
{
    char buf[HEAP_SUFFIX_MAX];
    int n = heap_suffix_format(buf, sizeof(buf), 4294967295u, 4294967295u);
    TEST_ASSERT_EQUAL_INT((int)strlen(buf), n);
    TEST_ASSERT_EQUAL_INT((int)sizeof(buf) - 1, n);
}

void test_heap_suffix_too_small_buffer(void)
{
    char buf[8] = "xxxxxxx";
    TEST_ASSERT_EQUAL_INT(-1, heap_suffix_format(buf, sizeof(buf), 1u, 1u));
    TEST_ASSERT_EQUAL_STRING("", buf);
    TEST_ASSERT_EQUAL_INT(-1, heap_suffix_format(buf, 0, 1u, 1u));
}
