#include "unity/unity.h"
#include <stdio.h>

/* Label formatting (UMB-68): the generated header is replaced by macros
 * defined here, as CMake would write them for a dirty dev build. */
#define ESP_GIT_HASH "abc1234"
#define ESP_CHANNEL "dev"
#define ESP_DIRTY "1"
#define ESP_CHANNEL_LABEL "dev+dirty"
#include "bridge_version.h"

void test_bridge_version_is_semver(void)
{
    unsigned a, b, c;
    char tail;
    TEST_ASSERT_EQUAL_INT(3, sscanf(ESP_VERSION, "%u.%u.%u%c", &a, &b, &c, &tail));
}

void test_bridge_version_label_format(void)
{
    TEST_ASSERT_EQUAL_STRING(ESP_VERSION " (abc1234)", ESP_VERSION_HASH);
    TEST_ASSERT_EQUAL_STRING(ESP_VERSION " (abc1234) dev+dirty", ESP_VERSION_LABEL);
}
