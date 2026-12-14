#include "unity/unity.h"
#include <string.h>

/* No generated header on the include path and no ESP_* macros: the #else
 * fallback of bridge_version.h must give a usable "nogit" label. */
#include "bridge_version.h"

void test_bridge_version_fallback_label(void)
{
    TEST_ASSERT_EQUAL_STRING(ESP_VERSION " (nogit) dev+nogit", ESP_VERSION_LABEL);
}
