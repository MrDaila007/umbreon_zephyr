#include <zephyr/ztest.h>
#define CHECK(c) zassert_true(c, "%s", #c)
#include "../../settings_cases.h"
ZTEST_SUITE(parse_set, NULL, NULL, NULL, NULL, NULL);
ZTEST(parse_set, invalid_atomic)
{
	settings_invalid_cases();
}
ZTEST(parse_set, valid_boundaries_ordering)
{
	settings_valid_cases();
}
ZTEST(parse_set, menu_validation)
{
	settings_menu_cases();
}
