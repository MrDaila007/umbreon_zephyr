/* cmd_parse.c — see cmd_parse.h. Pure: no kernel or I/O (host-testable). */
#include "cmd_parse.h"

#include <limits.h>

bool cmd_parse_uint(const char *s, const char **end, long min, long max, int *out)
{
	long long v = 0; /* 64-bit: v * 10 + 9 cannot wrap for v <= INT_MAX */
	const char *p = s;

	if (!s || min < 0 || max > INT_MAX || min > max) {
		return false;
	}
	while (*p >= '0' && *p <= '9') {
		v = v * 10 + (*p - '0');
		if (v > max) {
			return false;
		}
		p++;
	}
	if (p == s || v < min) {
		return false;
	}
	if (end) {
		*end = p;
	}
	*out = (int)v;
	return true;
}

bool cmd_parse_uint_all(const char *s, long min, long max, int *out)
{
	const char *end;
	int v;

	if (!cmd_parse_uint(s, &end, min, max, &v) || *end != '\0') {
		return false;
	}
	*out = v;
	return true;
}
