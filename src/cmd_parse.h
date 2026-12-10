#pragma once

#include <stdbool.h>

/* ─── Strict command argument parsing (UMB-10) ───────────────────────────── */
/* Unsigned decimal only: one or more '0'..'9'. No sign, whitespace, hex,
 * octal prefix or fraction; no strtol/atoi locale or overflow behaviour.
 * On success *out is in [min, max] and *end points at the first byte after
 * the digits (the caller decides which terminator is legal). Returns false
 * for an empty number or a value outside [min, max] (overflow included). */
bool cmd_parse_uint(const char *s, const char **end, long min, long max, int *out);

/* Whole string must be the number: cmd_parse_uint() with *end == '\0'. */
bool cmd_parse_uint_all(const char *s, long min, long max, int *out);
