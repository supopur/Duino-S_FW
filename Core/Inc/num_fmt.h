// Small number <-> text helpers without printf/scanf float support or double math.
// newlib-nano here is linked without _printf_float, so "%f" prints nothing.

#ifndef NUM_FMT_H
#define NUM_FMT_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define NUM_FMT_I32_MAX_CHARS   11U   /* "-2147483648" */
#define NUM_FMT_FLOAT_MAX_CHARS 28U   /* sign + 20 integer digits + '.' + 6 decimals */

// Writes val in decimal (no terminator). Returns the length.
size_t NUM_FormatI32(char *p_buf, int32_t val);

// Writes val with a fixed number of decimals (0..6, rounded half up; no terminator).
// NaN/inf give "nan"/"inf"/"-inf"; magnitudes >= 2^64 use d.ddddde<exp>. Returns the length.
size_t NUM_FormatFloat(char *p_buf, float val, uint8_t decimals);

// Parses [ws][+-]digits[.digits][(e|E)[+-]digits]. On success stores the value, sets *p_end
// (if given) past the number and returns true.
bool NUM_ParseFloat(const char *p_str, float *p_out, const char **p_end);

/* Decimal unsigned parse: skips leading spaces/tabs, accepts an optional '+', stops at the first
 * non-digit (0 if none). Saturates at UINT32_MAX, which a leading '-' also returns. */
uint32_t NUM_ParseU32(const char *p_str);

/* snprintf subset, so newlib's printf engine (and the malloc it drags in) stay out of the image.
 * Conversions: %s %d %u %x %% with optional 'l', '0' flag and width (e.g. %lu, %02x); no '-'
 * (left-justify), precision or floats - an unsupported conversion is copied verbatim. Same
 * contract as snprintf: always NUL-terminates when cap > 0, returns the untruncated length. */
int NUM_Snprintf(char *p_out, size_t cap, const char *p_fmt, ...)
    __attribute__((format(printf, 3, 4)));

#ifdef __cplusplus
}
#endif

#endif // NUM_FMT_H
