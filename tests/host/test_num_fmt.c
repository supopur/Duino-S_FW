/* Host tests for Core/Src/num_fmt.c: NUM_Snprintf / NUM_ParseU32 against the C library, and
 * NUM_FormatFloat against correctly rounded printf output. */
#include "num_fmt.h"
#include "test.h"
#include <limits.h>
#include <math.h>
#include <string.h>

static unsigned long long g_rs = 88172645463325252ULL;
static unsigned r32(void) { g_rs ^= g_rs << 13; g_rs ^= g_rs >> 7; g_rs ^= g_rs << 17; return (unsigned)g_rs; }

static int g_mismatch_prints;
#define SAME_AS_SNPRINTF(cap, ...) do { char _a[320], _b[320]; memset(_a, 'Z', sizeof _a); memset(_b, 'Z', sizeof _b); \
    int _ra = NUM_Snprintf(_a, (cap), __VA_ARGS__), _rb = snprintf(_b, (cap), __VA_ARGS__); g_test_checks++; \
    if (_ra != _rb || memcmp(_a, _b, sizeof _a) != 0) { g_test_failures++; if (g_mismatch_prints++ < 5) \
    fprintf(stderr, "mismatch cap=%zu %s: \"%.*s\"(%d) vs \"%.*s\"(%d)\n", (size_t)(cap), #__VA_ARGS__, \
    (int)(cap), _a, _ra, (int)(cap), _b, _rb); } } while (0)

/* Every format string the firmware uses, with random arguments and buffer sizes. */
static void test_snprintf_firmware_formats(void)
{
    const char *strs[] = { "", "a", "duinos", "plc/line1", "192.168.1.10",
                           "x/y/z/very/long/topic/name/with/many/levels/012345678901234567890123456789" };
    for (int it = 0; it < 200000; it++) {
        size_t cap = (it % 7 == 0) ? 0 : (r32() % 140U);
        const char *s1 = strs[r32() % 6], *s2 = strs[r32() % 6];
        unsigned u = (r32() % 3 == 0) ? r32() : r32() % 1000U;
        unsigned long lu = (unsigned long)r32();
        unsigned char m3 = (unsigned char)r32(), m4 = (unsigned char)r32(), m5 = (unsigned char)r32();
        SAME_AS_SNPRINTF(cap, "%s/%s", s1, s2);
        SAME_AS_SNPRINTF(cap, "%s/%s%u", s1, s2, u);
        SAME_AS_SNPRINTF(cap, "%s/status", s1);
        SAME_AS_SNPRINTF(cap, "%s-%02x%02x%02x", s1, m3, m4, m5);
        SAME_AS_SNPRINTF(cap, "\"%s\"", s1);
        SAME_AS_SNPRINTF(cap, "{\"%s\":%s}", s1, s2);
        SAME_AS_SNPRINTF(cap, "POST %s HTTP/1.1\r\nHost: %s\r\nContent-Type: application/json\r\n"
                         "Content-Length: %u\r\nConnection: close\r\n\r\n%s", s1, s2, u, s2);
        SAME_AS_SNPRINTF(cap, "GET %s HTTP/1.1\r\nHost: %s\r\nAccept: application/json\r\nConnection: close\r\n\r\n", s1, s2);
        SAME_AS_SNPRINTF(cap, "HTTP/1.1 %s\r\nContent-Type: %s\r\nContent-Length: %lu\r\n%s"
                         "Cache-Control: no-cache\r\nConnection: %s\r\n\r\n", s1, s2, lu, s1, (u & 1U) ? "close" : "keep-alive");
    }
}

static void test_snprintf_conversions(void)
{
    for (int it = 0; it < 200000; it++) {
        size_t cap = r32() % 80U;
        int d = (int)r32();
        unsigned u = r32();
        SAME_AS_SNPRINTF(cap, "%d|%u|%x|%5u|%05d|%08x|100%%", d, u, u, u % 1000U, d % 1000, u);
        SAME_AS_SNPRINTF(cap, "%ld %lu %lx %3d %03d", (long)d, (unsigned long)u, (unsigned long)u, d % 10, d % 100);
    }
    SAME_AS_SNPRINTF(64, "%d %d %u %x", INT_MIN, INT_MAX, UINT_MAX, UINT_MAX);
    SAME_AS_SNPRINTF(64, "%05d|%5s|%3u", -7, "ab", 5U);
    char b[8];
    CHECK_EQ(NUM_Snprintf(b, sizeof b, "%s", (const char *)NULL), 6);
    CHECK(strcmp(b, "(null)") == 0);
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wformat"
#pragma GCC diagnostic ignored "-Wformat-extra-args"
    CHECK_EQ(NUM_Snprintf(b, sizeof b, "abc%"), 3);           /* lone trailing '%' */
    CHECK(strcmp(b, "abc") == 0);
    CHECK_EQ(NUM_Snprintf(b, sizeof b, "%q"), 2);             /* unsupported: copied verbatim */
    CHECK(strcmp(b, "%q") == 0);
#pragma GCC diagnostic pop
}

static void test_parse_u32(void)
{
    struct { const char *in; uint32_t want; } cases[] = {
        { "80", 80 }, { "  443", 443 }, { "\t8080x", 8080 }, { "+12", 12 }, { "", 0 }, { "abc", 0 },
        { "65535", 65535 }, { "4294967295", 4294967295U }, { "4294967296", UINT32_MAX },
        { "99999999999999", UINT32_MAX }, { "0007", 7 }, { "200 OK", 200 }, { "-5", UINT32_MAX },
    };
    for (unsigned i = 0; i < sizeof cases / sizeof cases[0]; i++) {
        CHECK_EQ(NUM_ParseU32(cases[i].in), cases[i].want);
    }
}

/* NUM_FormatFloat: correctly rounded, ties away from zero (printf rounds exact ties to even, so
 * the oracle is integer-based: for |v| < 2^31 and <= 6 decimals, v * 10^dec is exact in double). */
static void oracle(char *p_out, float v, unsigned dec)
{
    static const double pow10[] = { 1, 10, 100, 1e3, 1e4, 1e5, 1e6 };
    long long r = llround((double)v * pow10[dec]);       /* llround: halves away from zero */
    const char *sign = (r < 0) ? "-" : "";
    unsigned long long a = (unsigned long long)(r < 0 ? -r : r);
    unsigned long long ip = a / (unsigned long long)pow10[dec], fp = a % (unsigned long long)pow10[dec];
    if (dec == 0) { snprintf(p_out, 64, "%s%llu", sign, ip); }
    else          { snprintf(p_out, 64, "%s%llu.%0*llu", sign, ip, (int)dec, fp); }
}

static void test_format_float(void)
{
    char a[NUM_FMT_FLOAT_MAX_CHARS + 1], b[64];
    int bad = 0;
    for (int it = 0; it < 300000; it++) {
        uint32_t bits = r32();
        float v; memcpy(&v, &bits, 4);
        if (it % 3 == 0) { v = (float)((int)(r32() % 2000000U) - 1000000) / 8.0f; }   /* many exact ties */
        if (!isfinite(v) || fabsf(v) >= 2147483648.0f) { continue; }
        unsigned dec = r32() % 7U;
        size_t n = NUM_FormatFloat(a, v, (uint8_t)dec);
        a[n] = '\0';
        oracle(b, v, dec);
        g_test_checks++;
        if (strcmp(a, b) != 0) { g_test_failures++; if (bad++ < 5) { fprintf(stderr, "float %.9g dec %u: %s vs %s\n", v, dec, a, b); } }
    }
    CHECK(strcmp((NUM_FormatFloat(a, 0.125f, 2), a[4] = '\0', a), "0.13") == 0);
    size_t n = NUM_FormatFloat(a, NAN, 2); a[n] = '\0'; CHECK(strcmp(a, "nan") == 0);
    n = NUM_FormatFloat(a, -INFINITY, 2); a[n] = '\0'; CHECK(strcmp(a, "-inf") == 0);
}

int main(void)
{
    RUN(test_snprintf_firmware_formats);
    RUN(test_snprintf_conversions);
    RUN(test_parse_u32);
    RUN(test_format_float);
    return TEST_EXIT();
}
