// Number <-> text helpers using only integer and single-precision math (see num_fmt.h).

#include "num_fmt.h"
#include <stdarg.h>
#include <string.h>

static const uint32_t kPow10u[7] = {1U, 10U, 100U, 1000U, 10000U, 100000U, 1000000U};
static const float    kPow10f[11] = {1e0f, 1e1f, 1e2f, 1e3f, 1e4f, 1e5f, 1e6f, 1e7f, 1e8f, 1e9f, 1e10f};

static size_t fmt_u64(char *p_buf, uint64_t val)
{
    char tmp[20];
    size_t n = 0U;
    do {
        tmp[n++] = (char)('0' + (char)(val % 10U));
        val /= 10U;
    } while (val != 0U);
    for (size_t i = 0U; i < n; i++) {
        p_buf[i] = tmp[n - 1U - i];
    }
    return n;
}

size_t NUM_FormatI32(char *p_buf, int32_t val)
{
    if (val < 0) {
        p_buf[0] = '-';
        return 1U + fmt_u64(&p_buf[1], (uint64_t)(-(int64_t)val));
    }
    return fmt_u64(p_buf, (uint64_t)val);
}

static size_t put_text(char *p_buf, const char *p_text)
{
    size_t n = strlen(p_text);
    memcpy(p_buf, p_text, n);
    return n;
}

size_t NUM_FormatFloat(char *p_buf, float val, uint8_t decimals)
{
    uint32_t bits;
    memcpy(&bits, &val, sizeof(bits));
    bool     neg = (bits >> 31) != 0U;
    uint32_t ex  = (bits >> 23) & 0xFFU;
    uint32_t man = bits & 0x7FFFFFU;

    if (ex == 0xFFU) {
        return put_text(p_buf, (man != 0U) ? "nan" : (neg ? "-inf" : "inf"));
    }
    if (decimals > 6U) {
        decimals = 6U;
    }
    size_t n = 0U;

    /* value = man * 2^e exactly; subnormals (< 1.2e-38) print as zero. */
    if (ex == 0U) {
        man = 0U;
    } else {
        man |= 0x800000U;
    }
    int32_t e = (int32_t)ex - 150;

    if (e > 40) {
        /* >= 2^64: d.ddddde<exp>, 6 significant digits from float scaling. */
        float mag = neg ? -val : val;
        int32_t exp10 = 0;
        while (mag >= 1e10f) { mag /= 1e10f; exp10 += 10; }
        while (mag >= 10.0f) { mag /= 10.0f; exp10++; }
        uint32_t digits = (uint32_t)((mag * 100000.0f) + 0.5f);
        if (digits >= 1000000U) {
            digits /= 10U;
            exp10++;
        }
        if (neg) {
            p_buf[n++] = '-';
        }
        p_buf[n++] = (char)('0' + (char)(digits / 100000U));
        p_buf[n++] = '.';
        for (int8_t i = 4; i >= 0; i--) {
            p_buf[n + (size_t)i] = (char)('0' + (char)(digits % 10U));
            digits /= 10U;
        }
        n += 5U;
        p_buf[n++] = 'e';
        return n + NUM_FormatI32(&p_buf[n], exp10);
    }

    /* Split into an integer part and a 0.44 fixed-point fraction. The fraction is exact
     * for e >= -44; smaller values are < 5e-7 and round to zero at any precision. */
    uint64_t ipart  = 0U;
    uint64_t frac44 = 0U;
    if (e >= 0) {
        ipart = (uint64_t)man << (uint32_t)e;
    } else {
        uint32_t fbits = (uint32_t)(-e);                       /* fractional bits of man */
        uint64_t fmask = (fbits >= 32U) ? 0xFFFFFFFFULL : ((1ULL << fbits) - 1ULL);
        ipart = (fbits < 32U) ? (uint64_t)(man >> fbits) : 0U;
        uint64_t fraw = (uint64_t)man & fmask;
        if (fbits <= 44U) {
            frac44 = fraw << (44U - fbits);
        } else if (fbits - 44U < 24U) {
            frac44 = fraw >> (fbits - 44U);                        /* < 2^-20: rounds to 0 */
        }
    }

    uint32_t scale = kPow10u[decimals];
    uint32_t fdig  = (uint32_t)(((frac44 * scale) + (1ULL << 43)) >> 44);
    if (fdig >= scale) {
        fdig -= scale;
        ipart++;
    }

    if (neg && (ipart != 0U || fdig != 0U)) {
        p_buf[n++] = '-';
    }
    n += fmt_u64(&p_buf[n], ipart);
    if (decimals > 0U) {
        p_buf[n++] = '.';
        for (int8_t i = (int8_t)decimals - 1; i >= 0; i--) {
            p_buf[n + (size_t)i] = (char)('0' + (char)(fdig % 10U));
            fdig /= 10U;
        }
        n += decimals;
    }
    return n;
}

static bool is_digit(char c)
{
    return c >= '0' && c <= '9';
}

bool NUM_ParseFloat(const char *p_str, float *p_out, const char **p_end)
{
    if (p_str == NULL || p_out == NULL) {
        return false;
    }
    const char *p = p_str;
    while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') {
        p++;
    }
    bool neg = false;
    if (*p == '-' || *p == '+') {
        neg = (*p == '-');
        p++;
    }

    uint32_t mant   = 0U;    /* first 9 significant digits */
    int32_t  exp10  = 0;
    bool     digits = false;
    for (; is_digit(*p); p++) {
        digits = true;
        if (mant < 100000000U) {
            mant = (mant * 10U) + (uint32_t)(*p - '0');
        } else {
            exp10++;
        }
    }
    if (*p == '.') {
        p++;
        for (; is_digit(*p); p++) {
            digits = true;
            if (mant < 100000000U) {
                mant = (mant * 10U) + (uint32_t)(*p - '0');
                exp10--;
            }
        }
    }
    if (!digits) {
        return false;
    }
    if (*p == 'e' || *p == 'E') {
        const char *p_exp = p + 1;
        bool expNeg = false;
        if (*p_exp == '-' || *p_exp == '+') {
            expNeg = (*p_exp == '-');
            p_exp++;
        }
        if (is_digit(*p_exp)) {
            int32_t ev = 0;
            for (; is_digit(*p_exp); p_exp++) {
                if (ev < 1000) {
                    ev = (ev * 10) + (int32_t)(*p_exp - '0');
                }
            }
            exp10 += expNeg ? -ev : ev;
            p = p_exp;
        }
    }

    float v = (float)mant;
    if (mant != 0U) {
        if (exp10 > 60) {
            exp10 = 60;     /* -> inf */
        } else if (exp10 < -70) {
            exp10 = -70;    /* -> 0 */
        }
        while (exp10 > 0) {
            int32_t k = (exp10 > 10) ? 10 : exp10;
            v *= kPow10f[k];
            exp10 -= k;
        }
        while (exp10 < 0) {
            int32_t k = (-exp10 > 10) ? 10 : -exp10;
            v /= kPow10f[k];
            exp10 += k;
        }
    }
    *p_out = neg ? -v : v;
    if (p_end != NULL) {
        *p_end = p;
    }
    return true;
}

uint32_t NUM_ParseU32(const char *p_str)
{
    while (*p_str == ' ' || *p_str == '\t') {
        p_str++;
    }
    if (*p_str == '-') {
        return UINT32_MAX;
    }
    if (*p_str == '+') {
        p_str++;
    }
    uint32_t v = 0U;
    while (*p_str >= '0' && *p_str <= '9') {
        uint32_t d = (uint32_t)(*p_str - '0');
        if (v > (UINT32_MAX - d) / 10U) {
            return UINT32_MAX;
        }
        v = (v * 10U) + d;
        p_str++;
    }
    return v;
}

static size_t fmt_u32(char *p_buf, uint32_t v, uint32_t base)
{
    char   rev[10];
    size_t n = 0U;
    do {
        uint32_t d = v % base;
        rev[n++] = (char)((d < 10U) ? ('0' + d) : ('a' + d - 10U));
        v /= base;
    } while (v != 0U);
    for (size_t i = 0U; i < n; i++) {
        p_buf[i] = rev[n - 1U - i];
    }
    return n;
}

int NUM_Snprintf(char *p_out, size_t cap, const char *p_fmt, ...)
{
    va_list ap;
    size_t  n = 0U;
    va_start(ap, p_fmt);

#define NUM_PUT(c) do { if ((n + 1U) < cap) { p_out[n] = (c); } n++; } while (0)

    for (const char *p_f = p_fmt; *p_f != '\0'; p_f++) {
        if (*p_f != '%') {
            NUM_PUT(*p_f);
            continue;
        }
        p_f++;
        char   pad   = ' ';
        size_t width = 0U;
        bool   isLong = false;
        if (*p_f == '0') {
            pad = '0';
            p_f++;
        }
        while (*p_f >= '0' && *p_f <= '9') {
            width = (width * 10U) + (size_t)(*p_f - '0');
            p_f++;
        }
        if (*p_f == 'l') {
            isLong = true;
            p_f++;
        }

        char        tmp[NUM_FMT_I32_MAX_CHARS + 1U];
        const char *p_s = tmp;
        size_t      len = 0U;
        switch (*p_f) {
            case 's':
                p_s = va_arg(ap, const char *);
                if (p_s == NULL) {
                    p_s = "(null)";
                }
                len = strlen(p_s);
                break;
            case 'd': {
                long v = isLong ? va_arg(ap, long) : (long)va_arg(ap, int);
                len = NUM_FormatI32(tmp, (int32_t)v);
                break;
            }
            case 'u':
            case 'x': {
                unsigned long v = isLong ? va_arg(ap, unsigned long) : (unsigned long)va_arg(ap, unsigned int);
                len = fmt_u32(tmp, (uint32_t)v, (*p_f == 'u') ? 10U : 16U);
                break;
            }
            case '%':
                tmp[0] = '%';
                len = 1U;
                break;
            case '\0':
                p_f--;              /* lone trailing '%': stop at the terminator next turn */
                break;
            default:                /* unsupported conversion: emit it verbatim, consume nothing */
                tmp[0] = '%';
                tmp[1] = *p_f;
                len = 2U;
                break;
        }
        if (pad == '0' && len > 0U && p_s[0] == '-') {     /* sign goes before zero padding */
            NUM_PUT('-');
            p_s++;
            len--;
            width = (width > 0U) ? (width - 1U) : 0U;
        }
        for (; width > len; width--) {
            NUM_PUT(pad);
        }
        for (size_t i = 0U; i < len; i++) {
            NUM_PUT(p_s[i]);
        }
    }
#undef NUM_PUT

    if (cap > 0U) {
        p_out[(n < cap) ? n : (cap - 1U)] = '\0';
    }
    va_end(ap);
    return (int)n;
}
