// Integer-only replacements for the float -> 64-bit integer run-time helpers.
//
// libgcc implements __aeabi_f2lz/__aeabi_f2ulz through soft double arithmetic
// (__aeabi_f2d, __aeabi_dmul, __aeabi_dsub, ...), which alone keeps ~2 KB of double
// code in the image. These versions only shift the mantissa.
//
// Out-of-range values saturate and NaN gives 0, the same as the FPU's VCVT for 32-bit
// casts on this core and as the host (simulator) build of the VM.
//
// RTABI helpers use the base (soft-float) calling convention even in hard-float builds:
// the float argument arrives in r0.

#include <stdint.h>
#include <string.h>

#if defined(__arm__)
#define SOFT_FP_ABI __attribute__((pcs("aapcs"), used))   /* used: called only by compiler-generated code (keeps it under LTO) */
#else
#define SOFT_FP_ABI
#endif

#ifndef SOFT_FP_PREFIX
#define SOFT_FP_F2LZ  __aeabi_f2lz
#define SOFT_FP_F2ULZ __aeabi_f2ulz
#endif

int64_t  SOFT_FP_ABI SOFT_FP_F2LZ(float f);
uint64_t SOFT_FP_ABI SOFT_FP_F2ULZ(float f);

// |f| truncated toward zero, for 1 <= |f| < 2^64 (ex in 127..190).
static uint64_t mag_trunc(uint32_t bits, uint32_t ex)
{
    uint64_t m  = (uint64_t)((bits & 0x7FFFFFU) | 0x800000U);
    int32_t  sh = (int32_t)ex - 150;
    return (sh >= 0) ? (m << (uint32_t)sh) : (m >> (uint32_t)(-sh));
}

uint64_t SOFT_FP_ABI SOFT_FP_F2ULZ(float f)
{
    uint32_t bits;
    memcpy(&bits, &f, sizeof(bits));
    uint32_t ex = (bits >> 23) & 0xFFU;
    if (ex == 0xFFU && (bits & 0x7FFFFFU) != 0U) {
        return 0U;                                   /* NaN */
    }
    if ((bits >> 31) != 0U || ex < 127U) {
        return 0U;                                   /* negative or < 1 */
    }
    if (ex >= 127U + 64U) {
        return UINT64_MAX;                           /* >= 2^64, +inf */
    }
    return mag_trunc(bits, ex);
}

int64_t SOFT_FP_ABI SOFT_FP_F2LZ(float f)
{
    uint32_t bits;
    memcpy(&bits, &f, sizeof(bits));
    uint32_t ex  = (bits >> 23) & 0xFFU;
    int      neg = (int)(bits >> 31);
    if (ex == 0xFFU && (bits & 0x7FFFFFU) != 0U) {
        return 0;                                    /* NaN */
    }
    if (ex < 127U) {
        return 0;                                    /* |f| < 1 */
    }
    if (ex >= 127U + 63U) {
        return neg ? INT64_MIN : INT64_MAX;          /* |f| >= 2^63, inf */
    }
    uint64_t mag = mag_trunc(bits, ex);
    return neg ? -(int64_t)mag : (int64_t)mag;
}
