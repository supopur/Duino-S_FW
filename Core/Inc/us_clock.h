/**
 * Microsecond clock built from the CPU cycle counter (DWT CYCCNT) that wraps at 2^32 us.
 *
 * CYCCNT / MHz alone wraps at 2^32 cycles (25.6 s at 168 MHz, 28.6 s at 150 MHz), so a
 * difference taken across that jump comes out near 4.27e9 us. Instead each call adds the
 * cycles elapsed since the previous call, carrying the remainder, to a 32-bit microsecond
 * count. If calls are further apart than CYCCNT can count, the ms tick tells how many
 * times it wrapped.
 *
 * Pure logic, no HAL; the caller supplies the counters and serialises calls.
 * Host tests: tests/host/test_us_clock.c.
 */
#ifndef US_CLOCK_H
#define US_CLOCK_H

#include <stdint.h>

/* Below this gap CYCCNT cannot have wrapped (2^32 cycles last at least 25 s up to 168 MHz). */
#define US_CLOCK_FAST_GAP_MS  10000U

typedef struct {
    uint32_t lastCyc;
    uint32_t lastMs;
    uint32_t remCyc;   /* cycles not yet counted as a whole microsecond */
    uint32_t us;
} UsClock_t;

static inline void UsClock_Init(UsClock_t *p_c, uint32_t cyc, uint32_t ms)
{
    p_c->lastCyc = cyc;
    p_c->lastMs  = ms;
    p_c->remCyc  = 0U;
    p_c->us      = 0U;
}

/* Advance to the cycle counter cyc and ms tick ms; returns the microsecond count. */
static inline uint32_t UsClock_Advance(UsClock_t *p_c, uint32_t cyc, uint32_t ms, uint32_t mhz)
{
    uint32_t dCyc = cyc - p_c->lastCyc;
    uint32_t dMs  = ms - p_c->lastMs;
    p_c->lastCyc = cyc;
    p_c->lastMs  = ms;
    if (dMs < US_CLOCK_FAST_GAP_MS) {
        /* dCyc < 2^31 here, so adding the remainder cannot overflow. */
        uint32_t total = dCyc + p_c->remCyc;
        uint32_t dUs   = total / mhz;
        p_c->remCyc = total - (dUs * mhz);
        p_c->us += dUs;
    } else {
        /* Whole wraps missed: round (elapsed cycles by the ms tick - dCyc) to a multiple of 2^32. */
        int64_t  missed = (int64_t)((uint64_t)dMs * 1000U * mhz) - (int64_t)dCyc;
        uint64_t wraps  = (missed > 0) ? (((uint64_t)missed + 0x80000000ULL) >> 32U) : 0U;
        uint64_t total  = (wraps << 32U) + dCyc + p_c->remCyc;
        uint64_t dUs    = total / mhz;
        p_c->remCyc = (uint32_t)(total - (dUs * mhz));
        p_c->us += (uint32_t)dUs;
    }
    return p_c->us;
}

#endif /* US_CLOCK_H */
