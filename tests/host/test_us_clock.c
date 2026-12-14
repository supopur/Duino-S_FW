/* Host tests for the wrap-consistent microsecond clock (Core/Inc/us_clock.h). */
#include "us_clock.h"
#include "test.h"
#include <stdint.h>

/* A simulated CPU: 64-bit true cycle count, CYCCNT is its low 32 bits. */
typedef struct {
    uint64_t cycles;
    uint32_t mhz;
    uint32_t msOffset;   /* HAL tick at cycle 0 */
} Cpu_t;

static uint32_t cyccnt(const Cpu_t *p_cpu) { return (uint32_t)p_cpu->cycles; }
static uint32_t tick_ms(const Cpu_t *p_cpu) { return p_cpu->msOffset + (uint32_t)(p_cpu->cycles / (1000ULL * p_cpu->mhz)); }
static uint32_t advance(UsClock_t *p_c, const Cpu_t *p_cpu) { return UsClock_Advance(p_c, cyccnt(p_cpu), tick_ms(p_cpu), p_cpu->mhz); }

/* Exact microseconds since init, modulo 2^32. */
static uint32_t true_us(const Cpu_t *p_cpu, uint64_t startCycles) { return (uint32_t)((p_cpu->cycles - startCycles) / p_cpu->mhz); }

static void test_cyccnt_wrap_is_continuous(void)
{
    for (uint32_t mhz = 150; mhz <= 168; mhz += 18) {
        Cpu_t cpu = {0xFFFFFFFFULL - 1000ULL * mhz, mhz, 5};
        UsClock_t c;
        UsClock_Init(&c, cyccnt(&cpu), tick_ms(&cpu));
        uint64_t start = cpu.cycles;
        uint32_t prev = advance(&c, &cpu);
        for (int i = 0; i < 2000; i++) {
            cpu.cycles += 997ULL * mhz / 3U;    /* ~332 us steps, across the CYCCNT wrap */
            uint32_t now = advance(&c, &cpu);
            CHECK(now - prev < 400U);            /* never the old ~4.27e9 jump */
            prev = now;
        }
        CHECK_EQ(prev, true_us(&cpu, start));
    }
}

static void test_no_drift_from_remainders(void)
{
    Cpu_t cpu = {0, 168, 0};
    UsClock_t c;
    UsClock_Init(&c, 0, 0);
    /* 7 cycles per call: each call alone is under 1 us; the remainder must carry. */
    for (int i = 0; i < 100000; i++) {
        cpu.cycles += 7U;
        advance(&c, &cpu);
    }
    CHECK_EQ(c.us, true_us(&cpu, 0));
}

static void test_us_counter_wraps_at_2_32(void)
{
    Cpu_t cpu = {0, 168, 0};
    UsClock_t c;
    UsClock_Init(&c, 0, 0);
    c.us = 0xFFFFFF00U;
    uint32_t before = c.us;
    cpu.cycles += 1000ULL * 168U;              /* 1000 us */
    uint32_t after = advance(&c, &cpu);
    CHECK(after < before);                     /* wrapped */
    CHECK_EQ((uint32_t)(after - before), 1000);
}

static void test_long_gap_counts_missed_wraps(void)
{
    /* Calls 25.6 s, 60 s and 1 hour apart: CYCCNT wraps once, twice or many times between them. */
    const uint64_t gapsUs[] = {25600000ULL, 60000000ULL, 3600000000ULL, 12345678ULL};
    for (uint32_t mhz = 150; mhz <= 168; mhz += 18) {
        Cpu_t cpu = {123456789ULL, mhz, 77};
        UsClock_t c;
        UsClock_Init(&c, cyccnt(&cpu), tick_ms(&cpu));
        uint64_t start = cpu.cycles;
        for (unsigned i = 0; i < sizeof(gapsUs) / sizeof(gapsUs[0]); i++) {
            cpu.cycles += gapsUs[i] * mhz + 31U;
            CHECK_EQ(advance(&c, &cpu), true_us(&cpu, start));
        }
    }
}

static void test_tick_lag_tolerated(void)
{
    /* The ms tick may lag the cycle counter (tick ISR pending): still the right wrap count. */
    Cpu_t cpu = {0, 168, 0};
    UsClock_t c;
    UsClock_Init(&c, 0, 0);
    cpu.cycles += 40000000ULL * 168U;          /* 40 s: one CYCCNT wrap */
    uint32_t us = UsClock_Advance(&c, cyccnt(&cpu), tick_ms(&cpu) - 3U, 168U);
    CHECK_EQ(us, true_us(&cpu, 0));
}

static void test_ms_tick_wrap(void)
{
    Cpu_t cpu = {0, 168, 0xFFFFF000U};
    UsClock_t c;
    UsClock_Init(&c, cyccnt(&cpu), tick_ms(&cpu));
    cpu.cycles += 30000000ULL * 168U;          /* 30 s, across the 32-bit ms wrap too */
    CHECK_EQ(advance(&c, &cpu), true_us(&cpu, 0));
}

int main(void)
{
    RUN(test_cyccnt_wrap_is_continuous);
    RUN(test_no_drift_from_remainders);
    RUN(test_us_counter_wraps_at_2_32);
    RUN(test_long_gap_counts_missed_wraps);
    RUN(test_tick_lag_tolerated);
    RUN(test_ms_tick_wrap);
    return TEST_EXIT();
}
