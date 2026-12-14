/* Host tests for Core/Src/tz.c and VM_OP_WEEKLY_SCHED local-time behaviour. */
#include "mara_vm.h"
#include "test.h"
#include "tz.h"
#include <stdint.h>
#include <string.h>

/* Civil UTC -> unix seconds helper for readable test timestamps. */
static int64_t utc_ts(int32_t y, uint32_t m, uint32_t d, int32_t hh, int32_t mm, int32_t ss)
{
    int32_t yr = y - (m <= 2U ? 1 : 0);
    int64_t era = (yr >= 0 ? yr : yr - 399) / 400;
    uint32_t yoe = (uint32_t)(yr - (int32_t)(era * 400));
    uint32_t doy = (153U * (m + (m > 2U ? (uint32_t)-3 : 9U)) + 2U) / 5U + d - 1U;
    uint32_t doe = yoe * 365U + yoe / 4U - yoe / 100U + doy;
    int64_t days = era * 146097 + (int64_t)doe - 719468;
    return days * 86400 + (int64_t)hh * 3600 + (int64_t)mm * 60 + (int64_t)ss;
}

static void test_offset_validation_and_static_offsets(void)
{
    CHECK(TZ_OffsetMinValid(-720));
    CHECK(TZ_OffsetMinValid(0));
    CHECK(TZ_OffsetMinValid(60));
    CHECK(TZ_OffsetMinValid(840));
    CHECK(!TZ_OffsetMinValid(-721));
    CHECK(!TZ_OffsetMinValid(841));

    int64_t jan = utc_ts(2026, 1, 15, 12, 0, 0);
    int64_t jul = utc_ts(2026, 7, 15, 12, 0, 0);

    CHECK_EQ(TZ_OffsetSec(jan, 0, TZ_DST_NONE), 0);
    CHECK_EQ(TZ_OffsetSec(jul, 0, TZ_DST_NONE), 0);
    CHECK_EQ(TZ_OffsetSec(jul, 60, TZ_DST_NONE), 3600);
    CHECK_EQ(TZ_OffsetSec(jul, 330, TZ_DST_NONE), 330 * 60);
    CHECK_EQ(TZ_OffsetSec(jul, -300, TZ_DST_NONE), -300 * 60);
    CHECK_EQ(TZ_OffsetSec(jul, -720, TZ_DST_NONE), -720 * 60);
    CHECK_EQ(TZ_OffsetSec(jul, 840, TZ_DST_NONE), 840 * 60);
    /* Invalid offset falls back to 0 rather than applying garbage. */
    CHECK_EQ(TZ_OffsetSec(jan, -800, TZ_DST_NONE), 0);
}

static void test_eu_dst_2026_prague(void)
{
    /* 2026: March 29 is last Sunday of March; October 25 is last Sunday of October. */
    int64_t springSwitch = utc_ts(2026, 3, 29, 1, 0, 0);
    int64_t autumnSwitch = utc_ts(2026, 10, 25, 1, 0, 0);

    CHECK(!TZ_IsEuDstActive(springSwitch - 1));
    CHECK(TZ_IsEuDstActive(springSwitch));
    CHECK(TZ_IsEuDstActive(autumnSwitch - 1));
    CHECK(!TZ_IsEuDstActive(autumnSwitch));

    /* Prague (+60 standard, +120 DST). */
    CHECK_EQ(TZ_UtcToLocal(springSwitch - 1, 60, TZ_DST_EU), utc_ts(2026, 3, 29, 1, 59, 59));
    CHECK_EQ(TZ_UtcToLocal(springSwitch,     60, TZ_DST_EU), utc_ts(2026, 3, 29, 3, 0, 0));
    CHECK_EQ(TZ_UtcToLocal(autumnSwitch - 1, 60, TZ_DST_EU), utc_ts(2026, 10, 25, 2, 59, 59));
    CHECK_EQ(TZ_UtcToLocal(autumnSwitch,     60, TZ_DST_EU), utc_ts(2026, 10, 25, 2, 0, 0));
}

static void test_eu_dst_2027_prague(void)
{
    /* 2027: March 28 is last Sunday of March; October 31 is Sunday (last Sunday of October). */
    int64_t springSwitch = utc_ts(2027, 3, 28, 1, 0, 0);
    int64_t autumnSwitch = utc_ts(2027, 10, 31, 1, 0, 0);

    CHECK(!TZ_IsEuDstActive(springSwitch - 1));
    CHECK(TZ_IsEuDstActive(springSwitch));
    CHECK(TZ_IsEuDstActive(autumnSwitch - 1));
    CHECK(!TZ_IsEuDstActive(autumnSwitch));

    CHECK_EQ(TZ_UtcToLocal(springSwitch - 1, 60, TZ_DST_EU), utc_ts(2027, 3, 28, 1, 59, 59));
    CHECK_EQ(TZ_UtcToLocal(springSwitch,     60, TZ_DST_EU), utc_ts(2027, 3, 28, 3, 0, 0));
    CHECK_EQ(TZ_UtcToLocal(autumnSwitch - 1, 60, TZ_DST_EU), utc_ts(2027, 10, 31, 2, 59, 59));
    CHECK_EQ(TZ_UtcToLocal(autumnSwitch,     60, TZ_DST_EU), utc_ts(2027, 10, 31, 2, 0, 0));
}

static void test_negative_offsets_and_year_boundaries(void)
{
    /* Negative offset with EU DST (e.g. Azores -60 -> 0 in summer). */
    int64_t spring2026 = utc_ts(2026, 3, 29, 1, 0, 0);
    CHECK_EQ(TZ_UtcToLocal(spring2026 - 1, -60, TZ_DST_EU), utc_ts(2026, 3, 28, 23, 59, 59));
    CHECK_EQ(TZ_UtcToLocal(spring2026,     -60, TZ_DST_EU), utc_ts(2026, 3, 29, 1, 0, 0));

    /* Year boundary forward: 2026-12-31 23:30 UTC in +60 -> 2027-01-01 00:30 local. */
    CHECK_EQ(TZ_UtcToLocal(utc_ts(2026, 12, 31, 23, 30, 0), 60, TZ_DST_EU),
             utc_ts(2027, 1, 1, 0, 30, 0));

    /* Year boundary backward: 2027-01-01 00:30 UTC in -120 -> 2026-12-31 22:30 local. */
    CHECK_EQ(TZ_UtcToLocal(utc_ts(2027, 1, 1, 0, 30, 0), -120, TZ_DST_NONE),
             utc_ts(2026, 12, 31, 22, 30, 0));

    /* Negative unixSec (pre-1970) year boundary. */
    CHECK_EQ(TZ_UtcToLocal(-3600, 120, TZ_DST_NONE), 3600);
}

/* ---- VM_OP_WEEKLY_SCHED local-time integration ---- */

static int64_t g_fakeUtcSec;
static int16_t g_fakeOffsetMin = 60;
static uint8_t g_fakeDstRule   = TZ_DST_EU;

static int64_t fake_rtc(void) { return g_fakeUtcSec; }
static int64_t fake_utc_to_local(int64_t utcSec)
{
    return TZ_UtcToLocal(utcSec, g_fakeOffsetMin, g_fakeDstRule);
}

static void put16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void put32(uint8_t *p, uint32_t v) { put16(p, (uint16_t)v); put16(p + 2, (uint16_t)(v >> 16)); }

static void test_weekly_sched_uses_local_time(void)
{
    /* Minimal MFLW image: thread 1 has WEEKLY_SCHED(Mon..Fri, 08:00..17:00 -> B0) + HALT. */
    uint8_t img[128];
    memset(img, 0, sizeof(img));
    uint32_t cur = VM_HEADER_SIZE_BYTES;
    put32(&img[0], VM_MAGIC_MFLW);
    put16(&img[4], VM_FORMAT_VERSION);
    put16(&img[6], 0x0407U);
    put32(&img[44 + 4], cur); /* thread 1 offset */

    /* WEEKLY_SCHED: op=0x63, flags=0x1F (Mon..Fri = bits 0..4), en=EN, dst=B0, srcA=0, on=480, off=1020 */
    img[cur + 0] = VM_OP_WEEKLY_SCHED;
    img[cur + 1] = 0x1FU;
    put16(&img[cur + 2], VM_SLOT_ALWAYS_ENABLED);
    put16(&img[cur + 4], 0x0000U);                  /* B0 */
    put16(&img[cur + 6], 0U);
    put16(&img[cur + 8], 480U);                     /* 08:00 */
    put16(&img[cur + 10], 1020U);                   /* 17:00 */
    cur += 12U;

    img[cur + 0] = VM_OP_HALT;
    img[cur + 1] = 0U;
    put16(&img[cur + 2], VM_SLOT_ALWAYS_ENABLED);
    put16(&img[cur + 4], 0U);
    put16(&img[cur + 6], 0U);
    cur += 8U;

    put32(&img[8], cur);
    put32(&img[12], VM_CalcCrc32(&img[VM_HEADER_SIZE_BYTES], cur - VM_HEADER_SIZE_BYTES));

    VmInstance_t vm;
    VmHalVtable_t hal;
    memset(&hal, 0, sizeof(hal));
    hal.rtc_unix_sec    = fake_rtc;
    hal.tz_utc_to_local = fake_utc_to_local;
    CHECK_EQ(VM_Init(&vm, &hal), VM_OK);
    CHECK_EQ(VM_LoadImage(&vm, img, cur), VM_OK);
    CHECK_EQ(VM_SetState(&vm, VM_STATE_RUNNING), VM_OK);

    /* Winter Monday 2026-01-12 (Prague +60): 07:00 UTC = 08:00 local -> ON; 06:59 UTC -> OFF. */
    g_fakeOffsetMin = 60;
    g_fakeDstRule   = TZ_DST_EU;
    g_fakeUtcSec = utc_ts(2026, 1, 12, 6, 59, 0);
    CHECK_EQ(VM_StepThread(&vm, 1U, 5000U), VM_OK);
    CHECK_EQ(vm.boolRam[0], 0);
    g_fakeUtcSec = utc_ts(2026, 1, 12, 7, 0, 0);
    CHECK_EQ(VM_StepThread(&vm, 1U, 5000U), VM_OK);
    CHECK_EQ(vm.boolRam[0], 1);

    /* Summer Monday 2026-07-13 (Prague +120 DST): 06:00 UTC = 08:00 local -> ON; 05:59 UTC -> OFF. */
    g_fakeUtcSec = utc_ts(2026, 7, 13, 5, 59, 0);
    CHECK_EQ(VM_StepThread(&vm, 1U, 5000U), VM_OK);
    CHECK_EQ(vm.boolRam[0], 0);
    g_fakeUtcSec = utc_ts(2026, 7, 13, 6, 0, 0);
    CHECK_EQ(VM_StepThread(&vm, 1U, 5000U), VM_OK);
    CHECK_EQ(vm.boolRam[0], 1);

    /* Midnight weekday wrap: Sunday 2026-01-11 23:30 UTC = Monday 00:30 local in +60.
     * Schedule only on Monday (flags=0x01) 00:00..01:00. */
    img[VM_HEADER_SIZE_BYTES + 1U] = 0x01U; /* Monday only */
    put16(&img[VM_HEADER_SIZE_BYTES + 8U], 0U);
    put16(&img[VM_HEADER_SIZE_BYTES + 10U], 60U);
    put32(&img[12], VM_CalcCrc32(&img[VM_HEADER_SIZE_BYTES], cur - VM_HEADER_SIZE_BYTES));
    CHECK_EQ(VM_LoadImage(&vm, img, cur), VM_OK);
    CHECK_EQ(VM_SetState(&vm, VM_STATE_RUNNING), VM_OK);
    g_fakeUtcSec = utc_ts(2026, 1, 11, 23, 30, 0);
    CHECK_EQ(VM_StepThread(&vm, 1U, 5000U), VM_OK);
    CHECK_EQ(vm.boolRam[0], 1);
}

int main(void)
{
    RUN(test_offset_validation_and_static_offsets);
    RUN(test_eu_dst_2026_prague);
    RUN(test_eu_dst_2027_prague);
    RUN(test_negative_offsets_and_year_boundaries);
    RUN(test_weekly_sched_uses_local_time);
    return TEST_EXIT();
}
