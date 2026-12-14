// HAL-free time zone and EU DST conversion helper. Host tests: tests/host/test_tz.c.

#include "tz.h"

static int64_t tz_days_from_civil(int32_t y, uint32_t m, uint32_t d)
{
    y -= (m <= 2U) ? 1 : 0;
    int64_t era  = (y >= 0 ? y : y - 399) / 400;
    uint32_t yoe = (uint32_t)(y - (int32_t)(era * 400));
    uint32_t doy = (153U * (m + (m > 2U ? (uint32_t)-3 : 9U)) + 2U) / 5U + d - 1U;
    uint32_t doe = yoe * 365U + yoe / 4U - yoe / 100U + doy;
    return era * 146097 + (int64_t)doe - 719468;
}

static void tz_civil_from_days(int64_t z, int32_t *p_y, uint32_t *p_m, uint32_t *p_d)
{
    z += 719468;
    int64_t era  = (z >= 0 ? z : z - 146096) / 146097;
    uint32_t doe = (uint32_t)(z - era * 146097);
    uint32_t yoe = (doe - doe / 1460U + doe / 36524U - doe / 146096U) / 365U;
    int64_t y    = (int64_t)yoe + era * 400;
    uint32_t doy = doe - (365U * yoe + yoe / 4U - yoe / 100U);
    uint32_t mp  = (5U * doy + 2U) / 153U;
    *p_d = doy - (153U * mp + 2U) / 5U + 1U;
    *p_m = mp + (mp < 10U ? 3U : (uint32_t)-9);
    *p_y = (int32_t)(y + (*p_m <= 2U ? 1 : 0));
}

static int64_t eu_last_sunday_0100_utc(int32_t yr, uint32_t month)
{
    /* March and October both have 31 days; 1970-01-01 (day 0) was Thursday (4). */
    int64_t d31     = tz_days_from_civil(yr, month, 31U);
    int32_t dowSun0 = (int32_t)(((d31 + 4) % 7 + 7) % 7);
    int64_t sunDays = d31 - (int64_t)dowSun0;
    return (sunDays * 86400) + 3600;
}

bool TZ_OffsetMinValid(int16_t utcOffsetMin)
{
    return (utcOffsetMin >= TZ_OFFSET_MIN_LO) && (utcOffsetMin <= TZ_OFFSET_MIN_HI);
}

bool TZ_IsEuDstActive(int64_t utcSec)
{
    int64_t  days = (utcSec >= 0) ? (utcSec / 86400) : ((utcSec - 86399) / 86400);
    int32_t  yr   = 1970;
    uint32_t mon  = 1U;
    uint32_t day  = 1U;
    tz_civil_from_days(days, &yr, &mon, &day);

    int64_t startUtc = eu_last_sunday_0100_utc(yr, 3U);
    int64_t endUtc   = eu_last_sunday_0100_utc(yr, 10U);
    return (utcSec >= startUtc) && (utcSec < endUtc);
}

int32_t TZ_OffsetSec(int64_t utcSec, int16_t utcOffsetMin, uint8_t dstRule)
{
    int32_t baseMin = TZ_OffsetMinValid(utcOffsetMin) ? (int32_t)utcOffsetMin : 0;
    int32_t dstMin  = (dstRule == TZ_DST_EU && TZ_IsEuDstActive(utcSec)) ? 60 : 0;
    return (baseMin + dstMin) * 60;
}

int64_t TZ_UtcToLocal(int64_t utcSec, int16_t utcOffsetMin, uint8_t dstRule)
{
    return utcSec + (int64_t)TZ_OffsetSec(utcSec, utcOffsetMin, dstRule);
}
