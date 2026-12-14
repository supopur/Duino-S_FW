// HAL-free time zone and EU DST conversion helper (host-testable).

#ifndef TZ_H
#define TZ_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>

#define TZ_DST_NONE      0U
#define TZ_DST_EU        1U
#define TZ_OFFSET_MIN_LO (-720)
#define TZ_OFFSET_MIN_HI 840

// Return true if utcOffsetMin is within [-720, +840].
bool TZ_OffsetMinValid(int16_t utcOffsetMin);

// Return true when EU DST is active at utcSec (last Sunday of March 01:00 UTC .. last Sunday of October 01:00 UTC).
bool TZ_IsEuDstActive(int64_t utcSec);

// Return total offset from UTC in seconds at utcSec for utcOffsetMin and dstRule.
int32_t TZ_OffsetSec(int64_t utcSec, int16_t utcOffsetMin, uint8_t dstRule);

// Convert UTC unix seconds to local wall-clock unix seconds.
int64_t TZ_UtcToLocal(int64_t utcSec, int16_t utcOffsetMin, uint8_t dstRule);

#ifdef __cplusplus
}
#endif

#endif // TZ_H
