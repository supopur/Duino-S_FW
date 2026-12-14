// Portable, hardware-agnostic MaraVM v1 bytecode interpreter implementation.

#include "mara_vm.h"
#include <math.h>
#include <string.h>

#define VM_INIT_ENTRY_BYTES   12U
#define VM_CRC32_POLY         0xEDB88320U
#define VM_CRC32_INIT         0xFFFFFFFFU
#define VM_LD_CONTACT_NO      0U
#define VM_LD_CONTACT_NC      1U
#define VM_LD_CONTACT_POS     2U
#define VM_LD_CONTACT_NEG     3U
#define VM_LD_COIL_NORMAL     0U
#define VM_LD_COIL_NEGATED    1U
#define VM_LD_COIL_SET        2U
#define VM_LD_COIL_RESET      3U
#define VM_LD_COIL_POS        4U
#define VM_LD_COIL_NEG        5U

#if defined(__BYTE_ORDER__) && (__BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__)
/* Little-endian target (Cortex-M4, the IDE's host simulator): one unaligned load each.
 * The interpreter decodes ~200 operands, so this saves ~1 KB over byte assembly. */
static inline uint16_t read_u16_le(const uint8_t *p_buf)
{
    uint16_t v;
    memcpy(&v, p_buf, sizeof(v));
    return v;
}

static inline uint32_t read_u32_le(const uint8_t *p_buf)
{
    uint32_t v;
    memcpy(&v, p_buf, sizeof(v));
    return v;
}
#else
static uint16_t read_u16_le(const uint8_t *p_buf)
{
    return (uint16_t)p_buf[0] | ((uint16_t)p_buf[1] << 8U);
}

static uint32_t read_u32_le(const uint8_t *p_buf)
{
    return (uint32_t)p_buf[0]
         | ((uint32_t)p_buf[1] << 8U)
         | ((uint32_t)p_buf[2] << 16U)
         | ((uint32_t)p_buf[3] << 24U);
}
#endif

static uint64_t read_u64_le(const uint8_t *p_buf)
{
    return (uint64_t)read_u32_le(p_buf) | ((uint64_t)read_u32_le(&p_buf[4]) << 32U);
}

/* Float to integer with one policy on every target: NaN gives 0, out-of-range values
 * saturate. A plain cast is undefined there, and the M4 (VCVT saturates, __aeabi_f2lz
 * does not) and the IDE simulator on x86 would disagree. */
static int64_t vm_f2l(float f)
{
    if (f != f)                         { return 0; }
    if (f >= 9223372036854775808.0f)    { return INT64_MAX; }
    if (f < -9223372036854775808.0f)    { return INT64_MIN; }
    return (int64_t)f;
}

static int32_t vm_f2i(float f)
{
    if (f != f)                 { return 0; }
    if (f >= 2147483648.0f)     { return INT32_MAX; }
    if (f < -2147483648.0f)     { return INT32_MIN; }
    return (int32_t)f;
}

/* Protocol-side copies of 8-byte LONG slots run in a task the VM task can preempt between
 * the two words; mask interrupts for the copy so neither side sees half a value. */
#if defined(__GNUC__) && (defined(__ARM_ARCH_7EM__) || defined(__ARM_ARCH_7M__))
static inline uint32_t vm_irq_save(void)
{
    uint32_t primask;
    __asm volatile ("mrs %0, primask\n\tcpsid i" : "=r"(primask) : : "memory");
    return primask;
}

static inline void vm_irq_restore(uint32_t primask)
{
    __asm volatile ("msr primask, %0" : : "r"(primask) : "memory");
}
#else
static inline uint32_t vm_irq_save(void) { return 0U; }
static inline void vm_irq_restore(uint32_t primask) { (void)primask; }
#endif

/* Edge counters keep an integer in accFloat's 4 bytes: a float count stops at 2^24. */
static uint32_t st_get_count(const VmStateSlot_t *p_st)
{
    uint32_t c;
    memcpy(&c, &p_st->accFloat, sizeof(c));
    return c;
}

static void st_set_count(VmStateSlot_t *p_st, uint32_t c)
{
    memcpy(&p_st->accFloat, &c, sizeof(c));
}

static VmStatus_t vm_fault(VmInstance_t *p_vm, VmStatus_t code, uint32_t pc)
{
    p_vm->lastFaultCode = code;
    p_vm->lastFaultPc   = (uint16_t)pc;
    p_vm->runState      = VM_STATE_FAULT;
    return code;
}

static void parse_header(const uint8_t *p_buf, VmImageHeader_t *p_hdr)
{
    p_hdr->magic           = read_u32_le(&p_buf[0]);
    p_hdr->formatVersion   = read_u16_le(&p_buf[4]);
    p_hdr->targetModelId   = read_u16_le(&p_buf[6]);
    p_hdr->imageSizeBytes  = read_u32_le(&p_buf[8]);
    p_hdr->payloadCrc32    = read_u32_le(&p_buf[12]);
    p_hdr->projectHash     = read_u32_le(&p_buf[16]);
    p_hdr->numBoolSlots    = read_u16_le(&p_buf[20]);
    p_hdr->numIntSlots     = read_u16_le(&p_buf[22]);
    p_hdr->numLongSlots    = read_u16_le(&p_buf[24]);
    p_hdr->numFloatSlots   = read_u16_le(&p_buf[26]);
    p_hdr->numStateSlots   = read_u16_le(&p_buf[28]);
    p_hdr->numArrays       = read_u16_le(&p_buf[30]);
    p_hdr->estopConfig     = read_u32_le(&p_buf[32]);
    p_hdr->initTableOffset = read_u32_le(&p_buf[36]);
    p_hdr->initTableCount  = read_u32_le(&p_buf[40]);
    for (uint32_t i = 0U; i < VM_THREAD_COUNT; i++) {
        p_hdr->threadOffset[i] = read_u32_le(&p_buf[44U + (i * 4U)]);
    }
}

static bool slot_in_bounds(uint16_t slotId)
{
    uint16_t idx  = slotId & VM_SLOT_INDEX_MASK;
    uint8_t  type = (uint8_t)(slotId >> VM_SLOT_TYPE_SHIFT);
    switch (type) {
        case VM_TYPE_BOOL:  return idx < VM_MAX_BOOL_SLOTS;
        case VM_TYPE_INT:   return idx < VM_MAX_INT_SLOTS;
        case VM_TYPE_LONG:  return idx < VM_MAX_LONG_SLOTS;
        case VM_TYPE_FLOAT: return idx < VM_MAX_FLOAT_SLOTS;
        default:            return false;
    }
}

#if defined(__GNUC__)
#define VM_NOINLINE __attribute__((noinline))
#else
#define VM_NOINLINE
#endif

static VM_NOINLINE uint8_t read_bool(const VmInstance_t *p_vm, uint16_t slotId)
{
    uint16_t idx  = slotId & VM_SLOT_INDEX_MASK;
    uint8_t  type = (uint8_t)(slotId >> VM_SLOT_TYPE_SHIFT);
    switch (type) {
        case VM_TYPE_BOOL:  return (idx < VM_MAX_BOOL_SLOTS) ? (p_vm->boolRam[idx] != 0U ? 1U : 0U) : 0U;
        case VM_TYPE_INT:   return (idx < VM_MAX_INT_SLOTS) ? (p_vm->intRam[idx] != 0 ? 1U : 0U) : 0U;
        case VM_TYPE_LONG:  return (idx < VM_MAX_LONG_SLOTS) ? (p_vm->longRam[idx] != 0 ? 1U : 0U) : 0U;
        case VM_TYPE_FLOAT: return (idx < VM_MAX_FLOAT_SLOTS) ? (p_vm->floatRam[idx] != 0.0f ? 1U : 0U) : 0U;
        default:            return 0U;
    }
}

static VM_NOINLINE int32_t read_int(const VmInstance_t *p_vm, uint16_t slotId)
{
    uint16_t idx  = slotId & VM_SLOT_INDEX_MASK;
    uint8_t  type = (uint8_t)(slotId >> VM_SLOT_TYPE_SHIFT);
    switch (type) {
        case VM_TYPE_BOOL:  return (idx < VM_MAX_BOOL_SLOTS) ? (int32_t)(p_vm->boolRam[idx] != 0U ? 1 : 0) : 0;
        case VM_TYPE_INT:   return (idx < VM_MAX_INT_SLOTS) ? p_vm->intRam[idx] : 0;
        case VM_TYPE_LONG:  return (idx < VM_MAX_LONG_SLOTS) ? (int32_t)p_vm->longRam[idx] : 0;
        case VM_TYPE_FLOAT: return (idx < VM_MAX_FLOAT_SLOTS) ? vm_f2i(p_vm->floatRam[idx]) : 0;
        default:            return 0;
    }
}

static VM_NOINLINE int64_t read_long(const VmInstance_t *p_vm, uint16_t slotId)
{
    uint16_t idx  = slotId & VM_SLOT_INDEX_MASK;
    uint8_t  type = (uint8_t)(slotId >> VM_SLOT_TYPE_SHIFT);
    switch (type) {
        case VM_TYPE_BOOL:  return (idx < VM_MAX_BOOL_SLOTS) ? (int64_t)(p_vm->boolRam[idx] != 0U ? 1 : 0) : 0;
        case VM_TYPE_INT:   return (idx < VM_MAX_INT_SLOTS) ? (int64_t)p_vm->intRam[idx] : 0;
        case VM_TYPE_LONG:  return (idx < VM_MAX_LONG_SLOTS) ? p_vm->longRam[idx] : 0;
        case VM_TYPE_FLOAT: return (idx < VM_MAX_FLOAT_SLOTS) ? vm_f2l(p_vm->floatRam[idx]) : 0;
        default:            return 0;
    }
}

static VM_NOINLINE float read_float(const VmInstance_t *p_vm, uint16_t slotId)
{
    uint16_t idx  = slotId & VM_SLOT_INDEX_MASK;
    uint8_t  type = (uint8_t)(slotId >> VM_SLOT_TYPE_SHIFT);
    switch (type) {
        case VM_TYPE_BOOL:  return (idx < VM_MAX_BOOL_SLOTS) ? (p_vm->boolRam[idx] != 0U ? 1.0f : 0.0f) : 0.0f;
        case VM_TYPE_INT:   return (idx < VM_MAX_INT_SLOTS) ? (float)p_vm->intRam[idx] : 0.0f;
        case VM_TYPE_LONG:  return (idx < VM_MAX_LONG_SLOTS) ? (float)p_vm->longRam[idx] : 0.0f;
        case VM_TYPE_FLOAT: return (idx < VM_MAX_FLOAT_SLOTS) ? p_vm->floatRam[idx] : 0.0f;
        default:            return 0.0f;
    }
}

/* ---- Exact mixed long/float ordering without double arithmetic ----
 * A compare operand is either an exact int64 (LONG slots) or a float (every other type,
 * as read_float gives it). The result matches comparing both values promoted to double:
 * VM_ORD_UNORDERED when a NaN is involved, so every relation except "!=" is false. */
#define VM_ORD_LT        (-1)
#define VM_ORD_EQ        0
#define VM_ORD_GT        1
#define VM_ORD_UNORDERED 2

typedef struct {
    bool    isLong;
    int64_t l;
    float   f;
} VmNum_t;

static VM_NOINLINE VmNum_t read_num(const VmInstance_t *p_vm, uint16_t slotId)
{
    VmNum_t n;
    n.isLong = ((uint8_t)(slotId >> VM_SLOT_TYPE_SHIFT) == VM_TYPE_LONG);
    n.l      = n.isLong ? read_long(p_vm, slotId) : 0;
    n.f      = n.isLong ? 0.0f : read_float(p_vm, slotId);
    return n;
}

static int8_t ord_long_float(int64_t l, float f)
{
    if (f != f) {
        return VM_ORD_UNORDERED;
    }
    if (f >= 9223372036854775808.0f) {           /* >= 2^63 (and +inf) */
        return VM_ORD_LT;
    }
    if (f < -9223372036854775808.0f) {           /* < -2^63 (and -inf) */
        return VM_ORD_GT;
    }
    int64_t t = (int64_t)f;                      /* exact integer part, |f| < 2^63 */
    if (l != t) {
        return (l < t) ? VM_ORD_LT : VM_ORD_GT;
    }
    float frac = f - (float)t;                   /* exact: t is representable as float */
    return (frac > 0.0f) ? VM_ORD_LT : ((frac < 0.0f) ? VM_ORD_GT : VM_ORD_EQ);
}

static VM_NOINLINE int8_t vm_num_ord(const VmNum_t *p_a, const VmNum_t *p_b)
{
    if (p_a->isLong && p_b->isLong) {
        return (p_a->l < p_b->l) ? VM_ORD_LT : ((p_a->l > p_b->l) ? VM_ORD_GT : VM_ORD_EQ);
    }
    if (p_a->isLong) {
        return ord_long_float(p_a->l, p_b->f);
    }
    if (p_b->isLong) {
        int8_t o = ord_long_float(p_b->l, p_a->f);
        return (o == VM_ORD_UNORDERED) ? o : (int8_t)-o;
    }
    if (p_a->f < p_b->f) { return VM_ORD_LT; }
    if (p_a->f > p_b->f) { return VM_ORD_GT; }
    return (p_a->f == p_b->f) ? VM_ORD_EQ : VM_ORD_UNORDERED;
}

static uint8_t vm_encode_ch455g_seg(int32_t code, bool dp)
{
    static const uint8_t kSegLut[16] = {
        0x3FU, 0x06U, 0x5BU, 0x4FU, 0x66U, 0x6DU, 0x7DU, 0x07U,
        0x7FU, 0x6FU, 0x77U, 0x7CU, 0x39U, 0x5EU, 0x79U, 0x71U
    };
    uint8_t seg = 0x00U;
    if (code >= 0 && code <= 15) {
        seg = kSegLut[code];
    } else if (code == -2) {
        seg = 0x40U;
    } else if (code >= 0x100) {
        seg = (uint8_t)(code & 0xFF);
    }
    if (dp) {
        seg |= 0x80U;
    }
    return seg;
}

static VM_NOINLINE void write_bool(VmInstance_t *p_vm, uint16_t slotId, uint8_t val)
{
    uint16_t idx  = slotId & VM_SLOT_INDEX_MASK;
    uint8_t  type = (uint8_t)(slotId >> VM_SLOT_TYPE_SHIFT);
    uint8_t  bVal = (val != 0U) ? 1U : 0U;
    switch (type) {
        case VM_TYPE_BOOL:  if (idx < VM_MAX_BOOL_SLOTS) { p_vm->boolRam[idx] = bVal; } break;
        case VM_TYPE_INT:   if (idx < VM_MAX_INT_SLOTS) { p_vm->intRam[idx] = (int32_t)bVal; } break;
        case VM_TYPE_LONG:  if (idx < VM_MAX_LONG_SLOTS) { p_vm->longRam[idx] = (int64_t)bVal; } break;
        case VM_TYPE_FLOAT: if (idx < VM_MAX_FLOAT_SLOTS) { p_vm->floatRam[idx] = (float)bVal; } break;
        default:            break;
    }
}

static VM_NOINLINE void write_int(VmInstance_t *p_vm, uint16_t slotId, int32_t val)
{
    uint16_t idx  = slotId & VM_SLOT_INDEX_MASK;
    uint8_t  type = (uint8_t)(slotId >> VM_SLOT_TYPE_SHIFT);
    switch (type) {
        case VM_TYPE_BOOL:  if (idx < VM_MAX_BOOL_SLOTS) { p_vm->boolRam[idx] = (val != 0) ? 1U : 0U; } break;
        case VM_TYPE_INT:   if (idx < VM_MAX_INT_SLOTS) { p_vm->intRam[idx] = val; } break;
        case VM_TYPE_LONG:  if (idx < VM_MAX_LONG_SLOTS) { p_vm->longRam[idx] = (int64_t)val; } break;
        case VM_TYPE_FLOAT: if (idx < VM_MAX_FLOAT_SLOTS) { p_vm->floatRam[idx] = (float)val; } break;
        default:            break;
    }
}

static VM_NOINLINE void write_long(VmInstance_t *p_vm, uint16_t slotId, int64_t val)
{
    uint16_t idx  = slotId & VM_SLOT_INDEX_MASK;
    uint8_t  type = (uint8_t)(slotId >> VM_SLOT_TYPE_SHIFT);
    switch (type) {
        case VM_TYPE_BOOL:  if (idx < VM_MAX_BOOL_SLOTS) { p_vm->boolRam[idx] = (val != 0) ? 1U : 0U; } break;
        case VM_TYPE_INT:   if (idx < VM_MAX_INT_SLOTS) { p_vm->intRam[idx] = (int32_t)val; } break;
        case VM_TYPE_LONG:  if (idx < VM_MAX_LONG_SLOTS) { p_vm->longRam[idx] = val; } break;
        case VM_TYPE_FLOAT: if (idx < VM_MAX_FLOAT_SLOTS) { p_vm->floatRam[idx] = (float)val; } break;
        default:            break;
    }
}

static VM_NOINLINE void write_float(VmInstance_t *p_vm, uint16_t slotId, float val)
{
    uint16_t idx  = slotId & VM_SLOT_INDEX_MASK;
    uint8_t  type = (uint8_t)(slotId >> VM_SLOT_TYPE_SHIFT);
    switch (type) {
        case VM_TYPE_BOOL:  if (idx < VM_MAX_BOOL_SLOTS) { p_vm->boolRam[idx] = (val != 0.0f) ? 1U : 0U; } break;
        case VM_TYPE_INT:   if (idx < VM_MAX_INT_SLOTS) { p_vm->intRam[idx] = vm_f2i(val); } break;
        case VM_TYPE_LONG:  if (idx < VM_MAX_LONG_SLOTS) { p_vm->longRam[idx] = vm_f2l(val); } break;
        case VM_TYPE_FLOAT: if (idx < VM_MAX_FLOAT_SLOTS) { p_vm->floatRam[idx] = val; } break;
        default:            break;
    }
}

static int64_t days_from_civil(int32_t y, uint32_t m, uint32_t d)
{
    y -= (m <= 2U) ? 1 : 0;
    int64_t era = (y >= 0 ? y : y - 399) / 400;
    uint32_t yoe = (uint32_t)(y - (int32_t)(era * 400));
    uint32_t doy = (153U * (m + (m > 2U ? (uint32_t)-3 : 9U)) + 2U) / 5U + d - 1U;
    uint32_t doe = yoe * 365U + yoe / 4U - yoe / 100U + doy;
    return era * 146097 + (int64_t)doe - 719468;
}

static void civil_from_days(int64_t z, int32_t *p_y, uint32_t *p_m, uint32_t *p_d)
{
    z += 719468;
    int64_t era = (z >= 0 ? z : z - 146096) / 146097;
    uint32_t doe = (uint32_t)(z - era * 146097);
    uint32_t yoe = (doe - doe / 1460U + doe / 36524U - doe / 146096U) / 365U;
    int64_t y = (int64_t)yoe + era * 400;
    uint32_t doy = doe - (365U * yoe + yoe / 4U - yoe / 100U);
    uint32_t mp = (5U * doy + 2U) / 153U;
    *p_d = doy - (153U * mp + 2U) / 5U + 1U;
    *p_m = mp + (mp < 10U ? 3U : (uint32_t)-9);
    *p_y = (int32_t)(y + (*p_m <= 2U ? 1 : 0));
}

static uint8_t tz_days_in_month(int32_t yr, uint32_t m)
{
    if (m == 2U) {
        bool leap = ((yr % 4) == 0 && ((yr % 100) != 0 || (yr % 400) == 0));
        return leap ? 29U : 28U;
    }
    if (m == 4U || m == 6U || m == 9U || m == 11U) {
        return 30U;
    }
    return 31U;
}

static int64_t tz_transition_local_sec(int32_t yr, uint8_t month, int8_t week, uint8_t dow, uint8_t hour)
{
    uint32_t dim = tz_days_in_month(yr, month);
    int32_t day;
    if (week == 0) {
        day = (int32_t)dow;
        if (day < 1) { day = 1; }
        if (day > (int32_t)dim) { day = (int32_t)dim; }
    } else if (week > 0) {
        int64_t d1 = days_from_civil(yr, month, 1U);
        int32_t firstDow = (int32_t)(((d1 + 4) % 7 + 7) % 7);
        int32_t diff = ((int32_t)dow - firstDow + 7) % 7;
        day = 1 + diff + ((int32_t)week - 1) * 7;
        while (day > (int32_t)dim) { day -= 7; }
    } else {
        int64_t dLast = days_from_civil(yr, month, dim);
        int32_t lastDow = (int32_t)(((dLast + 4) % 7 + 7) % 7);
        int32_t diff = (lastDow - (int32_t)dow + 7) % 7;
        day = (int32_t)dim - diff;
    }
    return days_from_civil(yr, month, (uint32_t)day) * 86400 + (int64_t)hour * 3600;
}

typedef struct {
    int16_t stdOffsetMin;
    int16_t dstOffsetMin;
    uint8_t startMonth;
    int8_t  startWeek;
    uint8_t startDow;
    uint8_t startHour;
    uint8_t endMonth;
    int8_t  endWeek;
    uint8_t endDow;
    uint8_t endHour;
} VmTzRule_t;

static void read_tz_rule(const uint8_t *p_inst, VmTzRule_t *p_rule)
{
    p_rule->stdOffsetMin = (int16_t)read_u16_le(&p_inst[18U]);
    p_rule->dstOffsetMin = (int16_t)read_u16_le(&p_inst[20U]);
    p_rule->startMonth   = p_inst[22U];
    p_rule->startWeek    = (int8_t)p_inst[23U];
    p_rule->startDow     = p_inst[24U];
    p_rule->startHour    = p_inst[25U];
    p_rule->endMonth     = p_inst[26U];
    p_rule->endWeek      = (int8_t)p_inst[27U];
    p_rule->endDow       = p_inst[28U];
    p_rule->endHour      = p_inst[29U];
}

static int64_t tz_offset_sec_at_utc(int64_t utcSec, const VmTzRule_t *p_r)
{
    if (p_r->startMonth == 0U || p_r->endMonth == 0U || p_r->dstOffsetMin == 0) {
        return (int64_t)p_r->stdOffsetMin * 60;
    }
    int64_t stdLocal = utcSec + (int64_t)p_r->stdOffsetMin * 60;
    int64_t stdDays  = (stdLocal >= 0) ? (stdLocal / 86400) : ((stdLocal - 86399) / 86400);
    int32_t yr = 1970;
    uint32_t m = 1U, d = 1U;
    civil_from_days(stdDays, &yr, &m, &d);

    int64_t startUtc = tz_transition_local_sec(yr, p_r->startMonth, p_r->startWeek, p_r->startDow, p_r->startHour)
                       - (int64_t)p_r->stdOffsetMin * 60;
    int64_t endUtc   = tz_transition_local_sec(yr, p_r->endMonth, p_r->endWeek, p_r->endDow, p_r->endHour)
                       - (int64_t)(p_r->stdOffsetMin + p_r->dstOffsetMin) * 60;

    bool isDst = (p_r->startMonth < p_r->endMonth)
                 ? (utcSec >= startUtc && utcSec < endUtc)
                 : (utcSec >= startUtc || utcSec < endUtc);
    return (int64_t)(p_r->stdOffsetMin + (isDst ? p_r->dstOffsetMin : 0)) * 60;
}

static int64_t tz_local_to_utc(int32_t yr, uint32_t mon, uint32_t day, int32_t hr, int32_t min, int32_t sec, const VmTzRule_t *p_r)
{
    int64_t localSec = days_from_civil(yr, mon, day) * 86400 + (int64_t)hr * 3600 + (int64_t)min * 60 + (int64_t)sec;
    if (p_r->startMonth == 0U || p_r->endMonth == 0U || p_r->dstOffsetMin == 0) {
        return localSec - (int64_t)p_r->stdOffsetMin * 60;
    }
    int64_t startWall = tz_transition_local_sec(yr, p_r->startMonth, p_r->startWeek, p_r->startDow, p_r->startHour);
    int64_t endWall   = tz_transition_local_sec(yr, p_r->endMonth, p_r->endWeek, p_r->endDow, p_r->endHour);
    bool isDst = (p_r->startMonth < p_r->endMonth)
                 ? (localSec >= startWall && localSec < endWall)
                 : (localSec >= startWall || localSec < endWall);
    return localSec - (int64_t)(p_r->stdOffsetMin + (isDst ? p_r->dstOffsetMin : 0)) * 60;
}

static void apply_init_table(VmInstance_t *p_vm)
{
    uint32_t offset = p_vm->header.initTableOffset;
    uint32_t count  = p_vm->header.initTableCount;
    /* Written so no sum can wrap: an offset near 2^32 used to pass and read before imageBuf. */
    if (offset > p_vm->imageSizeBytes || count > ((p_vm->imageSizeBytes - offset) / VM_INIT_ENTRY_BYTES)) {
        return;
    }
    for (uint32_t i = 0U; i < count; i++) {
        uint32_t entryOff = offset + (i * VM_INIT_ENTRY_BYTES);
        uint16_t slotId = read_u16_le(&p_vm->imageBuf[entryOff]);
        uint64_t rawVal = read_u64_le(&p_vm->imageBuf[entryOff + 4U]);
        uint8_t  rawBytes[VM_MAX_SLOT_BYTES];
        memcpy(rawBytes, &rawVal, sizeof(rawBytes));
        VM_WriteSlotRaw(p_vm, slotId, rawBytes);
    }
}

static void step_pid(VmInstance_t *p_vm, uint16_t dstSlot, uint16_t pvSlot, uint16_t spSlot,
                     uint16_t kpSlot, uint16_t kiSlot, uint16_t kdSlot, uint16_t rstSlot,
                     uint16_t stateIdx, uint32_t dt_us)
{
    if (stateIdx >= VM_MAX_STATE_SLOTS) {
        return;
    }
    VmStateSlot_t *p_st = &p_vm->stateRam[stateIdx];
    if (read_bool(p_vm, rstSlot) != 0U) {
        p_st->accFloat = 0.0f;
        p_st->auxFloat = 0.0f;
        write_float(p_vm, dstSlot, 0.0f);
        return;
    }

    float dt_s  = (dt_us > 0U) ? ((float)dt_us / 1000000.0f) : 0.01f;
    float error = read_float(p_vm, spSlot) - read_float(p_vm, pvSlot);
    if (!isfinite(error)) {
        return;   /* hold the last output: a NaN in the integral would stick until RST */
    }
    float kp    = read_float(p_vm, kpSlot);
    float ki    = read_float(p_vm, kiSlot);
    float kd    = read_float(p_vm, kdSlot);

    p_st->accFloat += error * dt_s;
    float deriv = (error - p_st->auxFloat) / dt_s;
    p_st->auxFloat = error;

    float outVal = (kp * error) + (ki * p_st->accFloat) + (kd * deriv);
    write_float(p_vm, dstSlot, outVal);
}

static float clampf_safe(float v, float lo, float hi)
{
    if (isnan(v) || isinf(v)) { return lo; }
    if (v < lo) { return lo; }
    if (v > hi) { return hi; }
    return v;
}

static void step_pid_ex(VmInstance_t *p_vm, uint8_t flags, uint8_t enabled,
                        uint16_t outSlot, uint16_t pvSlot, uint16_t spSlot,
                        uint16_t kpSlot, uint16_t kiSlot, uint16_t kdSlot,
                        uint16_t manSlot, uint16_t manOutSlot,
                        uint16_t outMinSlot, uint16_t outMaxSlot, uint16_t ffSlot,
                        uint16_t rstSlot, uint16_t errSlot, uint16_t limSlot,
                        uint16_t pidIdx, float tfSec, float deadband, uint32_t dt_us)
{
    if (pidIdx >= VM_MAX_PID_INSTANCES) {
        return;
    }
    VmPidState_t *p_st = &p_vm->pidRam[pidIdx];

    if (enabled == 0U) {
        p_st->prevEn = 0U;
        p_st->initialized = 0U;
        write_float(p_vm, outSlot, 0.0f);
        if (errSlot != VM_SLOT_ALWAYS_ENABLED) { write_float(p_vm, errSlot, 0.0f); }
        if (limSlot != VM_SLOT_ALWAYS_ENABLED) { write_bool(p_vm, limSlot, 0U); }
        return;
    }

    uint32_t nowUs = (p_vm->hal.time_micros != NULL) ? p_vm->hal.time_micros() : 0U;
    float dt_s = (dt_us > 0U) ? ((float)dt_us / 1000000.0f) : 0.01f;
    if (p_vm->hal.time_micros != NULL && p_st->initialized != 0U && p_st->prevEn != 0U) {
        uint32_t elUs = nowUs - p_st->lastUs;
        if (elUs >= 500U && elUs <= 2000000U) {
            dt_s = (float)elUs / 1000000.0f;
        }
    }
    p_st->lastUs = nowUs;

    float minRaw = read_float(p_vm, outMinSlot);
    float maxRaw = read_float(p_vm, outMaxSlot);
    if (isnan(minRaw) || isinf(minRaw)) { minRaw = 0.0f; }
    if (isnan(maxRaw) || isinf(maxRaw)) { maxRaw = 100.0f; }
    float lo = (minRaw < maxRaw) ? minRaw : maxRaw;
    float hi = (minRaw > maxRaw) ? minRaw : maxRaw;

    float pv = read_float(p_vm, pvSlot);
    float sp = read_float(p_vm, spSlot);
    float kp = read_float(p_vm, kpSlot);
    float ki = read_float(p_vm, kiSlot);
    float kd = read_float(p_vm, kdSlot);
    float ff = (ffSlot != VM_SLOT_ALWAYS_ENABLED) ? read_float(p_vm, ffSlot) : 0.0f;
    if (isnan(pv) || isinf(pv) || isnan(sp) || isinf(sp)) {
        float safeOut = clampf_safe(p_st->iTerm, lo, hi);
        write_float(p_vm, outSlot, safeOut);
        if (errSlot != VM_SLOT_ALWAYS_ENABLED) { write_float(p_vm, errSlot, 0.0f); }
        if (limSlot != VM_SLOT_ALWAYS_ENABLED) { write_bool(p_vm, limSlot, (safeOut <= lo || safeOut >= hi) ? 1U : 0U); }
        return;
    }
    if (isnan(kp) || isinf(kp)) { kp = 0.0f; }
    if (isnan(ki) || isinf(ki)) { ki = 0.0f; }
    if (isnan(kd) || isinf(kd)) { kd = 0.0f; }
    if (isnan(ff) || isinf(ff)) { ff = 0.0f; }

    if (rstSlot != VM_SLOT_ALWAYS_ENABLED && read_bool(p_vm, rstSlot) != 0U) {
        p_st->iTerm       = 0.0f;
        p_st->dTerm       = 0.0f;
        p_st->prevPV      = pv;
        p_st->prevErr     = 0.0f;
        p_st->initialized = 1U;
        p_st->prevEn      = 1U;
        float outZ = clampf_safe(ff, lo, hi);
        write_float(p_vm, outSlot, outZ);
        if (errSlot != VM_SLOT_ALWAYS_ENABLED) { write_float(p_vm, errSlot, 0.0f); }
        if (limSlot != VM_SLOT_ALWAYS_ENABLED) { write_bool(p_vm, limSlot, (outZ <= lo || outZ >= hi) ? 1U : 0U); }
        return;
    }

    bool directAction = ((flags & 0x01U) != 0U);
    bool isaForm      = ((flags & 0x02U) != 0U);
    bool derivOnErr   = ((flags & 0x04U) != 0U);

    float rawErr = directAction ? (pv - sp) : (sp - pv);
    float effErr = rawErr;
    if (deadband > 0.0f) {
        if (fabsf(rawErr) <= deadband) {
            effErr = 0.0f;
        } else {
            effErr = (rawErr > 0.0f) ? (rawErr - deadband) : (rawErr + deadband);
        }
    }

    float kiEff = isaForm ? ((ki > 1e-6f) ? (kp / ki) : 0.0f) : ki;
    float kdEff = isaForm ? (kp * kd) : kd;

    if (p_st->initialized == 0U || p_st->prevEn == 0U) {
        p_st->prevPV      = pv;
        p_st->prevErr     = effErr;
        p_st->dTerm       = 0.0f;
        p_st->iTerm       = clampf_safe(p_st->iTerm, lo, hi);
        p_st->initialized = 1U;
        p_st->prevEn      = 1U;
    }

    bool manualMode = (manSlot != VM_SLOT_ALWAYS_ENABLED) && (read_bool(p_vm, manSlot) != 0U);
    float pTerm = kp * effErr;
    float outVal;
    bool saturated;

    if (manualMode) {
        float manVal = (manOutSlot != VM_SLOT_ALWAYS_ENABLED) ? read_float(p_vm, manOutSlot) : 0.0f;
        outVal       = clampf_safe(manVal, lo, hi);
        p_st->iTerm  = clampf_safe(outVal - pTerm - ff, lo - pTerm - ff, hi - pTerm - ff);
        p_st->dTerm  = 0.0f;
        p_st->prevPV = pv;
        p_st->prevErr = effErr;
        saturated    = (manVal <= lo || manVal >= hi);
    } else {
        /* For Direct action (rawErr = PV - SP), d(effErr)/dt at constant SP is +d(PV)/dt;
         * equivalently, apply the action sign (-1 for Direct, +1 for Reverse) to -d(PV)/dt. */
        float measDelta = directAction ? (pv - p_st->prevPV) : -(pv - p_st->prevPV);
        float delta     = derivOnErr ? (effErr - p_st->prevErr) : measDelta;
        if (tfSec > 1e-5f) {
            p_st->dTerm = ((tfSec * p_st->dTerm) + (kdEff * delta)) / (tfSec + dt_s);
        } else {
            p_st->dTerm = (kdEff * delta) / dt_s;
        }
        p_st->prevPV  = pv;
        p_st->prevErr = effErr;

        if (kiEff == 0.0f) {
            p_st->iTerm = 0.0f;
        } else {
            float iCand = p_st->iTerm + (kiEff * effErr * dt_s);
            float unsat = pTerm + iCand + p_st->dTerm + ff;
            if (!((unsat > hi && effErr > 0.0f) || (unsat < lo && effErr < 0.0f))) {
                p_st->iTerm = clampf_safe(iCand, lo - pTerm - ff, hi - pTerm - ff);
            }
        }

        float rawOut = pTerm + p_st->iTerm + p_st->dTerm + ff;
        outVal       = clampf_safe(rawOut, lo, hi);
        saturated    = (rawOut <= lo || rawOut >= hi);
    }

    write_float(p_vm, outSlot, outVal);
    if (errSlot != VM_SLOT_ALWAYS_ENABLED) { write_float(p_vm, errSlot, rawErr); }
    if (limSlot != VM_SLOT_ALWAYS_ENABLED) { write_bool(p_vm, limSlot, saturated ? 1U : 0U); }
}

uint32_t VM_CalcCrc32(const uint8_t *p_data, uint32_t lenBytes)
{
    if (p_data == NULL) {
        return 0U;
    }
    uint32_t crc = VM_CRC32_INIT;
    for (uint32_t i = 0U; i < lenBytes; i++) {
        crc ^= (uint32_t)p_data[i];
        for (uint8_t bit = 0U; bit < 8U; bit++) {
            if ((crc & 1U) != 0U) {
                crc = (crc >> 1U) ^ VM_CRC32_POLY;
            } else {
                crc >>= 1U;
            }
        }
    }
    return crc ^ VM_CRC32_INIT;
}

VmStatus_t VM_Init(VmInstance_t *p_vm, const VmHalVtable_t *p_hal)
{
    if (p_vm == NULL || p_hal == NULL) {
        return VM_ERR_PARAM;
    }
    memset(p_vm, 0, sizeof(*p_vm));
    p_vm->hal      = *p_hal;
    p_vm->runState = VM_STATE_STOPPED;
    return VM_OK;
}

VmStatus_t VM_LoadImage(VmInstance_t *p_vm, const uint8_t *p_image, uint32_t lenBytes)
{
    if (p_vm == NULL || p_image == NULL) {
        return VM_ERR_PARAM;
    }
    if (lenBytes < VM_HEADER_SIZE_BYTES || lenBytes > VM_MAX_IMAGE_BYTES) {
        return VM_ERR_TOO_LARGE;
    }

    VmImageHeader_t hdr;
    parse_header(p_image, &hdr);
    if (hdr.magic != VM_MAGIC_MFLW) {
        return VM_ERR_BAD_MAGIC;
    }
    if (hdr.formatVersion != VM_FORMAT_VERSION) {
        return VM_ERR_BAD_VERSION;
    }
    if (hdr.imageSizeBytes != lenBytes) {
        return VM_ERR_BAD_CRC;
    }

    uint32_t calcCrc = VM_CalcCrc32(&p_image[VM_HEADER_SIZE_BYTES], lenBytes - VM_HEADER_SIZE_BYTES);
    if (calcCrc != hdr.payloadCrc32) {
        return VM_ERR_BAD_CRC;
    }

    /* Structure checks. The IDE never emits images that fail them; a corrupt or crafted one
     * could, and the CRC is no authentication. No sum below can wrap. */
    uint32_t initEnd = hdr.initTableOffset;
    if (hdr.initTableCount != 0U) {
        if (hdr.initTableOffset < VM_HEADER_SIZE_BYTES || hdr.initTableOffset > lenBytes ||
            hdr.initTableCount > ((lenBytes - hdr.initTableOffset) / VM_INIT_ENTRY_BYTES)) {
            return VM_ERR_FAULT_BOUNDS;
        }
        initEnd = hdr.initTableOffset + (hdr.initTableCount * VM_INIT_ENTRY_BYTES);
    }
    for (uint32_t i = 0U; i < VM_THREAD_COUNT; i++) {
        uint32_t off = hdr.threadOffset[i];
        if (off == 0U) {
            continue;   /* thread not present */
        }
        if (off < VM_HEADER_SIZE_BYTES || off >= lenBytes || (lenBytes - off) < 8U ||
            (off >= hdr.initTableOffset && off < initEnd)) {
            return VM_ERR_FAULT_BOUNDS;
        }
    }
    if (hdr.numBoolSlots > VM_MAX_BOOL_SLOTS || hdr.numIntSlots > VM_MAX_INT_SLOTS ||
        hdr.numLongSlots > VM_MAX_LONG_SLOTS || hdr.numFloatSlots > VM_MAX_FLOAT_SLOTS ||
        hdr.numStateSlots > VM_MAX_STATE_SLOTS || hdr.numArrays > VM_MAX_ARRAYS) {
        return VM_ERR_FAULT_BOUNDS;
    }

    p_vm->runState = VM_STATE_STOPPED;
    if (p_image != p_vm->imageBuf) {
        memcpy(p_vm->imageBuf, p_image, lenBytes);
    }
    p_vm->imageSizeBytes = lenBytes;
    p_vm->header         = hdr;
    p_vm->hasValidImage  = true;

    return VM_Reset(p_vm);
}

VmStatus_t VM_Reset(VmInstance_t *p_vm)
{
    if (p_vm == NULL) {
        return VM_ERR_PARAM;
    }
    memset(p_vm->boolRam, 0, sizeof(p_vm->boolRam));
    memset(p_vm->intRam, 0, sizeof(p_vm->intRam));
    memset(p_vm->longRam, 0, sizeof(p_vm->longRam));
    memset(p_vm->floatRam, 0, sizeof(p_vm->floatRam));
    memset(p_vm->stateRam, 0, sizeof(p_vm->stateRam));
    memset(p_vm->movAvgBuf, 0, sizeof(p_vm->movAvgBuf));
    memset(p_vm->movAvgSum, 0, sizeof(p_vm->movAvgSum));
    memset(p_vm->movAvgHead, 0, sizeof(p_vm->movAvgHead));
    memset(p_vm->movAvgCount, 0, sizeof(p_vm->movAvgCount));
    memset(p_vm->arrayRam, 0, sizeof(p_vm->arrayRam));
    memset(p_vm->pidRam, 0, sizeof(p_vm->pidRam));
    memset(p_vm->threadSteps, 0, sizeof(p_vm->threadSteps));
    p_vm->rngState      = 0x12345678U;
    p_vm->lastFaultCode = VM_OK;
    p_vm->lastFaultPc   = 0U;
    p_vm->scanCount     = 0U;

    if (p_vm->hasValidImage) {
        apply_init_table(p_vm);
    }
    return VM_OK;
}

VmStatus_t VM_SetState(VmInstance_t *p_vm, VmRunState_t newState)
{
    if (p_vm == NULL) {
        return VM_ERR_PARAM;
    }
    if (newState == VM_STATE_RUNNING && !p_vm->hasValidImage) {
        return VM_ERR_FAULT_BOUNDS;
    }
    /* A fault aborts a scan midway, so resuming would run on half-updated state: FAULT is
     * left through STOPPED (STOP resets the program, CLEAR_FAULT keeps its values). */
    if (p_vm->runState == VM_STATE_FAULT &&
        (newState == VM_STATE_RUNNING || newState == VM_STATE_PAUSED)) {
        return VM_ERR_PARAM;
    }
    /* START must not override a latched E-stop: ESTOP_RESET or the program's reset clears it. */
    if (newState == VM_STATE_RUNNING && p_vm->estopActive != 0U) {
        return VM_ERR_ESTOP_ACTIVE;
    }
    if (newState == VM_STATE_RUNNING && p_vm->runState == VM_STATE_STOPPED) {
        p_vm->lastFaultCode = VM_OK;   /* START acknowledges a fault left while stopped (watchdog reset) */
        p_vm->lastFaultPc   = 0U;
    }
    p_vm->runState = newState;
    return VM_OK;
}

VmRunState_t VM_GetState(const VmInstance_t *p_vm)
{
    return (p_vm != NULL) ? p_vm->runState : VM_STATE_FAULT;
}

uint8_t VM_GetSlotSize(uint16_t slotId)
{
    uint8_t type = (uint8_t)(slotId >> VM_SLOT_TYPE_SHIFT);
    switch (type) {
        case VM_TYPE_BOOL:  return 1U;
        case VM_TYPE_INT:   return 4U;
        case VM_TYPE_LONG:  return 8U;
        case VM_TYPE_FLOAT: return 4U;
        default:            return 0U;
    }
}

uint8_t VM_ReadSlotRaw(const VmInstance_t *p_vm, uint16_t slotId, uint8_t *p_outBuf)
{
    if (p_vm == NULL || p_outBuf == NULL || !slot_in_bounds(slotId)) {
        return 0U;
    }
    uint16_t idx  = slotId & VM_SLOT_INDEX_MASK;
    uint8_t  type = (uint8_t)(slotId >> VM_SLOT_TYPE_SHIFT);
    switch (type) {
        case VM_TYPE_BOOL:
            p_outBuf[0] = p_vm->boolRam[idx];
            return 1U;
        case VM_TYPE_INT:
            memcpy(p_outBuf, &p_vm->intRam[idx], sizeof(int32_t));
            return 4U;
        case VM_TYPE_LONG: {
            uint32_t primask = vm_irq_save();
            memcpy(p_outBuf, &p_vm->longRam[idx], sizeof(int64_t));
            vm_irq_restore(primask);
            return 8U;
        }
        case VM_TYPE_FLOAT:
            memcpy(p_outBuf, &p_vm->floatRam[idx], sizeof(float));
            return 4U;
        default:
            return 0U;
    }
}

uint8_t VM_WriteSlotRaw(VmInstance_t *p_vm, uint16_t slotId, const uint8_t *p_inBuf)
{
    if (p_vm == NULL || p_inBuf == NULL || !slot_in_bounds(slotId)) {
        return 0U;
    }
    uint16_t idx  = slotId & VM_SLOT_INDEX_MASK;
    uint8_t  type = (uint8_t)(slotId >> VM_SLOT_TYPE_SHIFT);
    switch (type) {
        case VM_TYPE_BOOL:
            p_vm->boolRam[idx] = (p_inBuf[0] != 0U) ? 1U : 0U;
            return 1U;
        case VM_TYPE_INT:
            memcpy(&p_vm->intRam[idx], p_inBuf, sizeof(int32_t));
            return 4U;
        case VM_TYPE_LONG: {
            uint32_t primask = vm_irq_save();
            memcpy(&p_vm->longRam[idx], p_inBuf, sizeof(int64_t));
            vm_irq_restore(primask);
            return 8U;
        }
        case VM_TYPE_FLOAT:
            memcpy(&p_vm->floatRam[idx], p_inBuf, sizeof(float));
            return 4U;
        default:
            return 0U;
    }
}

void VM_CheckEStop(VmInstance_t *p_vm)
{
    if (p_vm == NULL || !p_vm->hasValidImage) {
        return;
    }
    uint32_t cfg = p_vm->header.estopConfig;
    if ((cfg & 0x01U) == 0U) {
        return;
    }

    uint16_t mask = (uint16_t)(p_vm->estopMask & 0x8000U);
    if (p_vm->hal.di_read != NULL) {
        for (uint8_t i = 0U; i < 4U; i++) {
            uint32_t ruleBits = (cfg >> (4U + (i * 7U))) & 0x7FU;
            if ((ruleBits & 0x01U) == 0U) {
                continue;
            }
            bool     activeLow = ((ruleBits & 0x02U) != 0U);
            uint16_t ch        = (uint16_t)((ruleBits >> 2U) & 0x1FU);
            uint8_t  high      = (p_vm->hal.di_read(ch) != 0U) ? 1U : 0U;
            bool     tripped   = activeLow ? (high == 0U) : (high != 0U);
            if (tripped) {
                mask |= (uint16_t)(1U << i);
            }
        }
    }

    if (mask != 0U) {
        p_vm->estopActive = 1U;
        p_vm->estopMask   = mask;
        if (p_vm->runState == VM_STATE_RUNNING) {
            p_vm->runState = VM_STATE_ESTOP;
        }
    } else if ((cfg & 0x04U) == 0U) {
        p_vm->estopActive = 0U;
        p_vm->estopMask   = 0U;
        if (p_vm->runState == VM_STATE_ESTOP) {
            p_vm->runState = VM_STATE_RUNNING;
        }
    }
}

/* Writes an optional output pin: a slot of VM_SLOT_ALWAYS_ENABLED means "not wired". */
static void write_opt_bool(VmInstance_t *p_vm, uint16_t slotId, bool val)
{
    if (slotId != VM_SLOT_ALWAYS_ENABLED) {
        write_bool(p_vm, slotId, val ? 1U : 0U);
    }
}

/* One sensor read through the HAL. False when no HAL hook is installed. */
static bool vm_comm_read(VmInstance_t *p_vm, uint8_t kind, uint16_t srcA, int64_t tx,
                         int64_t *p_rx, int32_t *p_err)
{
    *p_rx  = 0;
    *p_err = 1;
    if (p_vm->hal.comm_exec == NULL) {
        return false;
    }
    p_vm->hal.comm_exec(kind, srcA, tx, p_rx, p_err);
    return true;
}

static float vm_bits_to_float(int64_t raw)
{
    uint32_t bits = (uint32_t)(uint64_t)raw;
    float    f;
    memcpy(&f, &bits, sizeof(f));
    return f;
}

/* Instruction length in bytes for every fixed-length opcode (indexed by opcode; 8 for all
 * others, whose cases compute their own length). One bounds check before the dispatch replaces a
 * "nextPc = pc + N; if (nextPc > size) break;" pair in each case. Generated from the cases. */
static const uint8_t kVmOpLen[128] = {
     8,  8, 16,  8,  8,  8,  8,  8,  8,  8, 24, 24,  8,  8,  8,  8,
     8,  8,  8,  8,  8,  8,  8, 12, 12,  8, 12, 12, 12, 12,  8,  8,
    12, 12, 12, 12, 12, 12, 12, 12,  8,  8,  8,  8,  8, 12, 16, 16,
    20, 12, 12, 12, 44,  8,  8,  8, 12, 12, 16,  8,  8,  8, 12,  8,
    12, 12, 12, 12, 12, 12, 12, 16, 12,  8,  8,  8,  8,  8,  8,  8,
    16, 12, 12, 12,  8, 12, 16, 16, 20, 16,  8,  8,  8,  8,  8,  8,
     8, 32, 32, 12, 16,  8, 12, 12, 16, 12, 20, 16, 16,  8,  8,  8,
     8,  8, 12,  8,  8,  8, 36, 32, 32, 20, 24,  8,  8,  8,  8,  8,
};

VmStatus_t VM_StepThread(VmInstance_t *p_vm, uint8_t threadId, uint32_t dt_us)
{
    if (p_vm == NULL || threadId >= VM_THREAD_COUNT) {
        return VM_ERR_PARAM;
    }
    if (!p_vm->hasValidImage) {
        return VM_OK;
    }
    if (threadId == 0U) {
        if (p_vm->runState != VM_STATE_ESTOP) {
            return VM_OK;
        }
    } else if (p_vm->runState != VM_STATE_RUNNING) {
        return VM_OK;
    }

    uint32_t pc = p_vm->header.threadOffset[threadId];
    if (pc == 0U || pc >= p_vm->imageSizeBytes) {
        return VM_OK;
    }

    /* FirstScan is per thread: true on this thread's first step after a load or reset.
     * Keep bit 31 latched once reached so wrapping past 2^31 never lands on 0 and re-triggers FirstScan. */
    uint32_t threadScan = p_vm->threadSteps[threadId];
    bool     firstScan  = (threadScan == 0U);
    p_vm->threadSteps[threadId] = (threadScan == UINT32_MAX) ? 0x80000000U : (threadScan + 1U);
    uint32_t prevPc = pc;

    uint32_t start_us = (p_vm->hal.time_micros != NULL) ? p_vm->hal.time_micros() : 0U;
    uint32_t fuel     = VM_MAX_LOOP_FUEL;
    uint32_t dt_ms    = dt_us / 1000U;
    if (dt_ms == 0U && dt_us > 0U) {
        dt_ms = 1U;
    }

    for (;;) {
        /* pc < size first: a jump before the image start wraps pc to ~4e9, and "pc + 8 <= size"
         * would then overflow and pass. Every thread ends in HALT, so leaving the image or a
         * truncated instruction means a corrupt image: fault instead of ending as success. */
        if (pc >= p_vm->imageSizeBytes || (p_vm->imageSizeBytes - pc) < 8U) {
            return vm_fault(p_vm, VM_ERR_FAULT_BOUNDS, prevPc);
        }
        uint8_t  opcode = p_vm->imageBuf[pc];
        uint8_t  flags  = p_vm->imageBuf[pc + 1U];
        uint16_t enSlot = read_u16_le(&p_vm->imageBuf[pc + 2U]);
        uint16_t dst    = read_u16_le(&p_vm->imageBuf[pc + 4U]);
        uint16_t srcA   = read_u16_le(&p_vm->imageBuf[pc + 6U]);

        if (opcode == VM_OP_HALT) {
            break;
        }
        if (opcode == VM_OP_NOP) {
            pc += 8U;
            continue;
        }

        // Fixed word counts per instruction format (variable-length cases override nextPc)
        uint32_t nextPc = pc + ((opcode < sizeof(kVmOpLen)) ? kVmOpLen[opcode] : 8U);
        if (nextPc > p_vm->imageSizeBytes) {
            return vm_fault(p_vm, VM_ERR_FAULT_BOUNDS, pc);
        }
        bool     enabled = (enSlot == VM_SLOT_ALWAYS_ENABLED) || (read_bool(p_vm, enSlot) != 0U);

        switch (opcode) {
            case VM_OP_ESTOP_CHECK: {
                uint16_t tripSlot = read_u16_le(&p_vm->imageBuf[pc + 8U]);
                uint16_t srcSlot  = read_u16_le(&p_vm->imageBuf[pc + 10U]);
                uint16_t stateIdx = read_u16_le(&p_vm->imageBuf[pc + 12U]);
                if (stateIdx < VM_MAX_STATE_SLOTS) {
                    uint8_t rst     = enabled ? read_bool(p_vm, srcA) : 0U;
                    uint8_t prevRst = p_vm->stateRam[stateIdx].prevBool;
                    p_vm->stateRam[stateIdx].prevBool = rst;
                    if (rst != 0U && prevRst == 0U && p_vm->estopActive != 0U) {
                        p_vm->estopActive = 0U;
                        p_vm->estopMask   = 0U;
                        if (p_vm->runState == VM_STATE_ESTOP) {
                            p_vm->runState = VM_STATE_RUNNING;
                        }
                    }
                }
                uint8_t tripped = (p_vm->estopActive != 0U) ? 1U : 0U;
                write_bool(p_vm, dst, tripped ? 0U : 1U);
                if (tripSlot != VM_SLOT_ALWAYS_ENABLED) {
                    write_bool(p_vm, tripSlot, tripped);
                }
                if (srcSlot != VM_SLOT_ALWAYS_ENABLED) {
                    write_int(p_vm, srcSlot, (int32_t)p_vm->estopMask);
                }
                break;
            }
            case VM_OP_JMP: {
                int16_t relBytes = (int16_t)srcA;
                if (relBytes <= 0) {
                    if (fuel == 0U) {
                        p_vm->lastFaultCode = VM_ERR_FAULT_FUEL;
                        p_vm->lastFaultPc   = (uint16_t)pc;
                        p_vm->runState      = VM_STATE_FAULT;
                        return VM_ERR_FAULT_FUEL;
                    }
                    fuel--;
                }
                nextPc = (uint32_t)((int32_t)pc + (int32_t)relBytes);
                break;
            }
            case VM_OP_JMP_FALSE: {
                int16_t relBytes = (int16_t)srcA;
                if (read_bool(p_vm, dst) == 0U) {
                    if (relBytes <= 0) {
                        if (fuel == 0U) {
                            p_vm->lastFaultCode = VM_ERR_FAULT_FUEL;
                            p_vm->lastFaultPc   = (uint16_t)pc;
                            p_vm->runState      = VM_STATE_FAULT;
                            return VM_ERR_FAULT_FUEL;
                        }
                        fuel--;
                    }
                    nextPc = (uint32_t)((int32_t)pc + (int32_t)relBytes);
                }
                break;
            }
            case VM_OP_MOV:
            case VM_OP_CAST: {
                if (enabled) {
                    uint8_t dstType = (uint8_t)(dst >> VM_SLOT_TYPE_SHIFT);
                    if (dstType == VM_TYPE_BOOL)       { write_bool(p_vm, dst, read_bool(p_vm, srcA)); }
                    else if (dstType == VM_TYPE_INT)   { write_int(p_vm, dst, read_int(p_vm, srcA)); }
                    else if (dstType == VM_TYPE_LONG)  { write_long(p_vm, dst, read_long(p_vm, srcA)); }
                    else                               { write_float(p_vm, dst, read_float(p_vm, srcA)); }
                }
                break;
            }
            case VM_OP_PACK8: {
                if (enabled) {
                    uint8_t packed = 0U;
                    for (uint8_t i = 0U; i < 8U; i++) {
                        uint16_t bSlot = (i == 0U) ? srcA : read_u16_le(&p_vm->imageBuf[pc + 6U + ((uint32_t)i * 2U)]);
                        if (read_bool(p_vm, bSlot) != 0U) {
                            uint8_t bitIdx = (flags != 0U) ? (uint8_t)(7U - i) : i;
                            packed |= (uint8_t)(1U << bitIdx);
                        }
                    }
                    write_int(p_vm, dst, (int32_t)packed);
                }
                break;
            }
            case VM_OP_UNPACK8: {
                if (enabled) {
                    uint32_t val = (uint32_t)read_int(p_vm, srcA);
                    for (uint8_t i = 0U; i < 8U; i++) {
                        uint16_t bSlot = (i == 0U) ? dst : read_u16_le(&p_vm->imageBuf[pc + 6U + ((uint32_t)i * 2U)]);
                        uint8_t bitIdx = (flags != 0U) ? (uint8_t)(7U - i) : i;
                        write_bool(p_vm, bSlot, ((val >> bitIdx) & 1U) ? 1U : 0U);
                    }
                }
                break;
            }
            case VM_OP_NOT: {
                if (enabled) {
                    write_bool(p_vm, dst, (read_bool(p_vm, srcA) == 0U) ? 1U : 0U);
                }
                break;
            }
            case VM_OP_AND:
            case VM_OP_NAND:
            case VM_OP_OR:
            case VM_OP_NOR:
            case VM_OP_XOR:
            case VM_OP_XNOR: {
                // Word 2 holds srcB + optional extra slots based on flags (input count)
                uint8_t argc = (flags >= 2U) ? flags : 2U;
                uint32_t extraWords = (uint32_t)((argc - 1U + 1U) / 2U);
                nextPc = pc + 8U + (extraWords * 4U);
                if (nextPc > p_vm->imageSizeBytes) { break; }
                if (enabled) {
                    uint8_t acc = read_bool(p_vm, srcA);
                    for (uint8_t k = 1U; k < argc; k++) {
                        uint16_t s = read_u16_le(&p_vm->imageBuf[pc + 8U + ((uint32_t)(k - 1U) * 2U)]);
                        uint8_t  v = read_bool(p_vm, s);
                        if (opcode == VM_OP_AND || opcode == VM_OP_NAND)      { acc &= v; }
                        else if (opcode == VM_OP_OR || opcode == VM_OP_NOR)   { acc |= v; }
                        else                                                  { acc ^= v; }
                    }
                    if (opcode == VM_OP_NAND || opcode == VM_OP_NOR || opcode == VM_OP_XNOR) {
                        acc = (acc == 0U) ? 1U : 0U;
                    }
                    write_bool(p_vm, dst, acc);
                }
                break;
            }
            case VM_OP_RS:
            case VM_OP_SR: {
                uint16_t rSlot    = read_u16_le(&p_vm->imageBuf[pc + 8U]);
                uint16_t nqSlot   = read_u16_le(&p_vm->imageBuf[pc + 10U]);
                if (enabled) {
                    uint8_t sVal = read_bool(p_vm, srcA);
                    uint8_t rVal = read_bool(p_vm, rSlot);
                    uint8_t qVal = read_bool(p_vm, dst);
                    if (opcode == VM_OP_RS) {
                        if (rVal != 0U)      { qVal = 0U; }
                        else if (sVal != 0U) { qVal = 1U; }
                    } else {
                        if (sVal != 0U)      { qVal = 1U; }
                        else if (rVal != 0U) { qVal = 0U; }
                    }
                    write_bool(p_vm, dst, qVal);
                    if (nqSlot != VM_SLOT_ALWAYS_ENABLED) {
                        write_bool(p_vm, nqSlot, (qVal == 0U) ? 1U : 0U);
                    }
                }
                break;
            }
            case VM_OP_LD_CONTACT: {
                uint16_t stateIdx = read_u16_le(&p_vm->imageBuf[pc + 8U]);
                uint8_t  opVal    = read_bool(p_vm, srcA);
                uint8_t  pass     = 0U;
                if (flags == VM_LD_CONTACT_NO) {
                    pass = opVal;
                } else if (flags == VM_LD_CONTACT_NC) {
                    pass = (opVal == 0U) ? 1U : 0U;
                } else if (stateIdx < VM_MAX_STATE_SLOTS) {
                    uint8_t prev = p_vm->stateRam[stateIdx].prevBool;
                    p_vm->stateRam[stateIdx].prevBool = opVal;
                    pass = (flags == VM_LD_CONTACT_POS) ? ((opVal != 0U && prev == 0U) ? 1U : 0U)
                                                        : ((opVal == 0U && prev != 0U) ? 1U : 0U);
                }
                write_bool(p_vm, dst, (enabled && pass != 0U) ? 1U : 0U);
                break;
            }
            case VM_OP_LD_COIL: {
                uint16_t stateIdx = read_u16_le(&p_vm->imageBuf[pc + 8U]);
                uint8_t  pwr      = enabled ? 1U : 0U;
                if (flags == VM_LD_COIL_NORMAL) {
                    write_bool(p_vm, dst, pwr);
                } else if (flags == VM_LD_COIL_NEGATED) {
                    write_bool(p_vm, dst, (pwr == 0U) ? 1U : 0U);
                } else if (flags == VM_LD_COIL_SET && pwr != 0U) {
                    write_bool(p_vm, dst, 1U);
                } else if (flags == VM_LD_COIL_RESET && pwr != 0U) {
                    write_bool(p_vm, dst, 0U);
                } else if ((flags == VM_LD_COIL_POS || flags == VM_LD_COIL_NEG) && stateIdx < VM_MAX_STATE_SLOTS) {
                    uint8_t prev = p_vm->stateRam[stateIdx].prevBool;
                    p_vm->stateRam[stateIdx].prevBool = pwr;
                    uint8_t pulse = (flags == VM_LD_COIL_POS) ? ((pwr != 0U && prev == 0U) ? 1U : 0U)
                                                               : ((pwr == 0U && prev != 0U) ? 1U : 0U);
                    write_bool(p_vm, dst, pulse);
                }
                break;
            }
            case VM_OP_ADD:
            case VM_OP_SUB:
            case VM_OP_MUL:
            case VM_OP_MIN:
            case VM_OP_MAX: {
                uint16_t srcB = read_u16_le(&p_vm->imageBuf[pc + 8U]);
                if (enabled) {
                    uint8_t dstType = (uint8_t)(dst >> VM_SLOT_TYPE_SHIFT);
                    if (dstType == VM_TYPE_FLOAT) {
                        float a = read_float(p_vm, srcA);
                        float b = read_float(p_vm, srcB);
                        float r = 0.0f;
                        if (opcode == VM_OP_ADD)      { r = a + b; }
                        else if (opcode == VM_OP_SUB) { r = a - b; }
                        else if (opcode == VM_OP_MUL) { r = a * b; }
                        else if (opcode == VM_OP_MIN) { r = (a < b) ? a : b; }
                        else                          { r = (a > b) ? a : b; }
                        write_float(p_vm, dst, r);
                    } else if (dstType == VM_TYPE_LONG) {
                        int64_t a = read_long(p_vm, srcA);
                        int64_t b = read_long(p_vm, srcB);
                        int64_t r = 0;
                        /* unsigned: overflow wraps instead of being undefined (same C runs in the IDE) */
                        if (opcode == VM_OP_ADD)      { r = (int64_t)((uint64_t)a + (uint64_t)b); }
                        else if (opcode == VM_OP_SUB) { r = (int64_t)((uint64_t)a - (uint64_t)b); }
                        else if (opcode == VM_OP_MUL) { r = (int64_t)((uint64_t)a * (uint64_t)b); }
                        else if (opcode == VM_OP_MIN) { r = (a < b) ? a : b; }
                        else                          { r = (a > b) ? a : b; }
                        write_long(p_vm, dst, r);
                    } else {
                        int32_t a = read_int(p_vm, srcA);
                        int32_t b = read_int(p_vm, srcB);
                        int32_t r = 0;
                        if (opcode == VM_OP_ADD)      { r = (int32_t)((uint32_t)a + (uint32_t)b); }
                        else if (opcode == VM_OP_SUB) { r = (int32_t)((uint32_t)a - (uint32_t)b); }
                        else if (opcode == VM_OP_MUL) { r = (int32_t)((uint32_t)a * (uint32_t)b); }
                        else if (opcode == VM_OP_MIN) { r = (a < b) ? a : b; }
                        else                          { r = (a > b) ? a : b; }
                        write_int(p_vm, dst, r);
                    }
                }
                break;
            }
            case VM_OP_DIV:
            case VM_OP_MOD: {
                uint16_t srcB    = read_u16_le(&p_vm->imageBuf[pc + 8U]);
                uint16_t errSlot = read_u16_le(&p_vm->imageBuf[pc + 10U]);
                if (enabled) {
                    uint8_t dstType = (uint8_t)(dst >> VM_SLOT_TYPE_SHIFT);
                    if (dstType == VM_TYPE_FLOAT) {
                        float a = read_float(p_vm, srcA);
                        float b = read_float(p_vm, srcB);
                        if (fabsf(b) < 1e-12f) {
                            write_float(p_vm, dst, 0.0f);
                            if (errSlot != VM_SLOT_ALWAYS_ENABLED) { write_bool(p_vm, errSlot, 1U); }
                        } else {
                            write_float(p_vm, dst, (opcode == VM_OP_DIV) ? (a / b) : fmodf(a, b));
                            if (errSlot != VM_SLOT_ALWAYS_ENABLED) { write_bool(p_vm, errSlot, 0U); }
                        }
                    } else if (dstType == VM_TYPE_LONG) {
                        int64_t b = read_long(p_vm, srcB);
                        if (b == 0) {
                            write_long(p_vm, dst, 0);
                            if (errSlot != VM_SLOT_ALWAYS_ENABLED) { write_bool(p_vm, errSlot, 1U); }
                        } else {
                            int64_t a = read_long(p_vm, srcA);
                            int64_t r;
                            if (b == -1) {   /* INT64_MIN / -1 traps on x86 (IDE simulator) */
                                r = (opcode == VM_OP_DIV) ? (int64_t)(0ULL - (uint64_t)a) : 0;
                            } else {
                                r = (opcode == VM_OP_DIV) ? (a / b) : (a % b);
                            }
                            write_long(p_vm, dst, r);
                            if (errSlot != VM_SLOT_ALWAYS_ENABLED) { write_bool(p_vm, errSlot, 0U); }
                        }
                    } else {
                        int32_t b = read_int(p_vm, srcB);
                        if (b == 0) {
                            write_int(p_vm, dst, 0);
                            if (errSlot != VM_SLOT_ALWAYS_ENABLED) { write_bool(p_vm, errSlot, 1U); }
                        } else {
                            int32_t a = read_int(p_vm, srcA);
                            int32_t r;
                            if (b == -1) {
                                r = (opcode == VM_OP_DIV) ? (int32_t)(0U - (uint32_t)a) : 0;
                            } else {
                                r = (opcode == VM_OP_DIV) ? (a / b) : (a % b);
                            }
                            write_int(p_vm, dst, r);
                            if (errSlot != VM_SLOT_ALWAYS_ENABLED) { write_bool(p_vm, errSlot, 0U); }
                        }
                    }
                }
                break;
            }
            case VM_OP_ABS:
            case VM_OP_NEG: {
                if (enabled) {
                    uint8_t dstType = (uint8_t)(dst >> VM_SLOT_TYPE_SHIFT);
                    uint8_t srcType = (uint8_t)(srcA >> VM_SLOT_TYPE_SHIFT);
                    if (dstType == VM_TYPE_LONG || srcType == VM_TYPE_LONG) {
                        int64_t v   = read_long(p_vm, srcA);
                        int64_t neg = (int64_t)(0ULL - (uint64_t)v);   /* -INT64_MIN wraps */
                        int64_t r   = (opcode == VM_OP_ABS) ? ((v < 0) ? neg : v) : neg;
                        write_long(p_vm, dst, r);
                    } else if (dstType == VM_TYPE_INT && srcType != VM_TYPE_FLOAT) {
                        int32_t v   = read_int(p_vm, srcA);
                        int32_t neg = (int32_t)(0U - (uint32_t)v);
                        int32_t r   = (opcode == VM_OP_ABS) ? ((v < 0) ? neg : v) : neg;
                        write_int(p_vm, dst, r);
                    } else {
                        float a = read_float(p_vm, srcA);
                        float r = (opcode == VM_OP_ABS) ? fabsf(a) : -a;
                        write_float(p_vm, dst, r);
                    }
                }
                break;
            }
            case VM_OP_SQRT:
            case VM_OP_SIN:
            case VM_OP_COS:
            case VM_OP_TAN:
            case VM_OP_ASIN:
            case VM_OP_ACOS:
            case VM_OP_LN:
            case VM_OP_LOG10:
            case VM_OP_EXP: {
                if (enabled) {
                    float a = read_float(p_vm, srcA);
                    float r = a;
                    if (opcode == VM_OP_SQRT)       { r = (a >= 0.0f) ? sqrtf(a) : 0.0f; }
                    else if (opcode == VM_OP_SIN)   { r = sinf(a); }
                    else if (opcode == VM_OP_COS)   { r = cosf(a); }
                    else if (opcode == VM_OP_TAN)   { r = tanf(a); }
                    else if (opcode == VM_OP_ASIN)  { float c = (a < -1.0f) ? -1.0f : (a > 1.0f ? 1.0f : a); r = asinf(c); }
                    else if (opcode == VM_OP_ACOS)  { float c = (a < -1.0f) ? -1.0f : (a > 1.0f ? 1.0f : a); r = acosf(c); }
                    else if (opcode == VM_OP_LN)    { r = (a > 0.0f) ? logf(a) : 0.0f; }
                    else if (opcode == VM_OP_LOG10) { r = (a > 0.0f) ? log10f(a) : 0.0f; }
                    else                            { r = expf(a); }
                    write_float(p_vm, dst, r);
                }
                break;
            }
            case VM_OP_POW: {
                if (enabled) {
                    uint16_t srcB = read_u16_le(&p_vm->imageBuf[pc + 8U]);
                    float a = read_float(p_vm, srcA);
                    float b = read_float(p_vm, srcB);
                    float r = powf(a, b);
                    if (isnan(r) || isinf(r)) { r = 0.0f; }
                    if ((uint8_t)(dst >> VM_SLOT_TYPE_SHIFT) == VM_TYPE_FLOAT) {
                        write_float(p_vm, dst, r);
                    } else {
                        write_int(p_vm, dst, vm_f2i(r));
                    }
                }
                break;
            }
            case VM_OP_ATAN2: {
                if (enabled) {
                    uint16_t srcB = read_u16_le(&p_vm->imageBuf[pc + 8U]);
                    float y = read_float(p_vm, srcA);
                    float x = read_float(p_vm, srcB);
                    write_float(p_vm, dst, atan2f(y, x));
                }
                break;
            }
            case VM_OP_BITWISE: {
                if (enabled) {
                    uint16_t srcB = read_u16_le(&p_vm->imageBuf[pc + 8U]);
                    uint32_t a = (uint32_t)read_int(p_vm, srcA);
                    uint32_t b = (uint32_t)read_int(p_vm, srcB);
                    uint32_t sh = b & 31U;
                    uint32_t r = 0U;
                    switch (flags) {
                        case 0: r = a & b; break;
                        case 1: r = a | b; break;
                        case 2: r = a ^ b; break;
                        case 3: r = ~a; break;
                        case 4: r = a << sh; break;
                        case 5: r = a >> sh; break;
                        case 6: r = (sh == 0U) ? a : ((a << sh) | (a >> (32U - sh))); break;
                        case 7: r = (sh == 0U) ? a : ((a >> sh) | (a << (32U - sh))); break;
                        case 8: r = a | (1U << sh); break;
                        case 9: r = a & ~(1U << sh); break;
                        case 10: r = (a >> sh) & 1U; break;
                        default: r = a; break;
                    }
                    if ((uint8_t)(dst >> VM_SLOT_TYPE_SHIFT) == VM_TYPE_BOOL) {
                        write_bool(p_vm, dst, (r != 0U) ? 1U : 0U);
                    } else {
                        write_int(p_vm, dst, (int32_t)r);
                    }
                }
                break;
            }
            case VM_OP_WORDSWAP: {
                if (enabled) {
                    uint16_t srcB   = read_u16_le(&p_vm->imageBuf[pc + 8U]);
                    uint16_t hiSlot = read_u16_le(&p_vm->imageBuf[pc + 10U]);
                    uint32_t w0 = (uint32_t)read_int(p_vm, srcA);
                    uint32_t w1 = (uint32_t)read_int(p_vm, srcB);
                    if (flags == 0U) {
                        uint32_t packed = ((w1 & 0xFFFFU) << 16U) | (w0 & 0xFFFFU);
                        write_int(p_vm, dst, (int32_t)packed);
                    } else if (flags == 1U) {
                        write_int(p_vm, dst, (int32_t)(w0 & 0xFFFFU));
                        if (hiSlot != VM_SLOT_ALWAYS_ENABLED) {
                            write_int(p_vm, hiSlot, (int32_t)((w0 >> 16U) & 0xFFFFU));
                        }
                    } else {
                        uint32_t swapped = ((w0 & 0x00FFU) << 8U) | ((w0 & 0xFF00U) >> 8U);
                        write_int(p_vm, dst, (int32_t)swapped);
                    }
                }
                break;
            }
            case VM_OP_CLAMP: {
                uint16_t minSlot = read_u16_le(&p_vm->imageBuf[pc + 8U]);
                uint16_t maxSlot = read_u16_le(&p_vm->imageBuf[pc + 10U]);
                if (enabled) {
                    uint8_t dstType = (uint8_t)(dst >> VM_SLOT_TYPE_SHIFT);
                    uint8_t srcType = (uint8_t)(srcA >> VM_SLOT_TYPE_SHIFT);
                    if (dstType == VM_TYPE_LONG || srcType == VM_TYPE_LONG) {
                        int64_t v  = read_long(p_vm, srcA);
                        int64_t a  = read_long(p_vm, minSlot);
                        int64_t b  = read_long(p_vm, maxSlot);
                        int64_t lo = (a < b) ? a : b;
                        int64_t hi = (a > b) ? a : b;
                        if (v < lo)      { v = lo; }
                        else if (v > hi) { v = hi; }
                        write_long(p_vm, dst, v);
                    } else if (dstType == VM_TYPE_INT && srcType != VM_TYPE_FLOAT) {
                        int32_t v  = read_int(p_vm, srcA);
                        int32_t a  = read_int(p_vm, minSlot);
                        int32_t b  = read_int(p_vm, maxSlot);
                        int32_t lo = (a < b) ? a : b;
                        int32_t hi = (a > b) ? a : b;
                        if (v < lo)      { v = lo; }
                        else if (v > hi) { v = hi; }
                        write_int(p_vm, dst, v);
                    } else {
                        float v  = read_float(p_vm, srcA);
                        float a  = read_float(p_vm, minSlot);
                        float b  = read_float(p_vm, maxSlot);
                        float lo = (a < b) ? a : b;
                        float hi = (a > b) ? a : b;
                        if (v < lo)      { v = lo; }
                        else if (v > hi) { v = hi; }
                        write_float(p_vm, dst, v);
                    }
                }
                break;
            }
            case VM_OP_SCALE: {
                uint16_t iLoSlot = read_u16_le(&p_vm->imageBuf[pc + 8U]);
                uint16_t iHiSlot = read_u16_le(&p_vm->imageBuf[pc + 10U]);
                uint16_t oLoSlot = read_u16_le(&p_vm->imageBuf[pc + 12U]);
                uint16_t oHiSlot = read_u16_le(&p_vm->imageBuf[pc + 14U]);
                if (enabled) {
                    float inVal = read_float(p_vm, srcA);
                    float iLo   = read_float(p_vm, iLoSlot);
                    float iHi   = read_float(p_vm, iHiSlot);
                    float oLo   = read_float(p_vm, oLoSlot);
                    float oHi   = read_float(p_vm, oHiSlot);
                    float span  = iHi - iLo;
                    float res   = (fabsf(span) < 1e-12f) ? oLo : (oLo + ((inVal - iLo) / span) * (oHi - oLo));
                    write_float(p_vm, dst, res);
                }
                break;
            }
            case VM_OP_RANDOM: {
                uint16_t minSlot  = read_u16_le(&p_vm->imageBuf[pc + 8U]);
                uint16_t maxSlot  = read_u16_le(&p_vm->imageBuf[pc + 10U]);
                uint16_t stateIdx = read_u16_le(&p_vm->imageBuf[pc + 12U]);
                if (enabled && stateIdx < VM_MAX_STATE_SLOTS) {
                    VmStateSlot_t *p_st = &p_vm->stateRam[stateIdx];
                    uint8_t trig     = read_bool(p_vm, srcA);
                    uint8_t prevTrig = p_st->prevBool;
                    p_st->prevBool   = trig;
                    if ((trig != 0U && prevTrig == 0U) || (p_st->prevAuxBool == 0U)) {
                        float lo     = read_float(p_vm, minSlot);
                        float hi     = read_float(p_vm, maxSlot);
                        float minVal = (lo < hi) ? lo : hi;
                        float maxVal = (lo > hi) ? lo : hi;
                        uint32_t rnd;
                        if (p_vm->hal.rng_next != NULL) {
                            rnd = p_vm->hal.rng_next();
                        } else {
                            uint32_t x = p_vm->rngState;
                            if (x == 0U) { x = 0x12345678U; }
                            x ^= x << 13;
                            x ^= x >> 17;
                            x ^= x << 5;
                            p_vm->rngState = x;
                            rnd = x;
                        }
                        uint8_t dstType = (uint8_t)(dst >> VM_SLOT_TYPE_SHIFT);
                        if (dstType == VM_TYPE_FLOAT) {
                            float unit = (float)rnd / 4294967295.0f;
                            p_st->accFloat = minVal + unit * (maxVal - minVal);
                        } else {
                            int64_t  minI = vm_f2l(floorf(minVal));
                            int64_t  maxI = vm_f2l(floorf(maxVal));
                            uint64_t span = (uint64_t)maxI - (uint64_t)minI;
                            /* span >= 2^32 - 1: every rnd is in range (and span + 1 would be % 0) */
                            uint64_t off  = (span >= 0xFFFFFFFFULL) ? (uint64_t)rnd : (uint64_t)(rnd % (uint32_t)(span + 1U));
                            int64_t  rVal = (maxI <= minI) ? minI : (int64_t)((uint64_t)minI + off);
                            p_st->accFloat = (float)rVal;
                        }
                        p_st->prevAuxBool = 1U;
                    }
                    write_float(p_vm, dst, p_st->accFloat);
                }
                break;
            }
            case VM_OP_PID: {
                if (enabled) {
                    uint16_t spSlot   = read_u16_le(&p_vm->imageBuf[pc + 8U]);
                    uint16_t kpSlot   = read_u16_le(&p_vm->imageBuf[pc + 10U]);
                    uint16_t kiSlot   = read_u16_le(&p_vm->imageBuf[pc + 12U]);
                    uint16_t kdSlot   = read_u16_le(&p_vm->imageBuf[pc + 14U]);
                    uint16_t rstSlot  = read_u16_le(&p_vm->imageBuf[pc + 16U]);
                    uint16_t stateIdx = read_u16_le(&p_vm->imageBuf[pc + 18U]);
                    step_pid(p_vm, dst, srcA, spSlot, kpSlot, kiSlot, kdSlot, rstSlot, stateIdx, dt_us);
                }
                break;
            }
            case VM_OP_PID_EX: {
                uint16_t spSlot     = read_u16_le(&p_vm->imageBuf[pc + 8U]);
                uint16_t kpSlot     = read_u16_le(&p_vm->imageBuf[pc + 10U]);
                uint16_t kiSlot     = read_u16_le(&p_vm->imageBuf[pc + 12U]);
                uint16_t kdSlot     = read_u16_le(&p_vm->imageBuf[pc + 14U]);
                uint16_t manSlot    = read_u16_le(&p_vm->imageBuf[pc + 16U]);
                uint16_t manOutSlot = read_u16_le(&p_vm->imageBuf[pc + 18U]);
                uint16_t outMinSlot = read_u16_le(&p_vm->imageBuf[pc + 20U]);
                uint16_t outMaxSlot = read_u16_le(&p_vm->imageBuf[pc + 22U]);
                uint16_t ffSlot     = read_u16_le(&p_vm->imageBuf[pc + 24U]);
                uint16_t rstSlot    = read_u16_le(&p_vm->imageBuf[pc + 26U]);
                uint16_t errSlot    = read_u16_le(&p_vm->imageBuf[pc + 28U]);
                uint16_t limSlot    = read_u16_le(&p_vm->imageBuf[pc + 30U]);
                uint16_t pidIdx     = read_u16_le(&p_vm->imageBuf[pc + 32U]);
                uint32_t tfBits     = read_u32_le(&p_vm->imageBuf[pc + 36U]);
                uint32_t dbBits     = read_u32_le(&p_vm->imageBuf[pc + 40U]);
                float tfSec = 0.05f, deadband = 0.0f;
                memcpy(&tfSec, &tfBits, sizeof(tfSec));
                memcpy(&deadband, &dbBits, sizeof(deadband));
                step_pid_ex(p_vm, flags, enabled ? 1U : 0U, dst, srcA, spSlot, kpSlot, kiSlot, kdSlot,
                            manSlot, manOutSlot, outMinSlot, outMaxSlot, ffSlot, rstSlot,
                            errSlot, limSlot, pidIdx, tfSec, deadband, dt_us);
                break;
            }
            case VM_OP_LOWPASS: {
                uint16_t alpSlot  = read_u16_le(&p_vm->imageBuf[pc + 8U]);
                uint16_t stateIdx = read_u16_le(&p_vm->imageBuf[pc + 10U]);
                if (enabled && stateIdx < VM_MAX_STATE_SLOTS) {
                    VmStateSlot_t *p_st = &p_vm->stateRam[stateIdx];
                    float inVal = read_float(p_vm, srcA);
                    float alpha = read_float(p_vm, alpSlot);
                    if (!isfinite(inVal) || !isfinite(alpha)) {
                        break;   /* hold the last output: there is no reset input to clear a NaN */
                    }
                    if (alpha < 0.0f) { alpha = 0.0f; } else if (alpha > 1.0f) { alpha = 1.0f; }
                    float y;
                    if (p_st->prevBool == 0U) {
                        y = inVal;
                        p_st->prevBool = 1U;
                    } else {
                        y = p_st->accFloat + alpha * (inVal - p_st->accFloat);
                    }
                    p_st->accFloat = y;
                    write_float(p_vm, dst, y);
                }
                break;
            }
            case VM_OP_MOVING_AVG: {
                uint16_t rstSlot = read_u16_le(&p_vm->imageBuf[pc + 8U]);
                uint16_t maIdx   = read_u16_le(&p_vm->imageBuf[pc + 10U]);
                if (enabled && maIdx < VM_MAX_MOVAVG_INSTANCES) {
                    uint8_t winSize = flags;
                    if (winSize < 1U) { winSize = 1U; }
                    if (winSize > VM_MOVAVG_MAX_WIN) { winSize = VM_MOVAVG_MAX_WIN; }
                    float inVal = read_float(p_vm, srcA);
                    if (read_bool(p_vm, rstSlot) != 0U) {
                        p_vm->movAvgSum[maIdx]   = 0.0f;
                        p_vm->movAvgHead[maIdx]  = 0U;
                        p_vm->movAvgCount[maIdx] = 0U;
                    }
                    if (!isfinite(inVal)) {
                        break;   /* hold the last output: a NaN in the sum would never leave it */
                    }
                    uint8_t head  = p_vm->movAvgHead[maIdx];
                    uint8_t count = p_vm->movAvgCount[maIdx];
                    if (count == winSize) {
                        p_vm->movAvgSum[maIdx] -= p_vm->movAvgBuf[maIdx][head];
                    } else {
                        count++;
                        p_vm->movAvgCount[maIdx] = count;
                    }
                    p_vm->movAvgBuf[maIdx][head] = inVal;
                    p_vm->movAvgSum[maIdx]      += inVal;
                    p_vm->movAvgHead[maIdx]      = (uint8_t)((head + 1U) % winSize);
                    write_float(p_vm, dst, (count > 0U) ? (p_vm->movAvgSum[maIdx] / (float)count) : inVal);
                }
                break;
            }
            case VM_OP_DEBOUNCE: {
                uint16_t tmsSlot  = read_u16_le(&p_vm->imageBuf[pc + 8U]);
                uint16_t stateIdx = read_u16_le(&p_vm->imageBuf[pc + 10U]);
                if (enabled && stateIdx < VM_MAX_STATE_SLOTS) {
                    VmStateSlot_t *p_st = &p_vm->stateRam[stateIdx];
                    uint8_t inVal = read_bool(p_vm, srcA);
                    int32_t tMs   = read_int(p_vm, tmsSlot);
                    if (tMs < 0) { tMs = 0; }
                    if (inVal != p_st->latchedBool) {
                        p_st->timer_ms += dt_ms;
                        if (p_st->timer_ms >= (uint32_t)tMs) {
                            p_st->latchedBool = inVal;
                            p_st->timer_ms    = 0U;
                        }
                    } else {
                        p_st->timer_ms = 0U;
                    }
                    write_bool(p_vm, dst, p_st->latchedBool);
                }
                break;
            }
            case VM_OP_RET_READ: {
                if (enabled && p_vm->hal.retentive_read != NULL) {
                    uint64_t raw = p_vm->hal.retentive_read(srcA);
                    uint8_t dstType = (uint8_t)(dst >> VM_SLOT_TYPE_SHIFT);
                    if (dstType == VM_TYPE_BOOL)       { write_bool(p_vm, dst, (raw != 0ULL) ? 1U : 0U); }
                    else if (dstType == VM_TYPE_INT)   { write_int(p_vm, dst, (int32_t)(uint32_t)raw); }
                    else if (dstType == VM_TYPE_LONG)  { write_long(p_vm, dst, (int64_t)raw); }
                    else {
                        uint32_t fBits = (uint32_t)raw;
                        float fv = 0.0f;
                        memcpy(&fv, &fBits, sizeof(fv));
                        write_float(p_vm, dst, fv);
                    }
                }
                break;
            }
            case VM_OP_RET_WRITE: {
                if (enabled && p_vm->hal.retentive_write != NULL) {
                    uint64_t raw = 0ULL;
                    uint8_t srcType = (uint8_t)(dst >> VM_SLOT_TYPE_SHIFT);
                    if (srcType == VM_TYPE_BOOL)       { raw = (uint64_t)read_bool(p_vm, dst); }
                    else if (srcType == VM_TYPE_INT)   { raw = (uint64_t)(uint32_t)read_int(p_vm, dst); }
                    else if (srcType == VM_TYPE_LONG)  { raw = (uint64_t)read_long(p_vm, dst); }
                    else {
                        float fv = read_float(p_vm, dst);
                        uint32_t fBits = 0U;
                        memcpy(&fBits, &fv, sizeof(fBits));
                        raw = (uint64_t)fBits;
                    }
                    p_vm->hal.retentive_write(srcA, raw);
                }
                break;
            }
            case VM_OP_ARRAY_READ: {
                uint16_t oobSlot = read_u16_le(&p_vm->imageBuf[pc + 8U]);
                if (enabled) {
                    uint8_t arrIdx = flags;
                    int32_t elemIdx = read_int(p_vm, srcA);
                    bool oob = (arrIdx >= VM_MAX_ARRAYS) || (elemIdx < 0) || ((uint32_t)elemIdx >= VM_ARRAY_LEN);
                    if (oob) {
                        write_float(p_vm, dst, 0.0f);
                    } else {
                        write_float(p_vm, dst, p_vm->arrayRam[arrIdx][elemIdx]);
                    }
                    if (oobSlot != VM_SLOT_ALWAYS_ENABLED) {
                        write_bool(p_vm, oobSlot, oob ? 1U : 0U);
                    }
                }
                break;
            }
            case VM_OP_ARRAY_WRITE: {
                uint16_t valSlot = read_u16_le(&p_vm->imageBuf[pc + 8U]);
                if (enabled) {
                    uint8_t arrIdx = flags;
                    int32_t elemIdx = read_int(p_vm, srcA);
                    bool oob = (arrIdx >= VM_MAX_ARRAYS) || (elemIdx < 0) || ((uint32_t)elemIdx >= VM_ARRAY_LEN);
                    if (!oob) {
                        p_vm->arrayRam[arrIdx][elemIdx] = read_float(p_vm, valSlot);
                    }
                    if (dst != VM_SLOT_ALWAYS_ENABLED) {
                        write_bool(p_vm, dst, oob ? 1U : 0U);
                    }
                }
                break;
            }
            case VM_OP_INT_CAPTURE: {
                uint16_t flgSlot    = read_u16_le(&p_vm->imageBuf[pc + 8U]);
                uint16_t diChan     = read_u16_le(&p_vm->imageBuf[pc + 10U]);
                uint16_t stateIdx   = read_u16_le(&p_vm->imageBuf[pc + 12U]);
                uint16_t minPulseUs = read_u16_le(&p_vm->imageBuf[pc + 14U]);
                if (enabled && stateIdx < VM_MAX_STATE_SLOTS) {
                    VmStateSlot_t *p_st = &p_vm->stateRam[stateIdx];
                    uint8_t capMode   = (uint8_t)(flags & 0x03U);       // 0=PULSE_WIDTH_US, 1=EDGE_COUNT, 2=GPIO_STATE, 3=PERIOD_US
                    uint8_t edgeMode  = (uint8_t)((flags >> 2U) & 0x03U); // 0=RISING, 1=FALLING, 2=BOTH
                    uint8_t overwrite = (uint8_t)((flags >> 4U) & 0x01U); // 1=OVERWRITE_LATEST

                    bool triggered = false;
                    float captured = 0.0f;
                    uint32_t hwEdgeCount = 0U, hwLastValUs = 0U;
                    uint8_t hwGpio = 0U, hwOvf = 0U;

                    if (diChan != 0xFFFFU && p_vm->hal.int_capture_poll != NULL &&
                        p_vm->hal.int_capture_poll(diChan, capMode, edgeMode, minPulseUs,
                                                   &hwEdgeCount, &hwLastValUs, &hwGpio, &hwOvf)) {
                        if (hwEdgeCount > 0U) {
                            triggered = true;
                            if (capMode == 1U) {
                                st_set_count(p_st, st_get_count(p_st) + hwEdgeCount);
                                p_st->latchedBool = 1U;
                            } else {
                                captured = (capMode == 2U) ? (float)hwGpio : (float)hwLastValUs;
                                if (p_st->latchedBool == 0U || overwrite != 0U) {
                                    p_st->accFloat = captured;
                                    p_st->latchedBool = 1U;
                                }
                            }
                        }
                    } else if (diChan != 0xFFFFU && p_vm->hal.di_read != NULL) {
                        uint8_t cur  = p_vm->hal.di_read(diChan);
                        uint8_t prev = p_st->prevBool;
                        p_st->prevBool = cur;
                        bool rising  = (cur != 0U && prev == 0U);
                        bool falling = (cur == 0U && prev != 0U);
                        if ((edgeMode == 0U && rising) || (edgeMode == 1U && falling) || (edgeMode == 2U && (rising || falling))) {
                            triggered = true;
                            if (capMode == 2U) { captured = (float)cur; }
                        }
                        if (triggered) {
                            if (capMode == 1U) {
                                st_set_count(p_st, st_get_count(p_st) + 1U);
                                p_st->latchedBool = 1U;
                            } else if (p_st->latchedBool == 0U || overwrite != 0U) {
                                p_st->accFloat = captured;
                                p_st->latchedBool = 1U;
                            }
                        }
                    }
                    if (capMode == 1U) {
                        write_long(p_vm, dst, (int64_t)st_get_count(p_st));
                    } else {
                        write_float(p_vm, dst, p_st->accFloat);
                    }
                    if (flgSlot != VM_SLOT_ALWAYS_ENABLED) {
                        write_bool(p_vm, flgSlot, p_st->latchedBool);
                    }
                    if (read_bool(p_vm, srcA) != 0U && p_st->latchedBool != 0U) {
                        p_st->latchedBool = 0U;
                        if (capMode == 1U) { p_st->accFloat = 0.0f; }
                    }
                }
                break;
            }
            case VM_OP_CMP_EQ:
            case VM_OP_CMP_NE:
            case VM_OP_CMP_GT:
            case VM_OP_CMP_GE:
            case VM_OP_CMP_LT:
            case VM_OP_CMP_LE: {
                uint16_t srcB = read_u16_le(&p_vm->imageBuf[pc + 8U]);
                if (enabled) {
                    uint8_t tA = (uint8_t)(srcA >> VM_SLOT_TYPE_SHIFT);
                    uint8_t tB = (uint8_t)(srcB >> VM_SLOT_TYPE_SHIFT);
                    bool res = false;
                    if (tA != VM_TYPE_FLOAT && tB != VM_TYPE_FLOAT) {
                        int64_t a = read_long(p_vm, srcA);
                        int64_t b = read_long(p_vm, srcB);
                        if (opcode == VM_OP_CMP_EQ)      { res = (a == b); }
                        else if (opcode == VM_OP_CMP_NE) { res = (a != b); }
                        else if (opcode == VM_OP_CMP_GT) { res = (a > b); }
                        else if (opcode == VM_OP_CMP_GE) { res = (a >= b); }
                        else if (opcode == VM_OP_CMP_LT) { res = (a < b); }
                        else                             { res = (a <= b); }
                    } else {
                        VmNum_t a = read_num(p_vm, srcA);
                        VmNum_t b = read_num(p_vm, srcB);
                        int8_t  o = vm_num_ord(&a, &b);
                        if (opcode == VM_OP_CMP_EQ)      { res = (o == VM_ORD_EQ); }
                        else if (opcode == VM_OP_CMP_NE) { res = (o != VM_ORD_EQ); }
                        else if (opcode == VM_OP_CMP_GT) { res = (o == VM_ORD_GT); }
                        else if (opcode == VM_OP_CMP_GE) { res = (o == VM_ORD_GT || o == VM_ORD_EQ); }
                        else if (opcode == VM_OP_CMP_LT) { res = (o == VM_ORD_LT); }
                        else                             { res = (o == VM_ORD_LT || o == VM_ORD_EQ); }
                    }
                    write_bool(p_vm, dst, res ? 1U : 0U);
                }
                break;
            }
            case VM_OP_IN_RANGE: {
                uint16_t minSlot = read_u16_le(&p_vm->imageBuf[pc + 8U]);
                uint16_t maxSlot = read_u16_le(&p_vm->imageBuf[pc + 10U]);
                if (enabled) {
                    uint8_t tV = (uint8_t)(srcA >> VM_SLOT_TYPE_SHIFT);
                    uint8_t tA = (uint8_t)(minSlot >> VM_SLOT_TYPE_SHIFT);
                    uint8_t tB = (uint8_t)(maxSlot >> VM_SLOT_TYPE_SHIFT);
                    if (tV != VM_TYPE_FLOAT && tA != VM_TYPE_FLOAT && tB != VM_TYPE_FLOAT) {
                        int64_t v  = read_long(p_vm, srcA);
                        int64_t a  = read_long(p_vm, minSlot);
                        int64_t b  = read_long(p_vm, maxSlot);
                        int64_t lo = (a < b) ? a : b;
                        int64_t hi = (a > b) ? a : b;
                        write_bool(p_vm, dst, (v >= lo && v <= hi) ? 1U : 0U);
                    } else {
                        VmNum_t v  = read_num(p_vm, srcA);
                        VmNum_t a  = read_num(p_vm, minSlot);
                        VmNum_t b  = read_num(p_vm, maxSlot);
                        int8_t  ab = vm_num_ord(&a, &b);
                        const VmNum_t *p_lo = (ab == VM_ORD_LT) ? &a : &b;   /* (a < b) ? a : b */
                        const VmNum_t *p_hi = (ab == VM_ORD_GT) ? &a : &b;   /* (a > b) ? a : b */
                        int8_t oLo = vm_num_ord(&v, p_lo);
                        int8_t oHi = vm_num_ord(&v, p_hi);
                        bool inRange = (oLo == VM_ORD_GT || oLo == VM_ORD_EQ) && (oHi == VM_ORD_LT || oHi == VM_ORD_EQ);
                        write_bool(p_vm, dst, inRange ? 1U : 0U);
                    }
                }
                break;
            }
            case VM_OP_HYSTERESIS: {
                uint16_t loSlot   = read_u16_le(&p_vm->imageBuf[pc + 8U]);
                uint16_t hiSlot   = read_u16_le(&p_vm->imageBuf[pc + 10U]);
                uint16_t stateIdx = read_u16_le(&p_vm->imageBuf[pc + 12U]);
                if (enabled && stateIdx < VM_MAX_STATE_SLOTS) {
                    VmStateSlot_t *p_st = &p_vm->stateRam[stateIdx];
                    float v  = read_float(p_vm, srcA);
                    float lo = read_float(p_vm, loSlot);
                    float hi = read_float(p_vm, hiSlot);
                    if (v >= hi)      { p_st->latchedBool = 1U; }
                    else if (v <= lo) { p_st->latchedBool = 0U; }
                    write_bool(p_vm, dst, p_st->latchedBool);
                }
                break;
            }
            case VM_OP_SEL: {
                uint16_t x0Slot = read_u16_le(&p_vm->imageBuf[pc + 8U]);
                uint16_t x1Slot = read_u16_le(&p_vm->imageBuf[pc + 10U]);
                if (enabled) {
                    uint16_t chosen = (read_bool(p_vm, srcA) != 0U) ? x1Slot : x0Slot;
                    uint8_t dstType = (uint8_t)(dst >> VM_SLOT_TYPE_SHIFT);
                    if (dstType == VM_TYPE_BOOL)       { write_bool(p_vm, dst, read_bool(p_vm, chosen)); }
                    else if (dstType == VM_TYPE_INT)   { write_int(p_vm, dst, read_int(p_vm, chosen)); }
                    else if (dstType == VM_TYPE_LONG)  { write_long(p_vm, dst, read_long(p_vm, chosen)); }
                    else                               { write_float(p_vm, dst, read_float(p_vm, chosen)); }
                }
                break;
            }
            case VM_OP_TON: {
                uint16_t ptSlot   = read_u16_le(&p_vm->imageBuf[pc + 8U]);
                uint16_t etSlot   = read_u16_le(&p_vm->imageBuf[pc + 10U]);
                uint16_t stateIdx = read_u16_le(&p_vm->imageBuf[pc + 12U]);
                if (stateIdx < VM_MAX_STATE_SLOTS) {
                    VmStateSlot_t *p_st = &p_vm->stateRam[stateIdx];
                    int32_t pt_ms = read_int(p_vm, ptSlot);
                    if (pt_ms < 0) { pt_ms = 0; }
                    uint8_t inVal = (enabled && read_bool(p_vm, srcA) != 0U) ? 1U : 0U;
                    uint8_t qOut  = 0U;

                    if (flags == 1U) {
                        // TOF (Off-Delay) - latchedBool tracks whether IN has ever been 1
                        if (!enabled) {
                            p_st->timer_ms    = (uint32_t)pt_ms;
                            p_st->latchedBool = 0U;
                            qOut              = 0U;
                        } else if (inVal != 0U) {
                            p_st->latchedBool = 1U;
                            p_st->timer_ms    = 0U;
                            qOut              = 1U;
                        } else if (p_st->latchedBool != 0U) {
                            if (p_st->timer_ms < (uint32_t)pt_ms) {
                                p_st->timer_ms += dt_ms;
                                if (p_st->timer_ms > (uint32_t)pt_ms) {
                                    p_st->timer_ms = (uint32_t)pt_ms;
                                }
                            }
                            if (p_st->timer_ms >= (uint32_t)pt_ms) {
                                p_st->latchedBool = 0U;
                                qOut              = 0U;
                            } else {
                                qOut              = 1U;
                            }
                        } else {
                            p_st->timer_ms = 0U;
                            qOut           = 0U;
                        }
                    } else if (flags == 2U) {
                        // TP (Pulse)
                        uint8_t prevIn = p_st->prevBool;
                        p_st->prevBool = inVal;
                        if (enabled) {
                            if (p_st->latchedBool == 0U && inVal != 0U && prevIn == 0U) {
                                p_st->latchedBool = 1U;
                                p_st->timer_ms    = 0U;
                            }
                            if (p_st->latchedBool != 0U) {
                                p_st->timer_ms += dt_ms;
                                if (p_st->timer_ms >= (uint32_t)pt_ms) {
                                    p_st->latchedBool = 0U;
                                    p_st->timer_ms    = (uint32_t)pt_ms;
                                }
                            }
                            qOut = p_st->latchedBool;
                        } else {
                            p_st->latchedBool = 0U;
                            p_st->timer_ms    = 0U;
                            qOut = 0U;
                        }
                    } else {
                        // TON (On-Delay)
                        if (inVal != 0U) {
                            p_st->timer_ms += dt_ms;
                            if (p_st->timer_ms >= (uint32_t)pt_ms) {
                                p_st->timer_ms = (uint32_t)pt_ms;
                                qOut = 1U;
                            }
                        } else {
                            p_st->timer_ms = 0U;
                        }
                    }
                    write_bool(p_vm, dst, qOut);
                    if (etSlot != VM_SLOT_ALWAYS_ENABLED) {
                        write_int(p_vm, etSlot, (int32_t)p_st->timer_ms);
                    }
                }
                break;
            }
            case VM_OP_PULSE_GEN: {
                uint16_t tLoSlot  = read_u16_le(&p_vm->imageBuf[pc + 8U]);
                uint16_t stateIdx = read_u16_le(&p_vm->imageBuf[pc + 10U]);
                if (stateIdx < VM_MAX_STATE_SLOTS) {
                    VmStateSlot_t *p_st = &p_vm->stateRam[stateIdx];
                    if (enabled) {
                        int32_t tHi = read_int(p_vm, srcA);
                        int32_t tLo = read_int(p_vm, tLoSlot);
                        if (tHi < 1) { tHi = 1; }
                        if (tLo < 1) { tLo = 1; }
                        uint64_t cycle = (uint64_t)(uint32_t)tHi + (uint64_t)(uint32_t)tLo;
                        uint32_t pos = (uint32_t)(((uint64_t)p_st->timer_ms + (uint64_t)dt_ms) % cycle);
                        p_st->timer_ms = pos;
                        write_bool(p_vm, dst, (pos < (uint32_t)tHi) ? 1U : 0U);
                    } else {
                        p_st->timer_ms = 0U;
                        write_bool(p_vm, dst, 0U);
                    }
                }
                break;
            }
            case VM_OP_PULSE_LEN: {
                uint16_t lenSlot  = read_u16_le(&p_vm->imageBuf[pc + 8U]);
                uint16_t stateIdx = read_u16_le(&p_vm->imageBuf[pc + 10U]);
                if (stateIdx < VM_MAX_STATE_SLOTS) {
                    VmStateSlot_t *p_st = &p_vm->stateRam[stateIdx];
                    uint8_t inVal  = (enabled && read_bool(p_vm, srcA) != 0U) ? 1U : 0U;
                    uint8_t prevIn = p_st->prevBool;
                    p_st->prevBool = inVal;
                    if (enabled) {
                        int32_t lenMs = read_int(p_vm, lenSlot);
                        if (lenMs < 0) { lenMs = 0; }
                        if (p_st->latchedBool == 0U && inVal != 0U && prevIn == 0U) {
                            p_st->latchedBool = 1U;
                            p_st->timer_ms    = 0U;
                        }
                        if (p_st->latchedBool != 0U) {
                            p_st->timer_ms += dt_ms;
                            if (p_st->timer_ms >= (uint32_t)lenMs) {
                                p_st->latchedBool = 0U;
                                p_st->timer_ms    = (uint32_t)lenMs;
                            }
                        }
                        write_bool(p_vm, dst, p_st->latchedBool);
                    } else {
                        p_st->latchedBool = 0U;
                        p_st->timer_ms    = 0U;
                        write_bool(p_vm, dst, 0U);
                    }
                }
                break;
            }
            case VM_OP_ONE_SHOT: {
                uint16_t stateIdx = read_u16_le(&p_vm->imageBuf[pc + 8U]);
                if (stateIdx < VM_MAX_STATE_SLOTS) {
                    uint8_t cur  = enabled ? read_bool(p_vm, srcA) : 0U;
                    uint8_t prev = p_vm->stateRam[stateIdx].prevBool;
                    p_vm->stateRam[stateIdx].prevBool = cur;
                    write_bool(p_vm, dst, (cur != 0U && prev == 0U) ? 1U : 0U);
                }
                break;
            }
            case VM_OP_F_TRIG: {
                uint16_t stateIdx = read_u16_le(&p_vm->imageBuf[pc + 8U]);
                if (stateIdx < VM_MAX_STATE_SLOTS) {
                    uint8_t cur  = enabled ? read_bool(p_vm, srcA) : 0U;
                    uint8_t prev = p_vm->stateRam[stateIdx].prevBool;
                    p_vm->stateRam[stateIdx].prevBool = cur;
                    write_bool(p_vm, dst, (cur == 0U && prev != 0U) ? 1U : 0U);
                }
                break;
            }
            case VM_OP_TOGGLE: {
                uint16_t sSlot    = read_u16_le(&p_vm->imageBuf[pc + 8U]);
                uint16_t rSlot    = read_u16_le(&p_vm->imageBuf[pc + 10U]);
                uint16_t nqSlot   = read_u16_le(&p_vm->imageBuf[pc + 12U]);
                uint16_t stateIdx = read_u16_le(&p_vm->imageBuf[pc + 14U]);
                if (stateIdx < VM_MAX_STATE_SLOTS) {
                    VmStateSlot_t *p_st = &p_vm->stateRam[stateIdx];
                    uint8_t clkVal = (enabled && read_bool(p_vm, srcA) != 0U) ? 1U : 0U;
                    uint8_t sVal   = (enabled && sSlot != VM_SLOT_ALWAYS_ENABLED && read_bool(p_vm, sSlot) != 0U) ? 1U : 0U;
                    uint8_t rVal   = (enabled && rSlot != VM_SLOT_ALWAYS_ENABLED && read_bool(p_vm, rSlot) != 0U) ? 1U : 0U;
                    if (enabled) {
                        if (rVal != 0U) {
                            p_st->latchedBool = 0U;
                        } else if (sVal != 0U) {
                            p_st->latchedBool = 1U;
                        } else if (clkVal != 0U && p_st->prevBool == 0U) {
                            p_st->latchedBool ^= 1U;
                        }
                    }
                    p_st->prevBool = clkVal;
                    write_bool(p_vm, dst, p_st->latchedBool);
                    if (nqSlot != VM_SLOT_ALWAYS_ENABLED) {
                        write_bool(p_vm, nqSlot, p_st->latchedBool ? 0U : 1U);
                    }
                }
                break;
            }
            case VM_OP_TONR: {
                uint16_t ptSlot   = read_u16_le(&p_vm->imageBuf[pc + 8U]);
                uint16_t rSlot    = read_u16_le(&p_vm->imageBuf[pc + 10U]);
                uint16_t etSlot   = read_u16_le(&p_vm->imageBuf[pc + 12U]);
                uint16_t stateIdx = read_u16_le(&p_vm->imageBuf[pc + 14U]);
                if (stateIdx < VM_MAX_STATE_SLOTS) {
                    VmStateSlot_t *p_st = &p_vm->stateRam[stateIdx];
                    int32_t ptMs = read_int(p_vm, ptSlot);
                    if (ptMs < 0) { ptMs = 0; }
                    uint8_t inVal = (enabled && read_bool(p_vm, srcA) != 0U) ? 1U : 0U;
                    uint8_t rVal  = (rSlot != VM_SLOT_ALWAYS_ENABLED && read_bool(p_vm, rSlot) != 0U) ? 1U : 0U;
                    if (rVal != 0U) {
                        p_st->timer_ms = 0U;
                    } else if (inVal != 0U) {
                        if (p_st->timer_ms < (uint32_t)ptMs) {
                            p_st->timer_ms += dt_ms;
                            if (p_st->timer_ms > (uint32_t)ptMs) { p_st->timer_ms = (uint32_t)ptMs; }
                        }
                    }
                    uint8_t qOut = (p_st->timer_ms >= (uint32_t)ptMs && ptMs > 0) ? 1U : 0U;
                    write_bool(p_vm, dst, qOut);
                    if (etSlot != VM_SLOT_ALWAYS_ENABLED) {
                        write_int(p_vm, etSlot, (int32_t)p_st->timer_ms);
                    }
                }
                break;
            }
            case VM_OP_CTU: {
                uint16_t rSlot    = read_u16_le(&p_vm->imageBuf[pc + 8U]);
                uint16_t pvSlot   = read_u16_le(&p_vm->imageBuf[pc + 10U]);
                uint16_t cvSlot   = read_u16_le(&p_vm->imageBuf[pc + 12U]);
                uint16_t stateIdx = read_u16_le(&p_vm->imageBuf[pc + 14U]);
                uint16_t ldSlot   = read_u16_le(&p_vm->imageBuf[pc + 16U]);
                uint16_t lvSlot   = read_u16_le(&p_vm->imageBuf[pc + 18U]);
                if (stateIdx < VM_MAX_STATE_SLOTS) {
                    VmStateSlot_t *p_st = &p_vm->stateRam[stateIdx];
                    int32_t cv = (int32_t)p_st->timer_ms;
                    int32_t pv = read_int(p_vm, pvSlot);
                    uint8_t cuVal = (enabled && read_bool(p_vm, srcA) != 0U) ? 1U : 0U;
                    uint8_t rVal  = (rSlot != VM_SLOT_ALWAYS_ENABLED && read_bool(p_vm, rSlot) != 0U) ? 1U : 0U;
                    uint8_t ldVal = (ldSlot != VM_SLOT_ALWAYS_ENABLED && read_bool(p_vm, ldSlot) != 0U) ? 1U : 0U;
                    if (rVal != 0U) {
                        cv = 0;
                    } else if (ldVal != 0U) {
                        cv = read_int(p_vm, lvSlot);
                    } else if (enabled && cuVal != 0U && p_st->prevBool == 0U) {
                        cv = (int32_t)((uint32_t)cv + 1U);   /* wraps at INT32_MAX without UB */
                    }
                    p_st->prevBool = cuVal;
                    p_st->timer_ms = (uint32_t)cv;
                    write_bool(p_vm, dst, (cv >= pv) ? 1U : 0U);
                    if (cvSlot != VM_SLOT_ALWAYS_ENABLED) {
                        write_int(p_vm, cvSlot, cv);
                    }
                }
                break;
            }
            case VM_OP_CTD: {
                uint16_t ldSlot   = read_u16_le(&p_vm->imageBuf[pc + 8U]);
                uint16_t pvSlot   = read_u16_le(&p_vm->imageBuf[pc + 10U]);
                uint16_t cvSlot   = read_u16_le(&p_vm->imageBuf[pc + 12U]);
                uint16_t stateIdx = read_u16_le(&p_vm->imageBuf[pc + 14U]);
                if (stateIdx < VM_MAX_STATE_SLOTS) {
                    VmStateSlot_t *p_st = &p_vm->stateRam[stateIdx];
                    int32_t cv = (int32_t)p_st->timer_ms;
                    int32_t pv = read_int(p_vm, pvSlot);
                    uint8_t cdVal = (enabled && read_bool(p_vm, srcA) != 0U) ? 1U : 0U;
                    uint8_t ldVal = (ldSlot != VM_SLOT_ALWAYS_ENABLED && read_bool(p_vm, ldSlot) != 0U) ? 1U : 0U;
                    if (ldVal != 0U) {
                        cv = pv;
                    } else if (enabled && cdVal != 0U && p_st->prevBool == 0U) {
                        if (cv > 0) { cv--; }
                    }
                    p_st->prevBool = cdVal;
                    p_st->timer_ms = (uint32_t)cv;
                    write_bool(p_vm, dst, (cv <= 0) ? 1U : 0U);
                    if (cvSlot != VM_SLOT_ALWAYS_ENABLED) {
                        write_int(p_vm, cvSlot, cv);
                    }
                }
                break;
            }
            case VM_OP_CTUD: {
                nextPc = (flags == 1U) ? (pc + 24U) : (pc + 20U);
                if (nextPc > p_vm->imageSizeBytes) { break; }
                uint16_t cdSlot   = read_u16_le(&p_vm->imageBuf[pc + 8U]);
                uint16_t rSlot    = read_u16_le(&p_vm->imageBuf[pc + 10U]);
                uint16_t pvSlot   = read_u16_le(&p_vm->imageBuf[pc + 12U]);
                uint16_t cvSlot   = read_u16_le(&p_vm->imageBuf[pc + 14U]);
                uint16_t stateIdx = read_u16_le(&p_vm->imageBuf[pc + 16U]);
                uint16_t ldSlot   = (flags == 1U) ? read_u16_le(&p_vm->imageBuf[pc + 18U]) : VM_SLOT_ALWAYS_ENABLED;
                uint16_t lvSlot   = (flags == 1U) ? read_u16_le(&p_vm->imageBuf[pc + 20U]) : 0U;
                if (enabled && stateIdx < VM_MAX_STATE_SLOTS) {
                    VmStateSlot_t *p_st = &p_vm->stateRam[stateIdx];
                    uint8_t cu = read_bool(p_vm, srcA);
                    uint8_t cd = read_bool(p_vm, cdSlot);
                    bool cuEdge = (cu != 0U && p_st->prevBool == 0U);
                    bool cdEdge = (cd != 0U && p_st->prevAuxBool == 0U);
                    p_st->prevBool    = cu;
                    p_st->prevAuxBool = cd;

                    int32_t cv = read_int(p_vm, cvSlot);
                    int32_t pv = read_int(p_vm, pvSlot);
                    if (read_bool(p_vm, rSlot) != 0U) {
                        cv = 0;
                    } else if (ldSlot != VM_SLOT_ALWAYS_ENABLED && read_bool(p_vm, ldSlot) != 0U) {
                        cv = read_int(p_vm, lvSlot);
                    } else {
                        if (cuEdge) { cv = (int32_t)((uint32_t)cv + 1U); }
                        if (cdEdge && cv > 0) { cv--; }
                    }
                    write_int(p_vm, cvSlot, cv);
                    write_bool(p_vm, dst, (cv >= pv) ? 1U : 0U);
                }
                break;
            }
            case VM_OP_RTC_GET: {
                if (enabled) {
                    int64_t ts = (p_vm->hal.rtc_unix_sec != NULL) ? p_vm->hal.rtc_unix_sec() : 0;
                    write_long(p_vm, dst, ts);
                }
                break;
            }
            case VM_OP_DECODE_DATE: {
                if (enabled) {
                    uint16_t monSlot = read_u16_le(&p_vm->imageBuf[pc + 8U]);
                    uint16_t daySlot = read_u16_le(&p_vm->imageBuf[pc + 10U]);
                    uint16_t hrSlot  = read_u16_le(&p_vm->imageBuf[pc + 12U]);
                    uint16_t minSlot = read_u16_le(&p_vm->imageBuf[pc + 14U]);
                    uint16_t secSlot = read_u16_le(&p_vm->imageBuf[pc + 16U]);
                    VmTzRule_t tz;
                    read_tz_rule(&p_vm->imageBuf[pc], &tz);
                    int64_t  utcTs   = read_long(p_vm, srcA);
                    int64_t  localTs = utcTs + tz_offset_sec_at_utc(utcTs, &tz);
                    int64_t  days    = (localTs >= 0) ? (localTs / 86400) : ((localTs - 86399) / 86400);
                    int64_t  rem     = localTs - (days * 86400);
                    int32_t  yr      = 1970;
                    uint32_t mon     = 1U;
                    uint32_t day     = 1U;
                    civil_from_days(days, &yr, &mon, &day);
                    write_int(p_vm, dst, yr);
                    write_int(p_vm, monSlot, (int32_t)mon);
                    write_int(p_vm, daySlot, (int32_t)day);
                    write_int(p_vm, hrSlot,  (int32_t)(rem / 3600));
                    write_int(p_vm, minSlot, (int32_t)((rem % 3600) / 60));
                    write_int(p_vm, secSlot, (int32_t)(rem % 60));
                }
                break;
            }
            case VM_OP_ENCODE_DATE: {
                if (enabled) {
                    uint16_t monSlot = read_u16_le(&p_vm->imageBuf[pc + 8U]);
                    uint16_t daySlot = read_u16_le(&p_vm->imageBuf[pc + 10U]);
                    uint16_t hrSlot  = read_u16_le(&p_vm->imageBuf[pc + 12U]);
                    uint16_t minSlot = read_u16_le(&p_vm->imageBuf[pc + 14U]);
                    uint16_t secSlot = read_u16_le(&p_vm->imageBuf[pc + 16U]);
                    VmTzRule_t tz;
                    read_tz_rule(&p_vm->imageBuf[pc], &tz);
                    int32_t  yr      = read_int(p_vm, srcA);
                    int32_t  mon     = read_int(p_vm, monSlot);
                    int32_t  day     = read_int(p_vm, daySlot);
                    int32_t  hr      = read_int(p_vm, hrSlot);
                    int32_t  min     = read_int(p_vm, minSlot);
                    int32_t  sec     = read_int(p_vm, secSlot);
                    if (mon < 1) { mon = 1; } else if (mon > 12) { mon = 12; }
                    if (day < 1) { day = 1; } else if (day > 31) { day = 31; }
                    int64_t ts = tz_local_to_utc(yr, (uint32_t)mon, (uint32_t)day, hr, min, sec, &tz);
                    write_long(p_vm, dst, ts);
                }
                break;
            }
            case VM_OP_WEEKLY_SCHED: {
                uint16_t onMin  = read_u16_le(&p_vm->imageBuf[pc + 8U]);
                uint16_t offMin = read_u16_le(&p_vm->imageBuf[pc + 10U]);
                uint8_t  qOut   = 0U;
                if (enabled && p_vm->hal.rtc_unix_sec != NULL) {
                    int64_t utcSec   = p_vm->hal.rtc_unix_sec();
                    int64_t localSec = (p_vm->hal.tz_utc_to_local != NULL)
                                     ? p_vm->hal.tz_utc_to_local(utcSec)
                                     : utcSec;
                    int64_t days     = (localSec >= 0) ? (localSec / 86400) : ((localSec - 86399) / 86400);
                    int32_t dow      = (int32_t)(((days + 3) % 7 + 7) % 7); // 0=Mon..6=Sun
                    int32_t secOfDay = (int32_t)(localSec - days * 86400);
                    int32_t minOfDay = secOfDay / 60;
                    if ((flags & (1U << (uint8_t)dow)) != 0U) {
                        if (onMin <= offMin) {
                            qOut = (minOfDay >= (int32_t)onMin && minOfDay < (int32_t)offMin) ? 1U : 0U;
                        } else {
                            qOut = (minOfDay >= (int32_t)onMin || minOfDay < (int32_t)offMin) ? 1U : 0U;
                        }
                    }
                }
                write_bool(p_vm, dst, qOut);
                break;
            }
            case VM_OP_RAMP: {
                uint16_t upSlot   = read_u16_le(&p_vm->imageBuf[pc + 8U]);
                uint16_t dnSlot   = read_u16_le(&p_vm->imageBuf[pc + 10U]);
                uint16_t rstSlot  = read_u16_le(&p_vm->imageBuf[pc + 12U]);
                uint16_t stateIdx = read_u16_le(&p_vm->imageBuf[pc + 14U]);
                if (stateIdx < VM_MAX_STATE_SLOTS) {
                    VmStateSlot_t *p_st = &p_vm->stateRam[stateIdx];
                    float target = read_float(p_vm, srcA);
                    float upRate = fabsf(read_float(p_vm, upSlot));
                    float dnRate = fabsf(read_float(p_vm, dnSlot));
                    uint8_t rst  = (rstSlot != VM_SLOT_ALWAYS_ENABLED && read_bool(p_vm, rstSlot) != 0U) ? 1U : 0U;
                    if (!isfinite(target)) {
                        /* hold: a NaN state fails every later compare and never ramps out */
                    } else if (rst != 0U || p_st->latchedBool == 0U) {
                        p_st->accFloat    = target;
                        p_st->latchedBool = 1U;
                    } else if (enabled) {
                        float dt_s = (float)dt_ms * 0.001f;
                        float cur  = p_st->accFloat;
                        if (target > cur) {
                            float step = (upRate > 0.0f) ? (upRate * dt_s) : (target - cur);
                            cur = (cur + step >= target) ? target : (cur + step);
                        } else if (target < cur) {
                            float step = (dnRate > 0.0f) ? (dnRate * dt_s) : (cur - target);
                            cur = (cur - step <= target) ? target : (cur - step);
                        }
                        p_st->accFloat = cur;
                    }
                    if (p_st->latchedBool != 0U) {
                        write_float(p_vm, dst, p_st->accFloat);
                    }
                }
                break;
            }
            case VM_OP_LUT: {
                nextPc = pc + 12U;
                if (nextPc > p_vm->imageSizeBytes) { break; }
                uint16_t errSlot = read_u16_le(&p_vm->imageBuf[pc + 8U]);
                uint16_t count   = read_u16_le(&p_vm->imageBuf[pc + 10U]);
                nextPc = pc + 12U + (uint32_t)count * 8U;
                if (nextPc > p_vm->imageSizeBytes) { break; }
                if (enabled) {
                    float xVal = read_float(p_vm, srcA);
                    float yOut = 0.0f;
                    uint8_t err = 1U;
                    if (count > 0U) {
                        if (flags == 0U) {
                            // Exact Index
                            for (uint16_t i = 0U; i < count; i++) {
                                uint32_t xb = read_u32_le(&p_vm->imageBuf[pc + 12U + i * 8U]);
                                uint32_t yb = read_u32_le(&p_vm->imageBuf[pc + 16U + i * 8U]);
                                float xi = 0.0f, yi = 0.0f;
                                memcpy(&xi, &xb, 4);
                                memcpy(&yi, &yb, 4);
                                if (fabsf(xi - xVal) < 0.5f) {
                                    yOut = yi;
                                    err = 0U;
                                    break;
                                }
                            }
                        } else {
                            // Linear Interpolation
                            err = 0U;
                            uint32_t xb0 = read_u32_le(&p_vm->imageBuf[pc + 12U]);
                            uint32_t yb0 = read_u32_le(&p_vm->imageBuf[pc + 16U]);
                            float x0 = 0.0f, y0 = 0.0f;
                            memcpy(&x0, &xb0, 4);
                            memcpy(&y0, &yb0, 4);
                            if (xVal <= x0 || count == 1U) {
                                yOut = y0;
                            } else {
                                bool foundSeg = false;
                                for (uint16_t i = 0U; i + 1U < count; i++) {
                                    uint32_t xa = read_u32_le(&p_vm->imageBuf[pc + 12U + i * 8U]);
                                    uint32_t ya = read_u32_le(&p_vm->imageBuf[pc + 16U + i * 8U]);
                                    uint32_t xb = read_u32_le(&p_vm->imageBuf[pc + 12U + (i + 1U) * 8U]);
                                    uint32_t yb = read_u32_le(&p_vm->imageBuf[pc + 16U + (i + 1U) * 8U]);
                                    float xA = 0.0f, yA = 0.0f, xB = 0.0f, yB = 0.0f;
                                    memcpy(&xA, &xa, 4); memcpy(&yA, &ya, 4);
                                    memcpy(&xB, &xb, 4); memcpy(&yB, &yb, 4);
                                    if (xVal <= xB) {
                                        float dx = xB - xA;
                                        yOut = (fabsf(dx) < 1e-9f) ? yA : (yA + ((xVal - xA) / dx) * (yB - yA));
                                        foundSeg = true;
                                        break;
                                    }
                                }
                                if (!foundSeg) {
                                    uint32_t xl = read_u32_le(&p_vm->imageBuf[pc + 12U + (count - 1U) * 8U + 4U]);
                                    memcpy(&yOut, &xl, 4);
                                }
                            }
                        }
                    }
                    if ((uint8_t)(dst >> VM_SLOT_TYPE_SHIFT) == VM_TYPE_FLOAT) {
                        write_float(p_vm, dst, yOut);
                    } else {
                        write_int(p_vm, dst, vm_f2i(roundf(yOut)));
                    }
                    if (errSlot != VM_SLOT_ALWAYS_ENABLED) {
                        write_bool(p_vm, errSlot, err);
                    }
                }
                break;
            }
            case VM_OP_DEADBAND: {
                uint16_t dbSlot   = read_u16_le(&p_vm->imageBuf[pc + 8U]);
                uint16_t stateIdx = read_u16_le(&p_vm->imageBuf[pc + 10U]);
                if (stateIdx < VM_MAX_STATE_SLOTS) {
                    VmStateSlot_t *p_st = &p_vm->stateRam[stateIdx];
                    float inVal = read_float(p_vm, srcA);
                    float db    = fabsf(read_float(p_vm, dbSlot));
                    if (p_st->latchedBool == 0U) {
                        p_st->accFloat    = inVal;
                        p_st->latchedBool = 1U;
                    } else if (enabled && fabsf(inVal - p_st->accFloat) > db) {
                        p_st->accFloat = inVal;
                    }
                    write_float(p_vm, dst, p_st->accFloat);
                }
                break;
            }
            case VM_OP_SPLITRANGE: {
                uint16_t midSlot = read_u16_le(&p_vm->imageBuf[pc + 8U]);
                uint16_t y2Slot  = read_u16_le(&p_vm->imageBuf[pc + 10U]);
                if (enabled) {
                    float inVal = read_float(p_vm, srcA);
                    float mid   = read_float(p_vm, midSlot);
                    if (mid < 0.0f) { mid = 0.0f; } else if (mid > 100.0f) { mid = 100.0f; }
                    float y1 = 0.0f, y2 = 0.0f;
                    if (inVal < mid && mid > 0.0f) {
                        y1 = ((mid - inVal) / mid) * 100.0f;
                        if (y1 > 100.0f) { y1 = 100.0f; }
                    } else if (inVal > mid && mid < 100.0f) {
                        y2 = ((inVal - mid) / (100.0f - mid)) * 100.0f;
                        if (y2 > 100.0f) { y2 = 100.0f; }
                    }
                    write_float(p_vm, dst, y1);
                    if (y2Slot != VM_SLOT_ALWAYS_ENABLED) {
                        write_float(p_vm, y2Slot, y2);
                    }
                } else {
                    write_float(p_vm, dst, 0.0f);
                    if (y2Slot != VM_SLOT_ALWAYS_ENABLED) {
                        write_float(p_vm, y2Slot, 0.0f);
                    }
                }
                break;
            }
            case VM_OP_PWM_SSR: {
                uint16_t prdSlot  = read_u16_le(&p_vm->imageBuf[pc + 8U]);
                uint16_t minOn    = read_u16_le(&p_vm->imageBuf[pc + 10U]);
                uint16_t minOff   = read_u16_le(&p_vm->imageBuf[pc + 12U]);
                uint16_t stateIdx = read_u16_le(&p_vm->imageBuf[pc + 14U]);
                if (stateIdx < VM_MAX_STATE_SLOTS) {
                    VmStateSlot_t *p_st = &p_vm->stateRam[stateIdx];
                    if (!enabled) {
                        p_st->timer_ms = 0U;
                        p_st->latchedBool = 0U;
                        write_bool(p_vm, dst, 0U);
                    } else {
                        int32_t prdMs = read_int(p_vm, prdSlot);
                        if (prdMs < 100) { prdMs = 100; }
                        float duty = read_float(p_vm, srcA);
                        if (duty < 0.0f) { duty = 0.0f; } else if (duty > 100.0f) { duty = 100.0f; }
                        uint32_t onMs = (uint32_t)lroundf((duty / 100.0f) * (float)prdMs);
                        if (onMs > 0U && onMs < (uint32_t)minOn) { onMs = (duty >= 50.0f) ? (uint32_t)minOn : 0U; }
                        if ((uint32_t)prdMs - onMs > 0U && ((uint32_t)prdMs - onMs) < (uint32_t)minOff) {
                            onMs = (uint32_t)prdMs;
                        }
                        uint32_t pos = (p_st->timer_ms + dt_ms) % (uint32_t)prdMs;
                        p_st->timer_ms = pos;
                        uint8_t qOut = (pos < onMs) ? 1U : 0U;
                        write_bool(p_vm, dst, qOut);
                    }
                }
                break;
            }
            case VM_OP_TOTALIZER: {
                uint16_t rstSlot  = read_u16_le(&p_vm->imageBuf[pc + 8U]);
                uint16_t stateIdx = read_u16_le(&p_vm->imageBuf[pc + 10U]);
                if (stateIdx < VM_MAX_STATE_SLOTS) {
                    VmStateSlot_t *p_st = &p_vm->stateRam[stateIdx];
                    uint8_t rst = (rstSlot != VM_SLOT_ALWAYS_ENABLED && read_bool(p_vm, rstSlot) != 0U) ? 1U : 0U;
                    if (rst != 0U) {
                        p_st->accFloat = 0.0f;
                        p_st->auxFloat = 0.0f;
                    } else if (enabled) {
                        float flow = read_float(p_vm, srcA);
                        float div  = (flags == 2U) ? 3600.0f : ((flags == 1U) ? 60.0f : 1.0f);
                        float inc  = flow * ((float)dt_ms * 0.001f / div);
                        /* Kahan sum, auxFloat keeps the low-order part a plain float sum drops
                         * (10 l/min in T4 used to stop counting at 16384). A NaN is skipped. */
                        if (isfinite(inc)) {
                            float y = inc - p_st->auxFloat;
                            float t = p_st->accFloat + y;
                            p_st->auxFloat = (t - p_st->accFloat) - y;
                            p_st->accFloat = t;
                        }
                    }
                    write_float(p_vm, dst, p_st->accFloat);
                }
                break;
            }
            case VM_OP_SCAN_INFO: {
                uint16_t tckSlot = read_u16_le(&p_vm->imageBuf[pc + 8U]);
                uint16_t ethSlot = read_u16_le(&p_vm->imageBuf[pc + 10U]);
                uint16_t stnSlot = read_u16_le(&p_vm->imageBuf[pc + 12U]);
                uint16_t estSlot = read_u16_le(&p_vm->imageBuf[pc + 14U]);
                uint16_t upSlot  = read_u16_le(&p_vm->imageBuf[pc + 16U]);
                /* 31 bits per thread: wraps to 0 after 2^31 steps (~54 days at 5 ms) instead of going negative */
                write_int(p_vm, dst, (int32_t)(threadScan & 0x7FFFFFFFU));
                if (srcA != VM_SLOT_ALWAYS_ENABLED) { write_bool(p_vm, srcA, firstScan ? 1U : 0U); }
                if (tckSlot != VM_SLOT_ALWAYS_ENABLED) { write_int(p_vm, tckSlot, (int32_t)dt_ms); }
                if (estSlot != VM_SLOT_ALWAYS_ENABLED) { write_bool(p_vm, estSlot, p_vm->estopActive ? 1U : 0U); }
                uint8_t ethUp = 0U, stnId = 1U;
                uint32_t upMs = 0U;
                if (p_vm->hal.get_sys_info != NULL) {
                    p_vm->hal.get_sys_info(&ethUp, &stnId, &upMs);
                }
                if (ethSlot != VM_SLOT_ALWAYS_ENABLED) { write_bool(p_vm, ethSlot, ethUp); }
                if (stnSlot != VM_SLOT_ALWAYS_ENABLED) { write_int(p_vm, stnSlot, (int32_t)stnId); }
                if (upSlot != VM_SLOT_ALWAYS_ENABLED)  { write_int(p_vm, upSlot, (int32_t)(upMs / 1000U)); }
                break;
            }
            case VM_OP_SET_INFO: {
                uint16_t rtcSlot  = read_u16_le(&p_vm->imageBuf[pc + 8U]);
                uint16_t stnSlot  = read_u16_le(&p_vm->imageBuf[pc + 10U]);
                uint16_t errSlot  = read_u16_le(&p_vm->imageBuf[pc + 12U]);
                uint16_t stateIdx = read_u16_le(&p_vm->imageBuf[pc + 14U]);
                uint8_t dn = 0U, err = 0U;
                if (stateIdx < VM_MAX_STATE_SLOTS) {
                    VmStateSlot_t *p_st = &p_vm->stateRam[stateIdx];
                    uint8_t trg = (enabled && read_bool(p_vm, srcA) != 0U) ? 1U : 0U;
                    if (trg != 0U && p_st->prevBool == 0U) {
                        if (rtcSlot != VM_SLOT_ALWAYS_ENABLED) {
                            int64_t rSec = read_long(p_vm, rtcSlot);
                            if (rSec > 0 && p_vm->hal.rtc_set_unix_sec != NULL) {
                                if (!p_vm->hal.rtc_set_unix_sec(rSec)) { err = 1U; }
                            }
                        }
                        if (stnSlot != VM_SLOT_ALWAYS_ENABLED) {
                            int32_t sId = read_int(p_vm, stnSlot);
                            if (sId >= 1 && sId <= 247 && p_vm->hal.set_station_id != NULL) {
                                if (!p_vm->hal.set_station_id((uint8_t)sId)) { err = 1U; }
                            }
                        }
                        dn = (err == 0U) ? 1U : 0U;
                    }
                    p_st->prevBool = trg;
                }
                write_bool(p_vm, dst, dn);
                if (errSlot != VM_SLOT_ALWAYS_ENABLED) { write_bool(p_vm, errSlot, err); }
                break;
            }
            case VM_OP_SYSTEM_CMD: {
                uint16_t argSlot  = read_u16_le(&p_vm->imageBuf[pc + 8U]);
                uint16_t errSlot  = read_u16_le(&p_vm->imageBuf[pc + 10U]);
                uint16_t stateIdx = read_u16_le(&p_vm->imageBuf[pc + 12U]);
                uint8_t dn = 0U, err = 0U;
                bool abortScan = false;
                if (stateIdx < VM_MAX_STATE_SLOTS) {
                    VmStateSlot_t *p_st = &p_vm->stateRam[stateIdx];
                    uint8_t trg = (enabled && read_bool(p_vm, srcA) != 0U) ? 1U : 0U;
                    if (trg != 0U && p_st->prevBool == 0U) {
                        int32_t arg = (argSlot != VM_SLOT_ALWAYS_ENABLED) ? read_int(p_vm, argSlot) : 0;
                        dn = 1U;
                        switch (flags) {
                            case 0U: // FAULT
                                p_vm->runState      = VM_STATE_FAULT;
                                p_vm->lastFaultCode = (arg > 0) ? (VmStatus_t)arg : VM_ERR_PARAM;
                                p_vm->lastFaultPc   = (uint16_t)pc;
                                abortScan = true;
                                break;
                            case 1U: // STOP
                                p_vm->runState = VM_STATE_STOPPED;
                                abortScan = true;
                                break;
                            case 2U: // PAUSE
                                p_vm->runState = VM_STATE_PAUSED;
                                abortScan = true;
                                break;
                            case 3U: // ESTOP
                                p_vm->estopActive = 1U;
                                p_vm->estopMask  |= 0x8000U;   /* software latch, as the protocol trip */
                                p_vm->runState    = VM_STATE_ESTOP;
                                abortScan = true;
                                break;
                            default:
                                if (p_vm->hal.system_cmd != NULL) {
                                    if (!p_vm->hal.system_cmd(flags, arg)) { err = 1U; dn = 0U; }
                                } else {
                                    err = 1U; dn = 0U;
                                }
                                break;
                        }
                    }
                    p_st->prevBool = trg;
                }
                write_bool(p_vm, dst, dn);
                if (errSlot != VM_SLOT_ALWAYS_ENABLED) { write_bool(p_vm, errSlot, err); }
                if (abortScan) {
                    return (p_vm->runState == VM_STATE_FAULT) ? p_vm->lastFaultCode : VM_OK;
                }
                break;
            }
            case VM_OP_IO_READ: {
                if (enabled) {
                    if (flags == VM_IO_DI && p_vm->hal.di_read != NULL) {
                        write_bool(p_vm, dst, p_vm->hal.di_read(srcA));
                    } else if (flags == VM_IO_AI && p_vm->hal.ai_read != NULL) {
                        write_int(p_vm, dst, p_vm->hal.ai_read(srcA));
                    }
                }
                break;
            }
            case VM_OP_IO_WRITE: {
                if (enabled) {
                    if (flags == VM_IO_DO && p_vm->hal.do_write != NULL) {
                        p_vm->hal.do_write(dst, read_bool(p_vm, srcA));
                    } else if (flags == VM_IO_AO && p_vm->hal.ao_write != NULL) {
                        p_vm->hal.ao_write(dst, read_int(p_vm, srcA));
                    }
                }
                break;
            }
            case VM_OP_IO_PWM: {
                uint16_t frqSlot = read_u16_le(&p_vm->imageBuf[pc + 8U]);
                uint16_t dtySlot = read_u16_le(&p_vm->imageBuf[pc + 10U]);
                if (p_vm->hal.pwm_set != NULL) {
                    float frq = read_float(p_vm, frqSlot);
                    float dty = enabled ? read_float(p_vm, dtySlot) : 0.0f;
                    uint8_t act = p_vm->hal.pwm_set(srcA, flags, frq, dty, enabled ? 1U : 0U);
                    write_bool(p_vm, dst, act);
                }
                break;
            }
            case VM_OP_STEPPER_COIL: {
                uint16_t runSlot = read_u16_le(&p_vm->imageBuf[pc + 8U]);
                uint16_t tgtSlot = read_u16_le(&p_vm->imageBuf[pc + 10U]);
                uint16_t spdSlot = read_u16_le(&p_vm->imageBuf[pc + 12U]);
                uint16_t accSlot = read_u16_le(&p_vm->imageBuf[pc + 14U]);
                uint16_t dirSlot = read_u16_le(&p_vm->imageBuf[pc + 16U]);
                uint16_t hldSlot = read_u16_le(&p_vm->imageBuf[pc + 18U]);
                uint16_t rstSlot = read_u16_le(&p_vm->imageBuf[pc + 20U]);
                uint16_t bsySlot = read_u16_le(&p_vm->imageBuf[pc + 22U]);
                uint16_t dnSlot  = read_u16_le(&p_vm->imageBuf[pc + 24U]);
                uint16_t errSlot = read_u16_le(&p_vm->imageBuf[pc + 26U]);
                const uint8_t *p_pins = &p_vm->imageBuf[pc + 28U];
                if (p_vm->hal.stepper_update != NULL) {
                    int64_t pos = 0;
                    uint8_t bsy = 0U, dn = 0U, err = 0U;
                    uint8_t subMode  = (uint8_t)(flags & 0x1FU);
                    uint8_t ctrlMode = (uint8_t)((flags >> 5U) & 0x03U);
                    p_vm->hal.stepper_update((uint8_t)srcA, 0U, subMode, ctrlMode,
                                             enabled ? 1U : 0U, read_bool(p_vm, runSlot),
                                             read_bool(p_vm, dirSlot), read_bool(p_vm, hldSlot),
                                             read_bool(p_vm, rstSlot), read_long(p_vm, tgtSlot),
                                             read_float(p_vm, spdSlot), read_float(p_vm, accSlot),
                                             p_pins, &pos, &bsy, &dn, &err);
                    write_long(p_vm, dst, pos);
                    if (bsySlot != VM_SLOT_ALWAYS_ENABLED) { write_bool(p_vm, bsySlot, bsy); }
                    if (dnSlot  != VM_SLOT_ALWAYS_ENABLED) { write_bool(p_vm, dnSlot, dn); }
                    if (errSlot != VM_SLOT_ALWAYS_ENABLED) { write_bool(p_vm, errSlot, err); }
                }
                break;
            }
            case VM_OP_STEPPER_SD: {
                uint16_t runSlot = read_u16_le(&p_vm->imageBuf[pc + 8U]);
                uint16_t tgtSlot = read_u16_le(&p_vm->imageBuf[pc + 10U]);
                uint16_t spdSlot = read_u16_le(&p_vm->imageBuf[pc + 12U]);
                uint16_t accSlot = read_u16_le(&p_vm->imageBuf[pc + 14U]);
                uint16_t dirSlot = read_u16_le(&p_vm->imageBuf[pc + 16U]);
                uint16_t rstSlot = read_u16_le(&p_vm->imageBuf[pc + 18U]);
                uint16_t bsySlot = read_u16_le(&p_vm->imageBuf[pc + 20U]);
                uint16_t dnSlot  = read_u16_le(&p_vm->imageBuf[pc + 22U]);
                uint16_t errSlot = read_u16_le(&p_vm->imageBuf[pc + 24U]);
                uint8_t pins5[5] = { p_vm->imageBuf[pc + 26U], p_vm->imageBuf[pc + 27U], p_vm->imageBuf[pc + 28U], 0xFFU, 0xFFU };
                if (p_vm->hal.stepper_update != NULL) {
                    int64_t pos = 0;
                    uint8_t bsy = 0U, dn = 0U, err = 0U;
                    uint8_t ctrlMode = (uint8_t)(flags & 0x03U);
                    uint8_t enActiveLow = (uint8_t)((flags >> 2U) & 0x01U);
                    p_vm->hal.stepper_update((uint8_t)srcA, 1U, enActiveLow, ctrlMode,
                                             enabled ? 1U : 0U, read_bool(p_vm, runSlot),
                                             read_bool(p_vm, dirSlot), 0U,
                                             read_bool(p_vm, rstSlot), read_long(p_vm, tgtSlot),
                                             read_float(p_vm, spdSlot), read_float(p_vm, accSlot),
                                             pins5, &pos, &bsy, &dn, &err);
                    write_long(p_vm, dst, pos);
                    if (bsySlot != VM_SLOT_ALWAYS_ENABLED) { write_bool(p_vm, bsySlot, bsy); }
                    if (dnSlot  != VM_SLOT_ALWAYS_ENABLED) { write_bool(p_vm, dnSlot, dn); }
                    if (errSlot != VM_SLOT_ALWAYS_ENABLED) { write_bool(p_vm, errSlot, err); }
                }
                break;
            }
            case VM_OP_SERVO_PWM: {
                uint16_t posSlot  = read_u16_le(&p_vm->imageBuf[pc + 8U]);
                uint16_t spdSlot  = read_u16_le(&p_vm->imageBuf[pc + 10U]);
                uint16_t actSlot  = read_u16_le(&p_vm->imageBuf[pc + 12U]);
                uint16_t freqHz   = read_u16_le(&p_vm->imageBuf[pc + 14U]);
                uint16_t minUs    = read_u16_le(&p_vm->imageBuf[pc + 16U]);
                uint16_t maxUs    = read_u16_le(&p_vm->imageBuf[pc + 18U]);
                uint16_t stateIdx = read_u16_le(&p_vm->imageBuf[pc + 20U]);
                uint32_t minBits  = read_u32_le(&p_vm->imageBuf[pc + 24U]);
                uint32_t maxBits  = read_u32_le(&p_vm->imageBuf[pc + 28U]);
                float minVal = 0.0f, maxVal = 180.0f;
                memcpy(&minVal, &minBits, sizeof(minVal));
                memcpy(&maxVal, &maxBits, sizeof(maxVal));
                if (stateIdx < VM_MAX_STATE_SLOTS && p_vm->hal.pwm_set != NULL) {
                    VmStateSlot_t *p_st = &p_vm->stateRam[stateIdx];
                    if (!enabled) {
                        uint8_t act = p_vm->hal.pwm_set(srcA, VM_PWM_FLAG_DIRECT_DIO, (float)freqHz, 0.0f, 0U);
                        if (actSlot != VM_SLOT_ALWAYS_ENABLED) { write_bool(p_vm, actSlot, act); }
                    } else {
                        float target = read_float(p_vm, posSlot);
                        float speed  = read_float(p_vm, spdSlot);
                        float loV = (minVal < maxVal) ? minVal : maxVal;
                        float hiV = (minVal > maxVal) ? minVal : maxVal;
                        if (isnan(target) || isinf(target)) { target = loV; }
                        if (target < loV) { target = loV; }
                        if (target > hiV) { target = hiV; }
                        if (p_st->prevBool == 0U || speed <= 0.0f) {
                            p_st->accFloat = target;
                            p_st->prevBool = 1U;
                        } else {
                            float maxStep = speed * ((dt_us > 0U) ? ((float)dt_us / 1000000.0f) : 0.005f);
                            float diff = target - p_st->accFloat;
                            if (fabsf(diff) <= maxStep) { p_st->accFloat = target; }
                            else { p_st->accFloat += (diff > 0.0f) ? maxStep : -maxStep; }
                        }
                        float span = maxVal - minVal;
                        float norm = (fabsf(span) > 1e-6f) ? ((p_st->accFloat - minVal) / span) : 0.5f;
                        if (norm < 0.0f) { norm = 0.0f; } else if (norm > 1.0f) { norm = 1.0f; }
                        float pulseUs = (float)minUs + norm * (float)((int32_t)maxUs - (int32_t)minUs);
                        float periodUs = (freqHz > 0U) ? (1000000.0f / (float)freqHz) : 20000.0f;
                        float dutyPct = (pulseUs / periodUs) * 100.0f;
                        uint8_t act = p_vm->hal.pwm_set(srcA, VM_PWM_FLAG_DIRECT_DIO, (float)freqHz, dutyPct, 1U);
                        write_float(p_vm, dst, p_st->accFloat);
                        if (actSlot != VM_SLOT_ALWAYS_ENABLED) { write_bool(p_vm, actSlot, act); }
                    }
                }
                break;
            }
            case VM_OP_ENCODER: {
                uint16_t rstSlot = read_u16_le(&p_vm->imageBuf[pc + 8U]);
                uint16_t velSlot = read_u16_le(&p_vm->imageBuf[pc + 10U]);
                uint16_t pinA    = read_u16_le(&p_vm->imageBuf[pc + 12U]);
                uint16_t pinB    = read_u16_le(&p_vm->imageBuf[pc + 14U]);
                if (enabled && p_vm->hal.encoder_poll != NULL) {
                    int64_t cnt = 0;
                    int32_t vel = 0;
                    uint8_t rst = (rstSlot != VM_SLOT_ALWAYS_ENABLED) ? read_bool(p_vm, rstSlot) : 0U;
                    p_vm->hal.encoder_poll((uint8_t)srcA, flags, pinA, pinB, rst, &cnt, &vel);
                    write_long(p_vm, dst, cnt);
                    if (velSlot != VM_SLOT_ALWAYS_ENABLED) { write_int(p_vm, velSlot, vel); }
                }
                break;
            }
            case VM_OP_TACHOMETER: {
                uint16_t rstSlot    = read_u16_le(&p_vm->imageBuf[pc + 8U]);
                uint16_t hzSlot     = read_u16_le(&p_vm->imageBuf[pc + 10U]);
                uint16_t cntSlot    = read_u16_le(&p_vm->imageBuf[pc + 12U]);
                uint16_t stateIdx   = read_u16_le(&p_vm->imageBuf[pc + 14U]);
                uint16_t ppr        = read_u16_le(&p_vm->imageBuf[pc + 16U]);
                uint16_t timeoutMs  = read_u16_le(&p_vm->imageBuf[pc + 18U]);
                uint16_t minPulseUs = read_u16_le(&p_vm->imageBuf[pc + 20U]);
                if (enabled && stateIdx < VM_MAX_STATE_SLOTS) {
                    VmStateSlot_t *p_st = &p_vm->stateRam[stateIdx];
                    if (rstSlot != VM_SLOT_ALWAYS_ENABLED && read_bool(p_vm, rstSlot) != 0U) {
                        p_st->accFloat = 0.0f;
                        p_st->auxFloat = 0.0f;
                        p_st->timer_ms = 0U;
                    }
                    uint32_t edges = 0U, periodUs = 0U;
                    /* flags bit0 = falling, bit1 = both edges (Hz and Cnt then count every edge) */
                    uint8_t edgeMode = ((flags & 0x02U) != 0U) ? 2U : (uint8_t)(flags & 0x01U);
                    if (p_vm->hal.int_capture_poll != NULL &&
                        p_vm->hal.int_capture_poll(srcA, 3U /*PERIOD_US*/, edgeMode, minPulseUs,
                                                   &edges, &periodUs, NULL, NULL)) {
                        st_set_count(p_st, st_get_count(p_st) + edges);
                        if (edges > 0U && periodUs > 0U) {
                            p_st->auxFloat = 1000000.0f / (float)periodUs;
                            p_st->timer_ms = 0U;
                        } else {
                            p_st->timer_ms += dt_ms;
                            if (timeoutMs > 0U && p_st->timer_ms >= (uint32_t)timeoutMs) {
                                p_st->auxFloat = 0.0f;
                            }
                        }
                    }
                    float hz  = p_st->auxFloat;
                    float rpm = (ppr > 0U) ? ((hz * 60.0f) / (float)ppr) : 0.0f;
                    write_float(p_vm, dst, rpm);
                    if (hzSlot  != VM_SLOT_ALWAYS_ENABLED) { write_float(p_vm, hzSlot, hz); }
                    if (cntSlot != VM_SLOT_ALWAYS_ENABLED) { write_long(p_vm, cntSlot, (int64_t)st_get_count(p_st)); }
                }
                break;
            }
            case VM_OP_COMM_EXEC: {
                if (flags == VM_COMM_TMP75) {
                    nextPc = pc + 12U;
                    if (nextPc > p_vm->imageSizeBytes) { break; }
                    uint16_t okSlot = read_u16_le(&p_vm->imageBuf[pc + 8U]);
                    int64_t  rxVal;
                    int32_t  err;
                    if (enabled && vm_comm_read(p_vm, VM_COMM_TMP75, srcA, 0, &rxVal, &err)) {
                        if (err == 0) {   /* keep the last good value on an error or before the first read */
                            write_float(p_vm, dst, vm_bits_to_float(rxVal));
                        }
                        write_opt_bool(p_vm, okSlot, err == 0);
                    } else if (!enabled) {
                        write_opt_bool(p_vm, okSlot, false);
                    }
                } else if (flags == VM_COMM_DS18B20) {
                    nextPc = pc + 20U;
                    if (nextPc > p_vm->imageSizeBytes) { break; }
                    uint16_t okSlot = read_u16_le(&p_vm->imageBuf[pc + 8U]);
                    uint64_t rom64  = read_u64_le(&p_vm->imageBuf[pc + 12U]);
                    int64_t  rxVal;
                    int32_t  err;
                    if (enabled && vm_comm_read(p_vm, VM_COMM_DS18B20, srcA, (int64_t)rom64, &rxVal, &err)) {
                        if (err == 0) {
                            write_float(p_vm, dst, vm_bits_to_float(rxVal));
                        }
                        write_opt_bool(p_vm, okSlot, err == 0);
                    } else if (!enabled) {
                        write_opt_bool(p_vm, okSlot, false);
                    }
                } else if (flags == VM_COMM_CH455G) {
                    nextPc = pc + 24U;
                    if (nextPc > p_vm->imageSizeBytes) { break; }
                    uint16_t modeAndMask = read_u16_le(&p_vm->imageBuf[pc + 8U]);
                    uint16_t slot0       = read_u16_le(&p_vm->imageBuf[pc + 10U]);
                    uint16_t slot1       = read_u16_le(&p_vm->imageBuf[pc + 12U]);
                    uint16_t slot2       = read_u16_le(&p_vm->imageBuf[pc + 14U]);
                    uint16_t slot3       = read_u16_le(&p_vm->imageBuf[pc + 16U]);
                    uint16_t slot4       = read_u16_le(&p_vm->imageBuf[pc + 18U]);
                    uint16_t slot5       = read_u16_le(&p_vm->imageBuf[pc + 20U]);

                    uint8_t  mode      = (uint8_t)(modeAndMask & 0x01U);
                    uint8_t  digitMask = (uint8_t)((modeAndMask >> 4U) & 0x0FU);
                    uint64_t txPacked  = 0ULL;

                    if (mode == 0U) {
                        float    val = read_float(p_vm, slot0);
                        uint32_t fBits = 0U;
                        memcpy(&fBits, &val, sizeof(fBits));
                        int32_t dec = read_int(p_vm, slot1);
                        int32_t brt = read_int(p_vm, slot2);
                        if (dec < 0) { dec = 0; } else if (dec > 3) { dec = 3; }
                        if (brt < 1) { brt = 1; } else if (brt > 8) { brt = 8; }
                        txPacked = (uint64_t)fBits
                                 | (((uint64_t)(uint32_t)dec) << 32U)
                                 | (((uint64_t)(uint32_t)brt) << 36U);
                    } else {
                        int32_t d[4] = {
                            read_int(p_vm, slot0),
                            read_int(p_vm, slot1),
                            read_int(p_vm, slot2),
                            read_int(p_vm, slot3)
                        };
                        int32_t dpMask = read_int(p_vm, slot4);
                        int32_t brt    = read_int(p_vm, slot5);
                        if (brt < 1) { brt = 1; } else if (brt > 8) { brt = 8; }
                        uint32_t segPacked = 0U;
                        for (uint8_t i = 0U; i < 4U; i++) {
                            uint8_t seg = ((digitMask & (1U << i)) != 0U)
                                        ? vm_encode_ch455g_seg(d[i], ((dpMask >> i) & 1) != 0)
                                        : 0x00U;
                            segPacked |= ((uint32_t)seg) << (i * 8U);
                        }
                        txPacked = (uint64_t)segPacked
                                 | (((uint64_t)(uint32_t)brt) << 36U);
                    }

                    txPacked |= (((uint64_t)digitMask) << 40U)
                             |  (((uint64_t)(enabled ? 1U : 0U)) << 44U)
                             |  (((uint64_t)mode) << 45U);

                    if (p_vm->hal.comm_exec != NULL) {
                        int64_t rxVal = 0;
                        int32_t err   = 0;
                        p_vm->hal.comm_exec(VM_COMM_CH455G, srcA, (int64_t)txPacked, &rxVal, &err);
                        write_bool(p_vm, dst, (enabled && err == 0) ? 1U : 0U);
                    } else {
                        write_bool(p_vm, dst, 0U);
                    }
                } else if (flags == VM_COMM_MODBUS_RTU) {
                    nextPc = pc + 16U;
                    if (nextPc > p_vm->imageSizeBytes) { break; }
                    uint16_t regAddr     = read_u16_le(&p_vm->imageBuf[pc + 8U]);
                    uint16_t valOrOkSlot = read_u16_le(&p_vm->imageBuf[pc + 10U]);
                    uint16_t errSlot     = read_u16_le(&p_vm->imageBuf[pc + 12U]);
                    bool     isWrite     = ((srcA >> 10U) & 0x01U) != 0U;

                    if (enabled && p_vm->hal.comm_exec != NULL) {
                        uint64_t txPacked = ((uint64_t)regAddr << 32U);
                        if (isWrite) {
                            if ((uint8_t)(valOrOkSlot >> VM_SLOT_TYPE_SHIFT) == VM_TYPE_FLOAT) {
                                float fv = read_float(p_vm, valOrOkSlot);
                                uint32_t fb = 0U;
                                memcpy(&fb, &fv, 4U);
                                txPacked |= (uint64_t)fb;
                            } else {
                                txPacked |= (uint64_t)(uint32_t)read_int(p_vm, valOrOkSlot);
                            }
                        }
                        int64_t rxVal = 0;
                        int32_t err   = -1;
                        p_vm->hal.comm_exec(VM_COMM_MODBUS_RTU, srcA, (int64_t)txPacked, &rxVal, &err);
                        if (!isWrite) {
                            uint8_t dt = (uint8_t)(dst >> VM_SLOT_TYPE_SHIFT);
                            if (dt == VM_TYPE_FLOAT) {
                                uint32_t fb = (uint32_t)(uint64_t)rxVal;
                                float fv = 0.0f;
                                memcpy(&fv, &fb, 4U);
                                write_float(p_vm, dst, fv);
                            } else if (dt == VM_TYPE_LONG) {
                                write_long(p_vm, dst, rxVal);
                            } else {
                                write_int(p_vm, dst, (int32_t)rxVal);
                            }
                            if (valOrOkSlot != VM_SLOT_ALWAYS_ENABLED) {
                                write_bool(p_vm, valOrOkSlot, (err == 0) ? 1U : 0U);
                            }
                        } else {
                            write_bool(p_vm, dst, (err == 0) ? 1U : 0U);
                        }
                        if (errSlot != VM_SLOT_ALWAYS_ENABLED) {
                            write_int(p_vm, errSlot, err);
                        }
                    } else {
                        if (!isWrite && valOrOkSlot != VM_SLOT_ALWAYS_ENABLED) {
                            write_bool(p_vm, valOrOkSlot, 0U);
                        } else if (isWrite) {
                            write_bool(p_vm, dst, 0U);
                        }
                    }
                } else if (flags == VM_COMM_REST_GET || flags == VM_COMM_REST_POST) {
                    nextPc = pc + 16U;
                    if (nextPc > p_vm->imageSizeBytes) { break; }
                    uint16_t stsOrValSlot  = read_u16_le(&p_vm->imageBuf[pc + 8U]);
                    uint16_t rdySlot       = read_u16_le(&p_vm->imageBuf[pc + 10U]);
                    uint8_t  urlLen        = p_vm->imageBuf[pc + 12U];
                    uint8_t  keyLen        = p_vm->imageBuf[pc + 13U];
                    uint16_t paddedDataLen = read_u16_le(&p_vm->imageBuf[pc + 14U]);
                    nextPc = pc + 16U + paddedDataLen;
                    if (nextPc > p_vm->imageSizeBytes || (uint16_t)(urlLen + keyLen) > paddedDataLen) { break; }

                    bool isPost = (flags == VM_COMM_REST_POST);
                    if (enabled && p_vm->hal.comm_exec != NULL) {
                        VmRestReq_t req;
                        req.p_url      = (const char *)&p_vm->imageBuf[pc + 16U];
                        req.urlLen     = urlLen;
                        req.p_jsonKey  = (keyLen > 0U) ? (const char *)&p_vm->imageBuf[pc + 16U + urlLen] : NULL;
                        req.keyLen     = keyLen;
                        req.timeoutMs  = srcA;
                        req.txFloatVal = isPost ? read_float(p_vm, stsOrValSlot) : 0.0f;
                        int64_t rxVal = 0;
                        int32_t err   = 0;
                        p_vm->hal.comm_exec(flags, (uint16_t)pc, (int64_t)(uintptr_t)&req, &rxVal, &err);
                        uint32_t fBits  = (uint32_t)((uint64_t)rxVal & 0xFFFFFFFFULL);
                        int16_t  httpSt = (int16_t)(uint16_t)(((uint64_t)rxVal >> 32U) & 0xFFFFU);
                        uint8_t  rdy    = (uint8_t)(((uint64_t)rxVal >> 48U) & 0x01U);
                        if (!isPost) {
                            if (err == 0) {   /* keep the last good value while offline or failing */
                                float outVal = 0.0f;
                                memcpy(&outVal, &fBits, sizeof(outVal));
                                write_float(p_vm, dst, outVal);
                            }
                            if (stsOrValSlot != VM_SLOT_ALWAYS_ENABLED) {
                                write_int(p_vm, stsOrValSlot, (int32_t)httpSt);
                            }
                        } else {
                            write_int(p_vm, dst, (int32_t)httpSt);
                        }
                        if (rdySlot != VM_SLOT_ALWAYS_ENABLED) {
                            write_bool(p_vm, rdySlot, rdy);
                        }
                    } else if (!enabled && rdySlot != VM_SLOT_ALWAYS_ENABLED) {
                        write_bool(p_vm, rdySlot, 0U);
                    }
                } else if (flags == VM_COMM_BME280) {
                    nextPc = pc + 16U;
                    if (nextPc > p_vm->imageSizeBytes) { break; }
                    uint16_t humSlot = read_u16_le(&p_vm->imageBuf[pc + 8U]);
                    uint16_t prsSlot = read_u16_le(&p_vm->imageBuf[pc + 10U]);
                    uint16_t okSlot  = read_u16_le(&p_vm->imageBuf[pc + 12U]);
                    int64_t  rxVal;
                    int32_t  err;
                    if (enabled && vm_comm_read(p_vm, VM_COMM_BME280, srcA, 0, &rxVal, &err)) {
                        int16_t  t_x100 = (int16_t)(uint16_t)((uint64_t)rxVal & 0xFFFFULL);
                        uint16_t h_x100 = (uint16_t)(((uint64_t)rxVal >> 16U) & 0xFFFFULL);
                        uint32_t p_pa   = (uint32_t)(((uint64_t)rxVal >> 32U) & 0xFFFFFFFFULL);
                        if (err == 0) {
                            write_float(p_vm, dst, (float)t_x100 / 100.0f);
                            if (humSlot != VM_SLOT_ALWAYS_ENABLED) {
                                write_float(p_vm, humSlot, (float)h_x100 / 100.0f);
                            }
                            if (prsSlot != VM_SLOT_ALWAYS_ENABLED) {
                                write_float(p_vm, prsSlot, (float)p_pa / 100.0f);
                            }
                        }
                        write_opt_bool(p_vm, okSlot, err == 0);
                    } else if (!enabled) {
                        write_opt_bool(p_vm, okSlot, false);
                    }
                } else if (flags == VM_COMM_SHT40) {
                    nextPc = pc + 12U;
                    if (nextPc > p_vm->imageSizeBytes) { break; }
                    uint16_t humSlot = read_u16_le(&p_vm->imageBuf[pc + 8U]);
                    uint16_t okSlot  = read_u16_le(&p_vm->imageBuf[pc + 10U]);
                    int64_t  rxVal;
                    int32_t  err;
                    if (enabled && vm_comm_read(p_vm, VM_COMM_SHT40, srcA, 0, &rxVal, &err)) {
                        int16_t  t_x100 = (int16_t)(uint16_t)((uint64_t)rxVal & 0xFFFFULL);
                        uint16_t h_x100 = (uint16_t)(((uint64_t)rxVal >> 16U) & 0xFFFFULL);
                        if (err == 0) {
                            write_float(p_vm, dst, (float)t_x100 / 100.0f);
                            if (humSlot != VM_SLOT_ALWAYS_ENABLED) {
                                write_float(p_vm, humSlot, (float)h_x100 / 100.0f);
                            }
                        }
                        write_opt_bool(p_vm, okSlot, err == 0);
                    } else if (!enabled) {
                        write_opt_bool(p_vm, okSlot, false);
                    }
                }
                break;
            }
            default: {
                p_vm->lastFaultCode = VM_ERR_FAULT_OPCODE;
                p_vm->lastFaultPc   = (uint16_t)pc;
                p_vm->runState      = VM_STATE_FAULT;
                return VM_ERR_FAULT_OPCODE;
            }
        }

        prevPc = pc;
        pc     = nextPc;
    }

    p_vm->scanCount++;
    if (p_vm->hal.time_micros != NULL) {
        p_vm->threadActual_us[threadId] = p_vm->hal.time_micros() - start_us;
    }
    return VM_OK;
}
