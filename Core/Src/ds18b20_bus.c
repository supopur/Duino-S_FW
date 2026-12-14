/* DS18B20 bus bookkeeping (see ds18b20_bus.h). Pure logic, no HAL. */

#include "ds18b20_bus.h"
#include <string.h>

uint8_t DsCrc8(const uint8_t *p_data, uint8_t len)
{
    uint8_t crc = 0U;
    for (uint8_t i = 0U; i < len; i++) {
        uint8_t inbyte = p_data[i];
        for (uint8_t b = 0U; b < 8U; b++) {
            uint8_t mix = (crc ^ inbyte) & 0x01U;
            crc >>= 1U;
            if (mix != 0U) {
                crc ^= 0x8CU;
            }
            inbyte >>= 1U;
        }
    }
    return crc;
}

bool DsFamilySupported(uint8_t family)
{
    return family == DS_FAMILY_DS18B20 || family == DS_FAMILY_DS1822 || family == DS_FAMILY_DS18S20;
}

/* Temperature in 1/16 C. A DS18S20 counts 0.5 C steps: drop the half bit and add the fraction
 * from COUNT_REMAIN / COUNT_PER_C (datasheet: T = TEMP_READ - 0.25 + (CPC - CR) / CPC). */
static int16_t raw_sixteenths(uint8_t family, const uint8_t sp[9])
{
    int16_t raw = (int16_t)(((uint16_t)sp[1] << 8U) | sp[0]);
    if (family != DS_FAMILY_DS18S20) {
        return raw;
    }
    uint8_t remain    = sp[6];
    uint8_t countPerC = sp[7];
    if (countPerC == 0U || remain > countPerC) {
        return (int16_t)(raw * 8);
    }
    int32_t frac = (int32_t)((16U * (uint32_t)(countPerC - remain)) / countPerC);
    return (int16_t)(((int32_t)raw & ~1) * 8 - 4 + frac);
}

void DsTable_Init(DsTable_t *p_t)
{
    memset(p_t, 0, sizeof(*p_t));
    p_t->needScan    = true;
    p_t->rescanGapMs = DS18B20_RESCAN_MIN_MS;
}

static int8_t find_rom(const DsTable_t *p_t, const uint8_t rom[8])
{
    for (uint8_t i = 0U; i < p_t->count; i++) {
        if (memcmp(p_t->slots[i].rom, rom, 8U) == 0) {
            return (int8_t)i;
        }
    }
    return -1;
}

static void slot_assign(DsSlot_t *p_s, const uint8_t rom[8])
{
    memcpy(p_s->rom, rom, 8U);
    p_s->ok         = false;
    p_s->seen85     = false;
    p_s->failStreak = 0U;
}

int8_t DsTable_ForRom(DsTable_t *p_t, const uint8_t rom[8])
{
    if (!DsFamilySupported(rom[0])) {
        return -1;
    }
    int8_t idx = find_rom(p_t, rom);
    if (idx < 0) {
        if (p_t->count >= DS18B20_MAX_SENSORS) {
            return -1;
        }
        idx = (int8_t)p_t->count++;
        memset(&p_t->slots[idx], 0, sizeof(p_t->slots[idx]));
        slot_assign(&p_t->slots[idx], rom);
    }
    p_t->slots[idx].pinned = true;
    return idx;
}

int8_t DsTable_ForIndex(DsTable_t *p_t, uint8_t busIndex)
{
    if (busIndex < p_t->count) {
        p_t->slots[busIndex].byIndex = true;
        return (int8_t)busIndex;
    }
    p_t->indexMiss = true;
    return -1;
}

static bool slot_failing(const DsSlot_t *p_s)
{
    return p_s->failStreak >= DS18B20_RESCAN_FAILS;
}

bool DsTable_RescanDue(DsTable_t *p_t, uint32_t nowMs)
{
    if (p_t->needScan) {
        return true;
    }
    bool unhealthy = p_t->indexMiss;
    for (uint8_t i = 0U; i < p_t->count && !unhealthy; i++) {
        const DsSlot_t *p_s = &p_t->slots[i];
        unhealthy = p_s->byIndex && !p_s->pinned && slot_failing(p_s);
    }
    if (!unhealthy) {
        p_t->rescanGapMs = DS18B20_RESCAN_MIN_MS;
        return false;
    }
    return (nowMs - p_t->lastScanMs) >= p_t->rescanGapMs;
}

void DsTable_ScanDone(DsTable_t *p_t, const uint8_t *p_roms, uint8_t n, uint32_t nowMs)
{
    bool found[DS18B20_MAX_SENSORS] = {false};
    bool isNew[DS18B20_MAX_SENSORS] = {false};
    if (n > DS18B20_MAX_SENSORS) {
        n = DS18B20_MAX_SENSORS;
    }

    /* Known sensors keep their slots. */
    for (uint8_t r = 0U; r < n; r++) {
        if (!DsFamilySupported(p_roms[r * 8U])) {
            continue;
        }
        int8_t idx = find_rom(p_t, &p_roms[r * 8U]);
        if (idx >= 0) {
            found[idx] = true;
        } else {
            isNew[r] = true;
        }
    }

    /* New sensors take the slot of a failing one the search didn't find, else a new slot. */
    for (uint8_t r = 0U; r < n; r++) {
        if (!isNew[r]) {
            continue;
        }
        const uint8_t *p_rom = &p_roms[r * 8U];
        int8_t target = -1;
        for (uint8_t i = 0U; i < p_t->count; i++) {
            const DsSlot_t *p_s = &p_t->slots[i];
            if (!found[i] && !p_s->pinned && slot_failing(p_s)) {
                target = (int8_t)i;
                break;
            }
        }
        if (target < 0) {
            if (p_t->count >= DS18B20_MAX_SENSORS) {
                continue;
            }
            target = (int8_t)p_t->count++;
            memset(&p_t->slots[target], 0, sizeof(p_t->slots[target]));
        }
        slot_assign(&p_t->slots[target], p_rom);
        found[target] = true;
    }

    if (p_t->needScan) {
        p_t->needScan = false;
    } else {
        uint32_t gap = p_t->rescanGapMs * 2U;
        p_t->rescanGapMs = (gap > DS18B20_RESCAN_MAX_MS) ? DS18B20_RESCAN_MAX_MS : gap;
    }
    p_t->indexMiss  = false;
    p_t->lastScanMs = nowMs;
}

DsReadResult_t DsTable_ApplyRead(DsTable_t *p_t, uint8_t slot, bool presence, const uint8_t sp[9])
{
    if (slot >= p_t->count) {
        return DS_READ_FAIL;
    }
    DsSlot_t *p_s = &p_t->slots[slot];

    bool allZero = true;
    for (uint8_t i = 0U; i < 9U; i++) {
        if (sp[i] != 0U) {
            allZero = false;
            break;
        }
    }
    if (!presence || allZero || DsCrc8(sp, 8U) != sp[8]) {
        p_s->ok     = false;
        p_s->seen85 = false;
        if (p_s->failStreak < 255U) {
            p_s->failStreak++;
        }
        return DS_READ_FAIL;
    }

    int16_t raw = raw_sixteenths(p_s->rom[0], sp);
    if (raw == DS18B20_RAW_POWER_ON && !p_s->seen85) {
        p_s->seen85 = true;
        return DS_READ_SKIP;
    }
    p_s->seen85     = (raw == DS18B20_RAW_POWER_ON);
    p_s->tempC      = (float)raw * 0.0625f;
    p_s->ok         = true;
    p_s->failStreak = 0U;
    return DS_READ_OK;
}
