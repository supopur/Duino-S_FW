/**
 * DS18B20 bus bookkeeping: which sensors a 1-Wire bus has, their last readings, and when to
 * search the bus again.
 *
 * A block addresses a sensor either by its ROM code or by index ("AUTO:n", the n-th sensor the
 * bus search found). The search runs when a bus is first used, and again whenever it looks
 * unhealthy: an AUTO:n block asks for an index the table doesn't have, or a sensor read by index
 * has failed DS18B20_RESCAN_FAILS reads in a row. Repeated searches back off from
 * DS18B20_RESCAN_MIN_MS to DS18B20_RESCAN_MAX_MS, because a search blocks the caller (about
 * 15 ms per sensor on the bus).
 *
 * Index slots are sticky. A sensor that drops out keeps its slot, so the other AUTO:n blocks
 * don't shift to the wrong sensor, and it reads again as soon as it answers its ROM code. A
 * search that finds a new ROM gives it the slot of a failing sensor the search didn't find (a
 * replaced sensor), otherwise a new slot. Slots claimed by a ROM-addressed block are never
 * handed to another sensor.
 *
 * A failed read keeps the last temperature and clears ok. A scratchpad that is all zeros (bus
 * shorted to ground: it passes the CRC) is a failed read. The power-on value 85.0 C is accepted
 * only when two reads in a row return it, since a sensor that just got power returns it before
 * its first conversion.
 *
 * Only temperature sensors are used: DS18B20 (family 0x28), DS1822 (0x22), same format, and
 * DS18S20 (0x10), whose 0.5 C reading is refined with COUNT_REMAIN. Other 1-Wire devices on
 * the bus are skipped.
 *
 * Pure logic, no HAL. Host tests: tests/host/test_ds18b20_bus.c.
 */
#ifndef DS18B20_BUS_H
#define DS18B20_BUS_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>

#define DS18B20_MAX_SENSORS     8U
#define DS18B20_RESCAN_FAILS    3U
#define DS18B20_RESCAN_MIN_MS   5000U
#define DS18B20_RESCAN_MAX_MS   60000U
#define DS18B20_RAW_POWER_ON    0x0550   /* 85.0 C */

#define DS_FAMILY_DS18S20       0x10U
#define DS_FAMILY_DS1822        0x22U
#define DS_FAMILY_DS18B20       0x28U

typedef struct {
    uint8_t rom[8];
    float   tempC;
    bool    ok;
    bool    pinned;      /* claimed by a ROM-addressed block: never given to another sensor */
    bool    byIndex;     /* read by an AUTO:n block: its failures trigger a bus search */
    bool    seen85;      /* the previous read returned the power-on value */
    uint8_t failStreak;  /* failed reads in a row */
} DsSlot_t;

typedef struct {
    DsSlot_t slots[DS18B20_MAX_SENSORS];
    uint8_t  count;
    bool     needScan;     /* never searched yet */
    bool     indexMiss;    /* an AUTO:n block asked for an index beyond count */
    uint32_t lastScanMs;
    uint32_t rescanGapMs;
} DsTable_t;

typedef enum {
    DS_READ_OK = 0,
    DS_READ_FAIL,
    DS_READ_SKIP       /* first power-on value: reading not used, state unchanged */
} DsReadResult_t;

uint8_t DsCrc8(const uint8_t *p_data, uint8_t len);

/* True for the temperature sensor families this driver reads (first ROM byte). */
bool DsFamilySupported(uint8_t family);

void DsTable_Init(DsTable_t *p_t);

/* Slot of a ROM-addressed sensor, registering (and pinning) it when it isn't known.
 * -1: table full, or not a supported sensor family. */
int8_t DsTable_ForRom(DsTable_t *p_t, const uint8_t rom[8]);

/* Slot of the busIndex-th sensor, or -1 (and a search is requested) when there is none. */
int8_t DsTable_ForIndex(DsTable_t *p_t, uint8_t busIndex);

/* True when the bus should be searched now. */
bool DsTable_RescanDue(DsTable_t *p_t, uint32_t nowMs);

/* Merge the ROM codes a search found (p_roms: n * 8 bytes). Unsupported families are skipped. */
void DsTable_ScanDone(DsTable_t *p_t, const uint8_t *p_roms, uint8_t n, uint32_t nowMs);

/* Apply the result of a Read Scratchpad: presence pulse seen and the 9 bytes read. */
DsReadResult_t DsTable_ApplyRead(DsTable_t *p_t, uint8_t slot, bool presence, const uint8_t sp[9]);

#ifdef __cplusplus
}
#endif

#endif /* DS18B20_BUS_H */
