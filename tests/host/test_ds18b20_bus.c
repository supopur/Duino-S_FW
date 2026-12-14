/* Host tests for the DS18B20 bus bookkeeping (Core/Src/ds18b20_bus.c). */
#include "ds18b20_bus.h"
#include "test.h"
#include <math.h>
#include <string.h>

/* ------------------------------------------------------------------ helpers */

static void make_rom(uint8_t rom[8], uint8_t serial)
{
    memset(rom, 0, 8);
    rom[0] = 0x28;
    rom[1] = serial;
    rom[7] = DsCrc8(rom, 7);
}

/* Scratchpad for a raw temperature, with a valid CRC. */
static void make_sp(uint8_t sp[9], int16_t raw)
{
    memset(sp, 0, 9);
    sp[0] = (uint8_t)(raw & 0xFF);
    sp[1] = (uint8_t)((uint16_t)raw >> 8);
    sp[2] = 0x4B; sp[3] = 0x46; sp[4] = 0x7F; sp[5] = 0xFF; sp[6] = 0x0C; sp[7] = 0x10;
    sp[8] = DsCrc8(sp, 8);
}

static int16_t raw_of(float c) { return (int16_t)lroundf(c * 16.0f); }

/* A scan that found the sensors with the given serials. */
static void scan(DsTable_t *t, const uint8_t *serials, uint8_t n, uint32_t now)
{
    uint8_t roms[16 * 8];
    for (uint8_t i = 0; i < n; i++) { make_rom(&roms[i * 8], serials[i]); }
    DsTable_ScanDone(t, roms, n, now);
}

static void read_ok(DsTable_t *t, uint8_t slot, float c)
{
    uint8_t sp[9];
    make_sp(sp, raw_of(c));
    DsTable_ApplyRead(t, slot, true, sp);
}

static void read_fail(DsTable_t *t, uint8_t slot)
{
    uint8_t sp[9];
    memset(sp, 0xFF, 9);
    DsTable_ApplyRead(t, slot, true, sp);
}

static uint8_t serial_at(const DsTable_t *t, uint8_t slot) { return t->slots[slot].rom[1]; }

/* ------------------------------------------------------------------ tests */

static void test_first_use_scans_immediately(void)
{
    DsTable_t t;
    DsTable_Init(&t);
    CHECK(DsTable_RescanDue(&t, 0));
    scan(&t, (const uint8_t[]){1, 2}, 2, 0);
    CHECK_EQ(t.count, 2);
    CHECK(!DsTable_RescanDue(&t, 100000));
    CHECK_EQ(DsTable_ForIndex(&t, 1), 1);
}

static void test_sensor_absent_at_boot_is_found_later(void)
{
    DsTable_t t;
    DsTable_Init(&t);
    scan(&t, NULL, 0, 0);                      /* nothing on the bus at boot */
    CHECK_EQ(DsTable_ForIndex(&t, 0), -1);
    CHECK(!DsTable_RescanDue(&t, 1000));       /* backs off */
    CHECK(DsTable_RescanDue(&t, DS18B20_RESCAN_MIN_MS));
    scan(&t, (const uint8_t[]){7}, 1, DS18B20_RESCAN_MIN_MS);
    CHECK_EQ(DsTable_ForIndex(&t, 0), 0);
    CHECK_EQ(serial_at(&t, 0), 7);
}

static void test_failed_read_keeps_last_value(void)
{
    DsTable_t t;
    DsTable_Init(&t);
    scan(&t, (const uint8_t[]){1}, 1, 0);
    read_ok(&t, 0, 21.5f);
    CHECK(t.slots[0].ok);
    read_fail(&t, 0);
    CHECK(!t.slots[0].ok);
    CHECK(t.slots[0].tempC == 21.5f);
    read_ok(&t, 0, 22.0f);                     /* same sensor answers again: no search needed */
    CHECK(t.slots[0].ok);
    CHECK(t.slots[0].tempC == 22.0f);
    CHECK_EQ(t.slots[0].failStreak, 0);
}

static void test_no_presence_fails(void)
{
    DsTable_t t;
    DsTable_Init(&t);
    scan(&t, (const uint8_t[]){1}, 1, 0);
    uint8_t sp[9];
    make_sp(sp, raw_of(20.0f));
    CHECK_EQ(DsTable_ApplyRead(&t, 0, false, sp), DS_READ_FAIL);
    CHECK(!t.slots[0].ok);
}

static void test_shorted_bus_all_zero_fails(void)
{
    DsTable_t t;
    DsTable_Init(&t);
    scan(&t, (const uint8_t[]){1}, 1, 0);
    uint8_t sp[9] = {0};
    CHECK_EQ(DsCrc8(sp, 8), 0);                /* why it needs its own check */
    CHECK_EQ(DsTable_ApplyRead(&t, 0, true, sp), DS_READ_FAIL);
    CHECK(!t.slots[0].ok);
}

static void test_real_zero_degrees_is_ok(void)
{
    DsTable_t t;
    DsTable_Init(&t);
    scan(&t, (const uint8_t[]){1}, 1, 0);
    uint8_t sp[9];
    make_sp(sp, 0);
    CHECK_EQ(DsTable_ApplyRead(&t, 0, true, sp), DS_READ_OK);
    CHECK(t.slots[0].ok);
    CHECK(t.slots[0].tempC == 0.0f);
}

static void test_power_on_85_needs_two_reads(void)
{
    DsTable_t t;
    DsTable_Init(&t);
    scan(&t, (const uint8_t[]){1}, 1, 0);
    read_ok(&t, 0, 20.0f);
    uint8_t sp[9];
    make_sp(sp, DS18B20_RAW_POWER_ON);
    CHECK_EQ(DsTable_ApplyRead(&t, 0, true, sp), DS_READ_SKIP);
    CHECK(t.slots[0].tempC == 20.0f);
    read_ok(&t, 0, 20.1f);                     /* glitch gone */
    CHECK(fabsf(t.slots[0].tempC - 20.125f) < 0.07f);
    /* a real 85 C: accepted on the second read, then every read */
    CHECK_EQ(DsTable_ApplyRead(&t, 0, true, sp), DS_READ_SKIP);
    CHECK_EQ(DsTable_ApplyRead(&t, 0, true, sp), DS_READ_OK);
    CHECK(t.slots[0].tempC == 85.0f);
    CHECK_EQ(DsTable_ApplyRead(&t, 0, true, sp), DS_READ_OK);
    /* reconnect: a failed read resets it */
    read_fail(&t, 0);
    CHECK_EQ(DsTable_ApplyRead(&t, 0, true, sp), DS_READ_SKIP);
}

static void test_unplugged_sensor_keeps_slot_others_dont_shift(void)
{
    DsTable_t t;
    DsTable_Init(&t);
    scan(&t, (const uint8_t[]){1, 2, 3}, 3, 0);
    for (uint8_t i = 0; i < 3; i++) { CHECK_EQ(DsTable_ForIndex(&t, i), i); }
    for (int k = 0; k < (int)DS18B20_RESCAN_FAILS; k++) { read_fail(&t, 1); }
    CHECK(DsTable_RescanDue(&t, 10000));
    scan(&t, (const uint8_t[]){1, 3}, 2, 10000);
    CHECK_EQ(t.count, 3);
    CHECK_EQ(serial_at(&t, 1), 2);             /* still waits for its own sensor */
    CHECK_EQ(serial_at(&t, 2), 3);             /* AUTO:2 doesn't move to another sensor */
}

static void test_replaced_sensor_takes_failing_slot(void)
{
    DsTable_t t;
    DsTable_Init(&t);
    scan(&t, (const uint8_t[]){1, 2, 3}, 3, 0);
    for (uint8_t i = 0; i < 3; i++) { DsTable_ForIndex(&t, i); read_ok(&t, i, 20.0f); }
    for (int k = 0; k < (int)DS18B20_RESCAN_FAILS; k++) { read_fail(&t, 1); }
    CHECK(DsTable_RescanDue(&t, 10000));
    scan(&t, (const uint8_t[]){1, 3, 9}, 3, 10000);
    CHECK_EQ(t.count, 3);
    CHECK_EQ(serial_at(&t, 1), 9);
    CHECK(!t.slots[1].ok);                     /* until its first read */
    CHECK_EQ(t.slots[1].failStreak, 0);
    CHECK(!DsTable_RescanDue(&t, 100000));     /* healthy again */
}

static void test_new_sensor_does_not_steal_healthy_slot(void)
{
    DsTable_t t;
    DsTable_Init(&t);
    scan(&t, (const uint8_t[]){1, 2}, 2, 0);
    read_ok(&t, 0, 20.0f);
    read_ok(&t, 1, 20.0f);
    /* a partial search missed sensor 2 but found a new one */
    t.indexMiss = true;
    scan(&t, (const uint8_t[]){1, 5}, 2, 10000);
    CHECK_EQ(t.count, 3);
    CHECK_EQ(serial_at(&t, 1), 2);
    CHECK_EQ(serial_at(&t, 2), 5);
}

static void test_known_rom_late_in_scan_not_replaced(void)
{
    DsTable_t t;
    DsTable_Init(&t);
    scan(&t, (const uint8_t[]){1, 2}, 2, 0);
    for (int k = 0; k < (int)DS18B20_RESCAN_FAILS; k++) { read_fail(&t, 1); }
    /* new sensor listed before the failing-but-present one */
    scan(&t, (const uint8_t[]){4, 2, 1}, 3, 10000);
    CHECK_EQ(serial_at(&t, 0), 1);
    CHECK_EQ(serial_at(&t, 1), 2);
    CHECK_EQ(serial_at(&t, 2), 4);
}

static void test_pinned_rom_never_reassigned(void)
{
    DsTable_t t;
    DsTable_Init(&t);
    scan(&t, NULL, 0, 0);
    uint8_t rom[8];
    make_rom(rom, 3);
    CHECK_EQ(DsTable_ForRom(&t, rom), 0);      /* registered though not found */
    for (int k = 0; k < 10; k++) { read_fail(&t, 0); }
    CHECK(!DsTable_RescanDue(&t, 100000));     /* ROM-addressed: Match ROM polls it anyway */
    t.indexMiss = true;
    scan(&t, (const uint8_t[]){8}, 1, 100000);
    CHECK_EQ(serial_at(&t, 0), 3);
    CHECK_EQ(serial_at(&t, 1), 8);
    CHECK_EQ(DsTable_ForRom(&t, rom), 0);
}

static void test_rescan_backoff_and_reset(void)
{
    DsTable_t t;
    DsTable_Init(&t);
    scan(&t, (const uint8_t[]){1}, 1, 0);
    DsTable_ForIndex(&t, 0);
    for (int k = 0; k < (int)DS18B20_RESCAN_FAILS; k++) { read_fail(&t, 0); }
    uint32_t now = 0, gaps[6];
    for (int i = 0; i < 6; i++) {
        uint32_t start = now;
        while (!DsTable_RescanDue(&t, now)) { now += 100; }
        gaps[i] = now - start;
        scan(&t, NULL, 0, now);                /* sensor still gone */
    }
    CHECK_EQ(gaps[1], 10000);
    CHECK_EQ(gaps[2], 20000);
    CHECK_EQ(gaps[3], 40000);
    CHECK_EQ(gaps[4], DS18B20_RESCAN_MAX_MS);
    CHECK_EQ(gaps[5], DS18B20_RESCAN_MAX_MS);
    read_ok(&t, 0, 20.0f);                     /* back */
    CHECK(!DsTable_RescanDue(&t, now + 1000000));
    CHECK_EQ(t.rescanGapMs, DS18B20_RESCAN_MIN_MS);
}

static void test_tick_wraparound(void)
{
    DsTable_t t;
    DsTable_Init(&t);
    scan(&t, NULL, 0, 0xFFFFF000u);
    DsTable_ForIndex(&t, 0);
    CHECK(!DsTable_RescanDue(&t, 0xFFFFFF00u));
    CHECK(DsTable_RescanDue(&t, 0xFFFFF000u + DS18B20_RESCAN_MIN_MS));
}

static void test_table_full(void)
{
    DsTable_t t;
    DsTable_Init(&t);
    uint8_t s[DS18B20_MAX_SENSORS];
    for (uint8_t i = 0; i < DS18B20_MAX_SENSORS; i++) { s[i] = (uint8_t)(i + 1); }
    scan(&t, s, DS18B20_MAX_SENSORS, 0);
    CHECK_EQ(t.count, DS18B20_MAX_SENSORS);
    uint8_t rom[8];
    make_rom(rom, 99);
    CHECK_EQ(DsTable_ForRom(&t, rom), -1);
    scan(&t, (const uint8_t[]){1, 2, 3, 4, 5, 6, 7, 8, 99}, 9, 10000);
    CHECK_EQ(t.count, DS18B20_MAX_SENSORS);
}

int main(void)
{
    RUN(test_first_use_scans_immediately);
    RUN(test_sensor_absent_at_boot_is_found_later);
    RUN(test_failed_read_keeps_last_value);
    RUN(test_no_presence_fails);
    RUN(test_shorted_bus_all_zero_fails);
    RUN(test_real_zero_degrees_is_ok);
    RUN(test_power_on_85_needs_two_reads);
    RUN(test_unplugged_sensor_keeps_slot_others_dont_shift);
    RUN(test_replaced_sensor_takes_failing_slot);
    RUN(test_new_sensor_does_not_steal_healthy_slot);
    RUN(test_known_rom_late_in_scan_not_replaced);
    RUN(test_pinned_rom_never_reassigned);
    RUN(test_rescan_backoff_and_reset);
    RUN(test_tick_wraparound);
    RUN(test_table_full);
    return TEST_EXIT();
}
