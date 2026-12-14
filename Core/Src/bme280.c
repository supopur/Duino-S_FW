// Cached, polled driver for Bosch BME280/BMP280 I2C sensors (0x76, 0x77).

#include "bme280.h"
#include <string.h>

#define BME280_REG_DIG_T1     0x88U
#define BME280_REG_CHIP_ID    0xD0U
#define BME280_REG_RESET      0xE0U
#define BME280_REG_DIG_H2     0xE1U
#define BME280_REG_CTRL_HUM   0xF2U
#define BME280_REG_CTRL_MEAS  0xF4U
#define BME280_REG_CONFIG     0xF5U

#define BME280_CHIP_ID        0x60U
#define BMP280_CHIP_ID        0x58U

#define BME280_MODE_MASK      0x03U
#define BME280_MODE_NORMAL    0x03U
// Temperature and pressure read this until the first conversion after a power-on reset.
#define BME280_SKIPPED_PT     0x80000
// First conversion with x1 oversampling takes up to 9.3 ms; read it after this.
#define BME280_FIRST_READ_MS  20U
// ctrl_meas, config, a reserved byte, then the 8 data bytes (0xF7..0xFE): one burst from 0xF4.
#define BME280_READ_LEN       11U
#define BME280_READ_DATA_OFS  3U

typedef struct {
    uint16_t dig_T1;
    int16_t  dig_T2;
    int16_t  dig_T3;
    uint16_t dig_P1;
    int16_t  dig_P2;
    int16_t  dig_P3;
    int16_t  dig_P4;
    int16_t  dig_P5;
    int16_t  dig_P6;
    int16_t  dig_P7;
    int16_t  dig_P8;
    int16_t  dig_P9;
    uint8_t  dig_H1;
    int16_t  dig_H2;
    uint8_t  dig_H3;
    int16_t  dig_H4;
    int16_t  dig_H5;
    int8_t   dig_H6;
} Bme280Calib_t;

typedef struct {
    bool         active;
    bool         initialized;
    bool         hasHumidity;
    bool         ok;
    float        tempC;
    float        humPct;
    float        pressHpa;
    uint32_t     lastPollMs;
    uint32_t     lastRetryMs;
    Bme280Calib_t calib;
} Bme280Slot_t;

static Bme280Slot_t    g_bme280_slots[BME280_MAX_SENSORS];

static int8_t addr_to_idx(uint8_t addr7Bit)
{
    if (addr7Bit < BME280_BASE_ADDR_7BIT || addr7Bit > BME280_MAX_ADDR_7BIT) {
        return -1;
    }
    return (int8_t)(addr7Bit - BME280_BASE_ADDR_7BIT);
}

static uint16_t read_u16_le(const uint8_t *p)
{
    return (uint16_t)(((uint16_t)p[1] << 8U) | p[0]);
}

static int16_t read_s16_le(const uint8_t *p)
{
    return (int16_t)read_u16_le(p);
}

static int32_t raw_adc_P(const uint8_t *p_raw)
{
    return (int32_t)(((uint32_t)p_raw[0] << 12U) | ((uint32_t)p_raw[1] << 4U) | ((uint32_t)p_raw[2] >> 4U));
}

static int32_t raw_adc_T(const uint8_t *p_raw)
{
    return (int32_t)(((uint32_t)p_raw[3] << 12U) | ((uint32_t)p_raw[4] << 4U) | ((uint32_t)p_raw[5] >> 4U));
}

static int32_t raw_adc_H(const uint8_t *p_raw)
{
    return (int32_t)(((uint32_t)p_raw[6] << 8U) | (uint32_t)p_raw[7]);
}

static void compensate_raw(Bme280Slot_t *p_slot, const uint8_t *p_raw)
{
    int32_t adc_P = raw_adc_P(p_raw);
    int32_t adc_T = raw_adc_T(p_raw);
    int32_t adc_H = raw_adc_H(p_raw);

    const Bme280Calib_t *c = &p_slot->calib;

    // Temperature compensation (Bosch datasheet 4.2.3)
    int32_t var1 = ((((adc_T >> 3) - ((int32_t)c->dig_T1 << 1))) * ((int32_t)c->dig_T2)) >> 11;
    int32_t var2 = (((((adc_T >> 4) - ((int32_t)c->dig_T1)) * ((adc_T >> 4) - ((int32_t)c->dig_T1))) >> 12) * ((int32_t)c->dig_T3)) >> 14;
    int32_t t_fine = var1 + var2;
    int32_t T_x100 = (t_fine * 5 + 128) >> 8;
    p_slot->tempC = (float)T_x100 / 100.0f;

    // Pressure compensation (64-bit integer, Q24.8 Pa)
    int64_t p_v1 = (int64_t)t_fine - 128000;
    int64_t p_v2 = p_v1 * p_v1 * (int64_t)c->dig_P6;
    p_v2 = p_v2 + ((p_v1 * (int64_t)c->dig_P5) << 17);
    p_v2 = p_v2 + (((int64_t)c->dig_P4) << 35);
    p_v1 = ((p_v1 * p_v1 * (int64_t)c->dig_P3) >> 8) + ((p_v1 * (int64_t)c->dig_P2) << 12);
    p_v1 = (((((int64_t)1) << 47) + p_v1) * ((int64_t)c->dig_P1)) >> 33;
    if (p_v1 != 0) {
        int64_t p = 1048576 - adc_P;
        p = (((p << 31) - p_v2) * 3125) / p_v1;
        p_v1 = (((int64_t)c->dig_P9) * (p >> 13) * (p >> 13)) >> 25;
        p_v2 = (((int64_t)c->dig_P8) * p) >> 19;
        p = ((p + p_v1 + p_v2) >> 8) + (((int64_t)c->dig_P7) << 4);
        p_slot->pressHpa = (float)p / 25600.0f;
    }

    // Humidity compensation (Bosch datasheet 4.2.3)
    if (p_slot->hasHumidity) {
        int32_t v_x1 = t_fine - 76800;
        v_x1 = (((((adc_H << 14) - (((int32_t)c->dig_H4) << 20) - (((int32_t)c->dig_H5) * v_x1)) + 16384) >> 15) *
                (((((((v_x1 * ((int32_t)c->dig_H6)) >> 10) * (((v_x1 * ((int32_t)c->dig_H3)) >> 11) + 32768)) >> 10) + 2097152) *
                  ((int32_t)c->dig_H2) + 8192) >> 14));
        v_x1 = v_x1 - (((((v_x1 >> 15) * (v_x1 >> 15)) >> 7) * ((int32_t)c->dig_H1)) >> 4);
        if (v_x1 < 0) { v_x1 = 0; }
        if (v_x1 > 419430400) { v_x1 = 419430400; }
        p_slot->humPct = (float)(v_x1 >> 12) / 1024.0f;
    } else {
        p_slot->humPct = 0.0f;
    }
}

void BME280_ResetAll(void)
{
    memset(g_bme280_slots, 0, sizeof(g_bme280_slots));
}

bool BME280_EnsureInit(I2C_HandleTypeDef *p_hi2c, uint8_t addr7Bit)
{
    int8_t idx = addr_to_idx(addr7Bit);
    if (p_hi2c == NULL || idx < 0) {
        return false;
    }
    Bme280Slot_t *p_slot = &g_bme280_slots[idx];
    if (p_slot->initialized) {
        return p_slot->ok;
    }

    uint16_t addr8Bit = (uint16_t)(addr7Bit << 1U);
    uint8_t chipId = 0U;
    if (I2C_Lite_MemRead(p_hi2c, addr8Bit, BME280_REG_CHIP_ID, I2C_LITE_MEMADD_8BIT, &chipId, 1U, 10U) != HAL_OK) {
        p_slot->ok = false;
        return false;
    }
    if (chipId != BME280_CHIP_ID && chipId != BMP280_CHIP_ID) {
        p_slot->ok = false;
        return false;
    }
    p_slot->hasHumidity = (chipId == BME280_CHIP_ID);

    uint8_t c1[26] = {0};
    if (I2C_Lite_MemRead(p_hi2c, addr8Bit, BME280_REG_DIG_T1, I2C_LITE_MEMADD_8BIT, c1, 26U, 15U) != HAL_OK) {
        p_slot->ok = false;
        return false;
    }
    p_slot->calib.dig_T1 = read_u16_le(&c1[0]);
    p_slot->calib.dig_T2 = read_s16_le(&c1[2]);
    p_slot->calib.dig_T3 = read_s16_le(&c1[4]);
    p_slot->calib.dig_P1 = read_u16_le(&c1[6]);
    p_slot->calib.dig_P2 = read_s16_le(&c1[8]);
    p_slot->calib.dig_P3 = read_s16_le(&c1[10]);
    p_slot->calib.dig_P4 = read_s16_le(&c1[12]);
    p_slot->calib.dig_P5 = read_s16_le(&c1[14]);
    p_slot->calib.dig_P6 = read_s16_le(&c1[16]);
    p_slot->calib.dig_P7 = read_s16_le(&c1[18]);
    p_slot->calib.dig_P8 = read_s16_le(&c1[20]);
    p_slot->calib.dig_P9 = read_s16_le(&c1[22]);
    p_slot->calib.dig_H1 = c1[25];

    if (p_slot->hasHumidity) {
        uint8_t c2[7] = {0};
        if (I2C_Lite_MemRead(p_hi2c, addr8Bit, BME280_REG_DIG_H2, I2C_LITE_MEMADD_8BIT, c2, 7U, 15U) != HAL_OK) {
            p_slot->ok = false;
            return false;
        }
        p_slot->calib.dig_H2 = read_s16_le(&c2[0]);
        p_slot->calib.dig_H3 = c2[2];
        p_slot->calib.dig_H4 = (int16_t)(((int16_t)(int8_t)c2[3] << 4) | (c2[4] & 0x0F));
        p_slot->calib.dig_H5 = (int16_t)(((int16_t)(int8_t)c2[5] << 4) | ((c2[4] >> 4) & 0x0F));
        p_slot->calib.dig_H6 = (int8_t)c2[6];

        uint8_t ctrlHum = 0x01U; // osrs_h = x1
        I2C_Lite_MemWrite(p_hi2c, addr8Bit, BME280_REG_CTRL_HUM, I2C_LITE_MEMADD_8BIT, &ctrlHum, 1U, 10U);
    }

    uint8_t cfg = 0x20U;      // t_sb = 125ms, filter off
    uint8_t ctrlMeas = 0x27U; // osrs_t=x1, osrs_p=x1, normal mode
    I2C_Lite_MemWrite(p_hi2c, addr8Bit, BME280_REG_CONFIG, I2C_LITE_MEMADD_8BIT, &cfg, 1U, 10U);
    if (I2C_Lite_MemWrite(p_hi2c, addr8Bit, BME280_REG_CTRL_MEAS, I2C_LITE_MEMADD_8BIT, &ctrlMeas, 1U, 10U) != HAL_OK) {
        p_slot->ok = false;
        return false;
    }

    // Not ok until the first conversion has been read.
    p_slot->initialized = true;
    p_slot->lastPollMs  = HAL_GetTick() - BME280_POLL_PERIOD_MS + BME280_FIRST_READ_MS;
    p_slot->ok          = false;
    return true;
}

bool BME280_ReadCachedOrPoll(I2C_HandleTypeDef *p_hi2c, uint8_t addr7Bit, uint32_t nowMs,
                                 float *p_tempC, float *p_humPct, float *p_pressHpa, bool *p_ok)
{
    int8_t idx = addr_to_idx(addr7Bit);
    if (p_hi2c == NULL || idx < 0) {
        if (p_tempC != NULL)    { *p_tempC = 0.0f; }
        if (p_humPct != NULL)   { *p_humPct = 0.0f; }
        if (p_pressHpa != NULL) { *p_pressHpa = 0.0f; }
        if (p_ok != NULL)       { *p_ok = false; }
        return false;
    }

    Bme280Slot_t *p_slot = &g_bme280_slots[idx];
    if (!p_slot->initialized) {
        if ((nowMs - p_slot->lastRetryMs) >= 1000U) {
            p_slot->lastRetryMs = nowMs;
            BME280_EnsureInit(p_hi2c, addr7Bit);
        }
    } else if ((nowMs - p_slot->lastPollMs) >= BME280_POLL_PERIOD_MS) {
        uint16_t addr8Bit = (uint16_t)(addr7Bit << 1U);
        uint8_t  buf[BME280_READ_LEN];
        p_slot->lastPollMs = nowMs;
        if (I2C_Lite_MemRead(p_hi2c, addr8Bit, BME280_REG_CTRL_MEAS, I2C_LITE_MEMADD_8BIT,
                             buf, BME280_READ_LEN, 10U) != HAL_OK) {
            p_slot->ok = false;
        } else {
            const uint8_t *p_data = &buf[BME280_READ_DATA_OFS];
            bool skippedPT = (raw_adc_T(p_data) == BME280_SKIPPED_PT) && (raw_adc_P(p_data) == BME280_SKIPPED_PT);
            if ((buf[0] & BME280_MODE_MASK) != BME280_MODE_NORMAL) {
                // Back in sleep mode: the sensor reset after a hot-plug or brown-out. Set it
                // up again; ok stays false until a fresh reading.
                p_slot->ok          = false;
                p_slot->initialized = false;
                p_slot->lastRetryMs = nowMs;
                BME280_EnsureInit(p_hi2c, addr7Bit);
            } else if (skippedPT) {
                p_slot->ok = false;    // no conversion finished yet
            } else {
                compensate_raw(p_slot, p_data);
                p_slot->ok = true;
            }
        }
    }

    if (p_tempC != NULL)    { *p_tempC = p_slot->tempC; }
    if (p_humPct != NULL)   { *p_humPct = p_slot->humPct; }
    if (p_pressHpa != NULL) { *p_pressHpa = p_slot->pressHpa; }
    if (p_ok != NULL)       { *p_ok = p_slot->ok; }
    return p_slot->ok;
}

bool BME280_GetCached(uint8_t addr7Bit, float *p_tempC, float *p_humPct, float *p_pressHpa, bool *p_ok)
{
    int8_t idx = addr_to_idx(addr7Bit);
    if (idx < 0) {
        if (p_tempC != NULL)    { *p_tempC = 0.0f; }
        if (p_humPct != NULL)   { *p_humPct = 0.0f; }
        if (p_pressHpa != NULL) { *p_pressHpa = 0.0f; }
        if (p_ok != NULL)       { *p_ok = false; }
        return false;
    }
    Bme280Slot_t *p_slot = &g_bme280_slots[idx];
    p_slot->active = true;
    if (p_tempC != NULL)    { *p_tempC = p_slot->tempC; }
    if (p_humPct != NULL)   { *p_humPct = p_slot->humPct; }
    if (p_pressHpa != NULL) { *p_pressHpa = p_slot->pressHpa; }
    if (p_ok != NULL)       { *p_ok = p_slot->ok; }
    return p_slot->ok;
}

void BME280_PollAll(I2C_HandleTypeDef *p_hi2c, uint32_t nowMs)
{
    if (p_hi2c == NULL) {
        return;
    }
    for (uint8_t i = 0U; i < BME280_MAX_SENSORS; i++) {
        if (g_bme280_slots[i].active) {
            BME280_ReadCachedOrPoll(p_hi2c, (uint8_t)(BME280_BASE_ADDR_7BIT + i), nowMs, NULL, NULL, NULL, NULL);
        }
    }
}

