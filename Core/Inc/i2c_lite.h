// Small polled I2C master for the STM32F4 I2C (v1) peripheral.
//
// Replaces the HAL's blocking/IT/DMA transfer functions (~6 KB) for the PLC's I2C1 users:
// the BL24C256A EEPROM and the TMP75/BME280/SHT40 sensors. HAL_I2C_Init/DeInit still
// configure the peripheral. Callers serialise bus access (plc_hal's EEPROM mutex).
// Never call from an ISR. timeout_ms applies to each wait for a byte or bus event, not to
// the whole transfer.

#ifndef I2C_LITE_H
#define I2C_LITE_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx_hal.h"
#include <stdint.h>

#define I2C_LITE_MEMADD_8BIT   1U
#define I2C_LITE_MEMADD_16BIT  2U

// Writes memAddr (1 or 2 bytes, MSB first) followed by lenBytes of data, then STOP.
HAL_StatusTypeDef I2C_Lite_MemWrite(I2C_HandleTypeDef *p_hi2c, uint16_t addr8Bit, uint16_t memAddr,
                                    uint8_t memAddrSize, const uint8_t *p_data, uint16_t lenBytes,
                                    uint32_t timeout_ms);

// Writes memAddr, repeated START, reads lenBytes (>= 1), then STOP.
HAL_StatusTypeDef I2C_Lite_MemRead(I2C_HandleTypeDef *p_hi2c, uint16_t addr8Bit, uint16_t memAddr,
                                   uint8_t memAddrSize, uint8_t *p_buf, uint16_t lenBytes,
                                   uint32_t timeout_ms);

// Plain write of lenBytes, then STOP.
HAL_StatusTypeDef I2C_Lite_Transmit(I2C_HandleTypeDef *p_hi2c, uint16_t addr8Bit,
                                    const uint8_t *p_data, uint16_t lenBytes, uint32_t timeout_ms);

// Plain read of lenBytes (>= 1), then STOP.
HAL_StatusTypeDef I2C_Lite_Receive(I2C_HandleTypeDef *p_hi2c, uint16_t addr8Bit,
                                   uint8_t *p_buf, uint16_t lenBytes, uint32_t timeout_ms);

// HAL_OK if the device ACKs its address (one attempt).
HAL_StatusTypeDef I2C_Lite_IsDeviceReady(I2C_HandleTypeDef *p_hi2c, uint16_t addr8Bit, uint32_t timeout_ms);

// Operations in a row that ended with the bus stuck (BUSY, timeout, bus error, lost
// arbitration). A NACK does not count; any completed transfer resets it. The owner of the
// bus runs a bus recovery when this climbs.
uint8_t I2C_Lite_BusFaults(void);
void    I2C_Lite_ClearBusFaults(void);

#ifdef __cplusplus
}
#endif

#endif // I2C_LITE_H
