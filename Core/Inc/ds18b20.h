// Non-blocking TIM7-ISR 1-Wire driver for addressable DS18B20 temperature sensors.
// Supports several 1-Wire buses (one per DIO pin), 64-bit ROM Search, Match ROM and
// Dallas CRC-8. Sensor bookkeeping and bus re-search: ds18b20_bus.h.

#ifndef DS18B20_H
#define DS18B20_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx_hal.h"
#include "ds18b20_bus.h"
#include <stdbool.h>
#include <stdint.h>

#define DS18B20_MAX_BUSES        4U
#define DS18B20_CONV_WAIT_MS     760U

// Reset DS18B20 bus state (called on PLC_HAL_Init / VM program reload, after HW_TIM7_DeInit).
void DS18B20_ResetAll(void);

// Perform a 1-Wire Search ROM (0xF0) scan on the given GPIO port/pin, for the IDE's bus scan.
// Waits (up to ~0.5 s) for a running transaction or search to finish. Writes 8 bytes per ROM
// to p_outRoms8 and returns the number of sensors found (up to maxSensors).
uint8_t DS18B20_ScanBus(GPIO_TypeDef *p_port, uint16_t pin, uint8_t *p_outRoms8, uint8_t maxSensors);

// Advance the bus's non-blocking conversion/read state machine and return the cached reading.
// If rom64 == 0, uses busIndex (0..7). If rom64 != 0, matches that 64-bit ROM (little-endian).
// A failed read leaves *p_tempC at the last good value and sets *p_ok false.
bool DS18B20_PollAndRead(GPIO_TypeDef *p_port, uint16_t pin,
                         uint64_t rom64, uint8_t busIndex,
                         uint32_t nowMs, float *p_tempC, bool *p_ok);

#ifdef __cplusplus
}
#endif

#endif // DS18B20_H
