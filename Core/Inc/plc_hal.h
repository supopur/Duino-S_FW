// STM32F407 hardware abstraction glue for MaraVM, MaraProt, USB CDC, and BL24C256A EEPROM.

#ifndef PLC_HAL_H
#define PLC_HAL_H

#ifdef __cplusplus
extern "C" {
#endif

#include "mara_prot.h"
#include "mara_vm.h"
#include <stdbool.h>
#include <stdint.h>

// Firmware version, reported by GET_INFO as (major << 16) | (minor << 8) | patch.
// Bump these for every release: MaraFlow compares them with the update server's version.
#define PLC_HAL_FW_VERSION_MAJOR 1
#define PLC_HAL_FW_VERSION_MINOR 1
#define PLC_HAL_FW_VERSION_PATCH 1
#define PLC_HAL_FW_VERSION       ((PLC_HAL_FW_VERSION_MAJOR << 16) | (PLC_HAL_FW_VERSION_MINOR << 8) | PLC_HAL_FW_VERSION_PATCH)
#define PLC_HAL_MODEL_ID         0x0407U   /* keep the tag in plc_hal.c in step */
#define PLC_HAL_CDC_RX_BUF_SIZE   1024U
#define PLC_HAL_RS485_RX_BUF_SIZE 1024U
#define PLC_HAL_EEPROM_HDR_ADDR     0x0000U
#define PLC_HAL_EEPROM_IMG_ADDR     0x0020U
#define PLC_HAL_EEPROM_RET_ADDR     0x7020U
#define PLC_HAL_EEPROM_RET_HDR_ADDR 0x7220U
#define PLC_HAL_EEPROM_MQTT_CFG_ADDR 0x7300U   /* PlcEepromMqttConfig_t, 204 B */
#define PLC_HAL_EEPROM_MQTT_MAP_ADDR 0x7400U   /* PlcEepromMqttMap_t, 1036 B (ends 0x780C) */
#define PLC_HAL_EEPROM_MBMAP_ADDR   0x7C00U
#define PLC_HAL_EEPROM_CFGX_ADDR    0x7E40U   /* PlcEepromUnitConfigExt_t, 40 B (ends 0x7E68) */
#define PLC_HAL_EEPROM_CFG_ADDR     0x7F80U
#define PLC_HAL_EEPROM_MAGIC        0x4D464C45U
#define PLC_HAL_EEPROM_CFG_MAGIC    0x55434647U
#define PLC_HAL_EEPROM_CFGX_MAGIC   0x55434658U
#define PLC_HAL_EEPROM_MBMAP_MAGIC  0x4D424D50U
#define PLC_HAL_EEPROM_RET_MAGIC    0x52455431U
#define PLC_HAL_EEPROM_MQTT_CFG_MAGIC 0x4D514346U
#define PLC_HAL_EEPROM_MQTT_MAP_MAGIC 0x4D514D50U

// Sync persisted USB/ETH connection mode from EEPROM on cold power-up (call right after MX_I2C1_Init).
void PLC_HAL_SyncCommModeFromEeprom(void);

// 1ms tick hook for software time-proportioning PWM (SOFTPWM) channels.
void PLC_HAL_SoftPwmTick1ms(void);

// 20 kHz hardware timer ISR hook (TIM5) for StepperCoil / StepperStepDir axes.
void PLC_HAL_MotionTimerIsr(void);

// Load persisted unit/network configuration from EEPROM (call before MX_LWIP_Init).
void PLC_HAL_LoadUnitConfig(void);

// Return pointer to active unit/network configuration.
const ProtUnitConfig_t *PLC_HAL_GetUnitConfig(void);

// Return pointer to active extended unit configuration (time zone, DST, DNS).
const ProtUnitConfigExt_t *PLC_HAL_GetUnitConfigExt(void);

// Initialize EEPROM, load any stored MFLW program, and initialize MaraVM + MaraProt.
bool PLC_HAL_Init(void);

// Push received USB CDC bytes into the lock-free RX ring buffer (called from ISR).
void PLC_HAL_CdcRxPush(const uint8_t *p_data, uint32_t lenBytes);

// Drain USB CDC RX ring buffer into MaraProt (called from FreeRTOS comm task).
void PLC_HAL_PollProtocol(void);

// Run one MaraProt frame received over HTTP; returns the response length written to p_resp
// (at least PROT_MAX_FRAME_BYTES, may alias p_req). Authorisation is the caller's job.
uint16_t PLC_HAL_HttpMara(const uint8_t *p_req, uint16_t reqLen, uint8_t *p_resp);

// Constant-time comparison against the unit password.
bool PLC_HAL_CheckPassword(const char *p_candidate);

// Constant-time comparison against the operator PIN (or admin password when no PIN is set).
bool PLC_HAL_CheckOperatorPin(const char *p_candidate);

// Verify X-Admin-Auth MAC against the active admin password in constant time.
bool PLC_HAL_VerifyAdminAuth(const uint8_t nonce[16], const char *p_method,
                             const char *p_path, const uint8_t bodySha256[32],
                             const uint8_t candMac[32]);

// Generate 32 bits from the hardware RNG (or tick fallback).
uint32_t PLC_HAL_RngNext(void);

// Hold the VM scan and make outputs safe around a CPU-stalling flash erase.
void PLC_HAL_FlashGuard(bool active);

// Fault path: switch DO, PWM, stepper and AO outputs off with register writes only (no HAL,
// no RTOS). Disables interrupts; for HardFault, Error_Handler, configASSERT and RTOS hooks.
void PLC_HAL_EmergencyOutputsOff(void);

// Step all active MaraVM threads according to a 5 ms base tick.
void PLC_HAL_StepVmTick(uint32_t tick5msCount);

// Step non-blocking background I/O (Modbus RTU Master DMA, I2C1 sensors, retentive EEPROM).
void PLC_HAL_StepCommIo(void);

// Return true if Duino - S is booted in Ethernet (LwIP TCP) mode, false for USB CDC mode.
bool PLC_HAL_IsEthMode(void);

// Reconfigure PLL for 168 MHz SYSCLK and exact 48 MHz USB OTG FS clock.
void PLC_HAL_ConfigClockUsb168MHz(void);

#ifdef __cplusplus
}
#endif

#endif // PLC_HAL_H
