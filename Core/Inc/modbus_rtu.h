/**
 * Modbus RTU timing and request checks shared by the RS485 master and slave.
 *
 * Timing follows the Modbus over serial line spec: a character is 11 bits for the t1.5 / t3.5
 * timers, and above 19200 baud the timers are fixed at 750 us and 1750 us. The firmware sends
 * 8N1, so a character on the wire takes 10 bits.
 *
 * Pure logic, no HAL. Host tests: tests/host/test_modbus_rtu.c.
 */
#ifndef MODBUS_RTU_H
#define MODBUS_RTU_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* Largest RTU frame (ADU) the spec allows. */
#define MB_RTU_MAX_ADU_BYTES 256U

/* Inter-frame gap t3.5 in microseconds. */
uint32_t MbRtu_T35Us(uint32_t baud);

/*
 * Silence after the last received byte that ends a frame, in microseconds. The slave sees a byte
 * only when it has been fully received, so mid-frame the time since the last byte is one character
 * plus the inter-character gap (at most t1.5), and before the next frame it is at least one
 * character plus t3.5. This returns one character plus t1.5: the shortest silence that never splits
 * a frame, leaving the most room before the next frame starts.
 */
uint32_t MbRtu_FrameEndUs(uint32_t baud);

/* Time in milliseconds (rounded up) to send the given number of characters. */
uint32_t MbRtu_WireMs(uint32_t chars, uint32_t baud);

/*
 * Checks an FC15 (write multiple coils) or FC16 (write multiple registers) request frame,
 * CRC included: quantity 1..maxQty, byte count matching the quantity, and the frame length
 * matching the byte count. Returns 0 when valid, else the Modbus exception code to send
 * (02 for a quantity out of range, as for the read functions; 03 for a byte count or length mismatch).
 */
uint8_t MbRtu_CheckWriteMultiple(const uint8_t *p_frame, uint16_t frameLen, uint16_t maxQty);

#ifdef __cplusplus
}
#endif

#endif /* MODBUS_RTU_H */
