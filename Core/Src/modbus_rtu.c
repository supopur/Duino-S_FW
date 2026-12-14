// Modbus RTU timing and request checks (pure logic, see modbus_rtu.h).

#include "modbus_rtu.h"
#include <stddef.h>

#define MB_RTU_FAST_BAUD     19200U
#define MB_RTU_T15_FAST_US   750U
#define MB_RTU_T35_FAST_US   1750U
#define MB_RTU_TIMER_BITS    11U   /* spec character for t1.5 / t3.5 */
#define MB_RTU_WIRE_BITS     10U   /* 8N1 as sent by this firmware */

static uint32_t div_round_up(uint32_t num, uint32_t den)
{
    return (num + den - 1U) / den;
}

uint32_t MbRtu_T35Us(uint32_t baud)
{
    if (baud == 0U || baud > MB_RTU_FAST_BAUD) {
        return MB_RTU_T35_FAST_US;
    }
    return div_round_up(35U * MB_RTU_TIMER_BITS * 100000U, baud);
}

uint32_t MbRtu_FrameEndUs(uint32_t baud)
{
    if (baud == 0U) {
        return MB_RTU_T35_FAST_US;
    }
    uint32_t charUs = div_round_up(MB_RTU_WIRE_BITS * 1000000U, baud);
    uint32_t t15Us  = (baud > MB_RTU_FAST_BAUD) ? MB_RTU_T15_FAST_US
                                                : div_round_up(15U * MB_RTU_TIMER_BITS * 100000U, baud);
    return charUs + t15Us;
}

uint32_t MbRtu_WireMs(uint32_t chars, uint32_t baud)
{
    if (baud == 0U) {
        return 0U;
    }
    return div_round_up(chars * MB_RTU_WIRE_BITS * 1000U, baud);
}

uint8_t MbRtu_CheckWriteMultiple(const uint8_t *p_frame, uint16_t frameLen, uint16_t maxQty)
{
    /* slave, fc, addr(2), qty(2), byteCount, data..., crc(2) */
    if (p_frame == NULL || frameLen < 9U) {
        return 0x03U;
    }
    uint16_t qty = (uint16_t)(((uint16_t)p_frame[4] << 8U) | p_frame[5]);
    if (qty < 1U || qty > maxQty) {
        return 0x02U;
    }
    uint16_t need = (p_frame[1] == 0x0FU) ? (uint16_t)((qty + 7U) / 8U) : (uint16_t)(qty * 2U);
    if (p_frame[6] != need || frameLen != (uint16_t)(9U + need)) {
        return 0x03U;
    }
    return 0U;
}
