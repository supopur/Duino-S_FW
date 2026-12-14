// Small polled I2C master for the STM32F4 I2C (v1) peripheral (see i2c_lite.h).
//
// Receive sequences follow RM0090 "Master receiver" (method for N=1, N=2 and N>2 bytes).
// The steps between clearing ADDR / reading DR and setting ACK/STOP must not be delayed
// by interrupts (errata ES0182 2.4.x), so those few register accesses run with IRQs off.

#include "i2c_lite.h"
#include <stdbool.h>

typedef struct {
    I2C_TypeDef *p_i2c;
    uint32_t     timeout_ms;   // per wait, so a preempted task does not fail a healthy transfer
} I2cOp_t;

// Consecutive operations that ended in a stuck bus (BUSY, timeout, bus error, lost arbitration).
static volatile uint8_t g_i2c_lite_busFaults = 0U;

static void note_bus_fault(void)
{
    if (g_i2c_lite_busFaults < 255U) {
        g_i2c_lite_busFaults++;
    }
}

static bool wait_expired(const I2cOp_t *p_op, uint32_t startMs)
{
    return (HAL_GetTick() - startMs) > p_op->timeout_ms;
}

// Abandon a transfer. ACK is cleared first so a read NACKs the byte in flight and the slave
// releases SDA; otherwise it can hold SDA low and the STOP never happens. Bytes still
// arriving are drained (that also ends a clock stretch) so the next transfer starts clean.
static HAL_StatusTypeDef op_fail(const I2cOp_t *p_op, HAL_StatusTypeDef status)
{
    I2C_TypeDef *p_i2c = p_op->p_i2c;
    p_i2c->CR1 &= ~I2C_CR1_ACK;
    p_i2c->CR1 |= I2C_CR1_STOP;
    uint32_t startMs = HAL_GetTick();
    bool expired = false;
    while (!expired) {
        expired = wait_expired(p_op, startMs);
        if ((p_i2c->SR1 & I2C_SR1_RXNE) != 0U) {
            (void)p_i2c->DR;
        }
        if ((p_i2c->CR1 & I2C_CR1_STOP) == 0U) {
            break;
        }
    }
    if ((p_i2c->SR1 & I2C_SR1_RXNE) != 0U) {
        (void)p_i2c->DR;
    }
    p_i2c->SR1 &= ~(I2C_SR1_AF | I2C_SR1_BERR | I2C_SR1_ARLO | I2C_SR1_OVR);
    p_i2c->CR1 &= ~I2C_CR1_POS;
    return status;
}

// Wait until all bits of mask are set in SR1. A NACK, bus error or lost arbitration fails.
// The flag is checked once more after the timeout, so a wait preempted past it still succeeds.
static HAL_StatusTypeDef wait_sr1(const I2cOp_t *p_op, uint32_t mask)
{
    uint32_t startMs = HAL_GetTick();
    for (;;) {
        bool expired = wait_expired(p_op, startMs);
        uint32_t sr1 = p_op->p_i2c->SR1;
        if ((sr1 & mask) == mask) {
            return HAL_OK;
        }
        if ((sr1 & (I2C_SR1_BERR | I2C_SR1_ARLO)) != 0U) {
            note_bus_fault();
            return op_fail(p_op, HAL_ERROR);
        }
        if ((sr1 & I2C_SR1_AF) != 0U) {
            return op_fail(p_op, HAL_ERROR);    // NACK: the bus itself works
        }
        if (expired) {
            note_bus_fault();
            return op_fail(p_op, HAL_TIMEOUT);
        }
    }
}

static void clear_addr(I2C_TypeDef *p_i2c)
{
    (void)p_i2c->SR1;
    (void)p_i2c->SR2;
}

// START (or repeated START) and the address byte. On HAL_OK, ADDR is set and NOT yet cleared.
static HAL_StatusTypeDef send_start_addr(const I2cOp_t *p_op, uint8_t addrByte, bool repeated)
{
    I2C_TypeDef *p_i2c = p_op->p_i2c;
    if (!repeated) {
        uint32_t startMs = HAL_GetTick();
        for (;;) {
            bool expired = wait_expired(p_op, startMs);
            if ((p_i2c->SR2 & I2C_SR2_BUSY) == 0U) {
                break;
            }
            if (expired) {
                note_bus_fault();
                return HAL_BUSY;
            }
        }
    }
    p_i2c->CR1 &= ~I2C_CR1_POS;
    p_i2c->CR1 |= I2C_CR1_START;
    HAL_StatusTypeDef st = wait_sr1(p_op, I2C_SR1_SB);
    if (st != HAL_OK) {
        return st;
    }
    p_i2c->DR = addrByte;
    return wait_sr1(p_op, I2C_SR1_ADDR);
}

static HAL_StatusTypeDef send_bytes(const I2cOp_t *p_op, const uint8_t *p_data, uint16_t lenBytes)
{
    for (uint16_t i = 0U; i < lenBytes; i++) {
        HAL_StatusTypeDef st = wait_sr1(p_op, I2C_SR1_TXE);
        if (st != HAL_OK) {
            return st;
        }
        p_op->p_i2c->DR = p_data[i];
    }
    return wait_sr1(p_op, I2C_SR1_BTF);
}

// Wait for the STOP condition to finish so the next START is not issued too early.
static HAL_StatusTypeDef wait_stop_done(const I2cOp_t *p_op)
{
    uint32_t startMs = HAL_GetTick();
    for (;;) {
        bool expired = wait_expired(p_op, startMs);
        if ((p_op->p_i2c->CR1 & I2C_CR1_STOP) == 0U) {
            g_i2c_lite_busFaults = 0U;   // a completed transfer: the bus works
            return HAL_OK;
        }
        if (expired) {
            note_bus_fault();
            return HAL_TIMEOUT;
        }
    }
}

// Called with ADDR set for a read address; receives lenBytes and generates STOP.
static HAL_StatusTypeDef receive_after_addr(const I2cOp_t *p_op, uint8_t *p_buf, uint16_t lenBytes)
{
    I2C_TypeDef *p_i2c = p_op->p_i2c;
    HAL_StatusTypeDef st;

    if (lenBytes == 1U) {
        p_i2c->CR1 &= ~I2C_CR1_ACK;
        __disable_irq();
        clear_addr(p_i2c);
        p_i2c->CR1 |= I2C_CR1_STOP;
        __enable_irq();
        st = wait_sr1(p_op, I2C_SR1_RXNE);
        if (st != HAL_OK) {
            return st;
        }
        p_buf[0] = (uint8_t)p_i2c->DR;
        return wait_stop_done(p_op);
    }

    if (lenBytes == 2U) {
        p_i2c->CR1 |= I2C_CR1_ACK | I2C_CR1_POS;
        __disable_irq();
        clear_addr(p_i2c);
        p_i2c->CR1 &= ~I2C_CR1_ACK;
        __enable_irq();
        st = wait_sr1(p_op, I2C_SR1_BTF);
        if (st != HAL_OK) {
            return st;
        }
        __disable_irq();
        p_i2c->CR1 |= I2C_CR1_STOP;
        p_buf[0] = (uint8_t)p_i2c->DR;
        __enable_irq();
        p_buf[1] = (uint8_t)p_i2c->DR;
        p_i2c->CR1 &= ~I2C_CR1_POS;
        return wait_stop_done(p_op);
    }

    p_i2c->CR1 |= I2C_CR1_ACK;
    clear_addr(p_i2c);
    uint16_t i = 0U;
    while ((lenBytes - i) > 3U) {
        st = wait_sr1(p_op, I2C_SR1_RXNE);
        if (st != HAL_OK) {
            return st;
        }
        p_buf[i++] = (uint8_t)p_i2c->DR;
    }
    /* Last three bytes: N-2 in DR, N-1 in the shift register once BTF is set. */
    st = wait_sr1(p_op, I2C_SR1_BTF);
    if (st != HAL_OK) {
        return st;
    }
    p_i2c->CR1 &= ~I2C_CR1_ACK;
    __disable_irq();
    p_buf[i++] = (uint8_t)p_i2c->DR;
    p_i2c->CR1 |= I2C_CR1_STOP;
    p_buf[i++] = (uint8_t)p_i2c->DR;
    __enable_irq();
    st = wait_sr1(p_op, I2C_SR1_RXNE);
    if (st != HAL_OK) {
        return st;
    }
    p_buf[i] = (uint8_t)p_i2c->DR;
    return wait_stop_done(p_op);
}

static HAL_StatusTypeDef write_mem_addr(const I2cOp_t *p_op, uint16_t addr8Bit, uint16_t memAddr,
                                        uint8_t memAddrSize)
{
    HAL_StatusTypeDef st = send_start_addr(p_op, (uint8_t)(addr8Bit & 0xFEU), false);
    if (st != HAL_OK) {
        return st;
    }
    clear_addr(p_op->p_i2c);
    uint8_t ma[2] = {(uint8_t)(memAddr >> 8), (uint8_t)memAddr};
    return (memAddrSize == I2C_LITE_MEMADD_16BIT) ? send_bytes(p_op, ma, 2U) : send_bytes(p_op, &ma[1], 1U);
}

static I2cOp_t op_begin(I2C_HandleTypeDef *p_hi2c, uint32_t timeout_ms)
{
    I2cOp_t op = {p_hi2c->Instance, timeout_ms};
    return op;
}

HAL_StatusTypeDef I2C_Lite_MemWrite(I2C_HandleTypeDef *p_hi2c, uint16_t addr8Bit, uint16_t memAddr,
                                    uint8_t memAddrSize, const uint8_t *p_data, uint16_t lenBytes,
                                    uint32_t timeout_ms)
{
    I2cOp_t op = op_begin(p_hi2c, timeout_ms);
    HAL_StatusTypeDef st = write_mem_addr(&op, addr8Bit, memAddr, memAddrSize);
    if (st == HAL_OK) {
        st = send_bytes(&op, p_data, lenBytes);
    }
    if (st != HAL_OK) {
        return st;
    }
    op.p_i2c->CR1 |= I2C_CR1_STOP;
    return wait_stop_done(&op);
}

HAL_StatusTypeDef I2C_Lite_MemRead(I2C_HandleTypeDef *p_hi2c, uint16_t addr8Bit, uint16_t memAddr,
                                   uint8_t memAddrSize, uint8_t *p_buf, uint16_t lenBytes,
                                   uint32_t timeout_ms)
{
    if (lenBytes == 0U) {
        return HAL_ERROR;
    }
    I2cOp_t op = op_begin(p_hi2c, timeout_ms);
    HAL_StatusTypeDef st = write_mem_addr(&op, addr8Bit, memAddr, memAddrSize);
    if (st == HAL_OK) {
        st = send_start_addr(&op, (uint8_t)(addr8Bit | 0x01U), true);
    }
    return (st == HAL_OK) ? receive_after_addr(&op, p_buf, lenBytes) : st;
}

HAL_StatusTypeDef I2C_Lite_Transmit(I2C_HandleTypeDef *p_hi2c, uint16_t addr8Bit,
                                    const uint8_t *p_data, uint16_t lenBytes, uint32_t timeout_ms)
{
    I2cOp_t op = op_begin(p_hi2c, timeout_ms);
    HAL_StatusTypeDef st = send_start_addr(&op, (uint8_t)(addr8Bit & 0xFEU), false);
    if (st != HAL_OK) {
        return st;
    }
    clear_addr(op.p_i2c);
    st = send_bytes(&op, p_data, lenBytes);
    if (st != HAL_OK) {
        return st;
    }
    op.p_i2c->CR1 |= I2C_CR1_STOP;
    return wait_stop_done(&op);
}

HAL_StatusTypeDef I2C_Lite_Receive(I2C_HandleTypeDef *p_hi2c, uint16_t addr8Bit,
                                   uint8_t *p_buf, uint16_t lenBytes, uint32_t timeout_ms)
{
    if (lenBytes == 0U) {
        return HAL_ERROR;
    }
    I2cOp_t op = op_begin(p_hi2c, timeout_ms);
    HAL_StatusTypeDef st = send_start_addr(&op, (uint8_t)(addr8Bit | 0x01U), false);
    return (st == HAL_OK) ? receive_after_addr(&op, p_buf, lenBytes) : st;
}

HAL_StatusTypeDef I2C_Lite_IsDeviceReady(I2C_HandleTypeDef *p_hi2c, uint16_t addr8Bit, uint32_t timeout_ms)
{
    I2cOp_t op = op_begin(p_hi2c, timeout_ms);
    HAL_StatusTypeDef st = send_start_addr(&op, (uint8_t)(addr8Bit & 0xFEU), false);
    if (st != HAL_OK) {
        return st;          /* NACK: send_start_addr already sent STOP */
    }
    clear_addr(op.p_i2c);
    op.p_i2c->CR1 |= I2C_CR1_STOP;
    return wait_stop_done(&op);
}

uint8_t I2C_Lite_BusFaults(void)
{
    return g_i2c_lite_busFaults;
}

void I2C_Lite_ClearBusFaults(void)
{
    g_i2c_lite_busFaults = 0U;
}
