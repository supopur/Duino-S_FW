// Non-blocking TIM7-ISR 1-Wire driver for addressable DS18B20 temperature sensors.
//
// Each DIO pin used by a DS18B20 block is its own bus with its own sensor table and
// conversion/read state machine. Only one 1-Wire transaction runs at a time (TIM7 is shared,
// also with the CH455G display), so a bus whose transaction can't start retries on its next
// poll. Bus searches are synchronous and hold a lock that keeps transactions from starting.

#include "ds18b20.h"
#include "ch455g.h"
#include "cmsis_os.h"
#include "hw_tim7.h"
#include <string.h>

#define OW_CMD_SEARCH_ROM       0xF0U
#define OW_CMD_MATCH_ROM        0x55U
#define OW_CMD_SKIP_ROM         0xCCU
#define OW_CMD_CONVERT_T        0x44U
#define OW_CMD_READ_SCRATCHPAD  0xBEU

// A transaction takes ~11 ms (reset, 10 bytes out, 9 in). Longer means TIM7 lost it.
#define DS_TX_TIMEOUT_MS        50U
// How long the IDE's bus scan waits for a running transaction or search to finish.
#define DS_SCAN_LOCK_WAIT_MS    500U

typedef enum {
    DS_BUS_IDLE = 0,
    DS_BUS_CONVERT,
    DS_BUS_WAIT_CONVERSION,
    DS_BUS_READ
} DsBusState_t;

typedef enum {
    OW_OP_NONE = 0,
    OW_OP_RESET_PRE,
    OW_OP_RESET_LOW,
    OW_OP_RESET_SAMPLE,
    OW_OP_RESET_DONE,
    OW_OP_TX_LOW,
    OW_OP_TX_HOLD,
    OW_OP_TX_RECOVER,
    OW_OP_RX_LOW,
    OW_OP_RX_SAMPLE,
    OW_OP_RX_RECOVER
} OwIsrOp_t;

typedef struct {
    bool          used;
    GPIO_TypeDef *p_port;
    uint16_t      pin;
    DsTable_t     table;
    DsBusState_t  state;
    uint32_t      convStartMs;
    uint8_t       curIdx;
    bool          txPending;   // this bus owns the transaction in flight (or just finished)
} DsBus_t;

static DsBus_t g_ds_buses[DS18B20_MAX_BUSES];

// Bus search lock: while set, no transaction starts.
static volatile bool g_ds_scanActive = false;

// Async TIM7 transaction (one at a time, on g_ds_txPort/g_ds_txPin)
static volatile bool      g_ds_txBusy = false;
static volatile OwIsrOp_t g_ds_isrOp  = OW_OP_NONE;
static volatile bool      g_ds_presenceOk = false;
static GPIO_TypeDef      *g_ds_txPort = NULL;
static uint16_t           g_ds_txPin  = 0U;
static uint32_t           g_ds_txStartMs = 0U;
static uint8_t            g_ds_txBuf[12];
static uint8_t            g_ds_txLen = 0U;
static uint8_t            g_ds_txPos = 0U;
static uint8_t            g_ds_rxBuf[9];
static uint8_t            g_ds_rxLen = 0U;
static uint8_t            g_ds_rxPos = 0U;
static uint8_t            g_ds_bitIdx = 0U;

static inline void ow_low(GPIO_TypeDef *p_port, uint16_t pin)
{
    p_port->BSRR = ((uint32_t)pin << 16U);
}

static inline void ow_release(GPIO_TypeDef *p_port, uint16_t pin)
{
    p_port->BSRR = pin;
}

static inline uint8_t ow_read_pin(GPIO_TypeDef *p_port, uint16_t pin)
{
    return ((p_port->IDR & pin) != 0U) ? 1U : 0U;
}

// Synchronous primitives used only during a 1-Wire Search ROM bus scan
static bool ow_sync_reset(GPIO_TypeDef *p_port, uint16_t pin)
{
    ow_low(p_port, pin);
    HW_DWT_DelayUs(480U);
    __disable_irq();
    ow_release(p_port, pin);
    HW_DWT_DelayUs(70U);
    uint8_t pres = ow_read_pin(p_port, pin);
    __enable_irq();
    HW_DWT_DelayUs(410U);
    return (pres == 0U);
}

static void ow_sync_write_bit(GPIO_TypeDef *p_port, uint16_t pin, uint8_t bit)
{
    __disable_irq();
    ow_low(p_port, pin);
    if (bit != 0U) {
        HW_DWT_DelayUs(6U);
        ow_release(p_port, pin);
        __enable_irq();
        HW_DWT_DelayUs(64U);
    } else {
        HW_DWT_DelayUs(60U);
        ow_release(p_port, pin);
        __enable_irq();
        HW_DWT_DelayUs(10U);
    }
}

static uint8_t ow_sync_read_bit(GPIO_TypeDef *p_port, uint16_t pin)
{
    __disable_irq();
    ow_low(p_port, pin);
    HW_DWT_DelayUs(3U);
    ow_release(p_port, pin);
    HW_DWT_DelayUs(10U);
    uint8_t bit = ow_read_pin(p_port, pin);
    __enable_irq();
    HW_DWT_DelayUs(52U);
    return bit;
}

static void ow_sync_write_byte(GPIO_TypeDef *p_port, uint16_t pin, uint8_t byteVal)
{
    for (uint8_t i = 0U; i < 8U; i++) {
        ow_sync_write_bit(p_port, pin, (byteVal >> i) & 1U);
    }
}

// Non-blocking TIM7 ISR state machine for Reset + TX bytes + RX bytes
static uint32_t ds18b20_tim7_step(void)
{
    switch (g_ds_isrOp) {
        case OW_OP_RESET_PRE:
            ow_low(g_ds_txPort, g_ds_txPin);
            g_ds_isrOp = OW_OP_RESET_LOW;
            return 480U;

        case OW_OP_RESET_LOW:
            ow_release(g_ds_txPort, g_ds_txPin);
            g_ds_isrOp = OW_OP_RESET_SAMPLE;
            return 70U;

        case OW_OP_RESET_SAMPLE:
            g_ds_presenceOk = (ow_read_pin(g_ds_txPort, g_ds_txPin) == 0U);
            g_ds_isrOp = OW_OP_RESET_DONE;
            return 410U;

        case OW_OP_RESET_DONE:
            if (!g_ds_presenceOk || g_ds_txLen == 0U) {
                g_ds_txBusy = false;
                g_ds_isrOp  = OW_OP_NONE;
                return 0U;
            }
            g_ds_txPos  = 0U;
            g_ds_rxPos  = 0U;
            g_ds_bitIdx = 0U;
            g_ds_isrOp  = OW_OP_TX_LOW;
            return 1U;

        case OW_OP_TX_LOW: {
            ow_low(g_ds_txPort, g_ds_txPin);
            uint8_t bit = (g_ds_txBuf[g_ds_txPos] >> g_ds_bitIdx) & 1U;
            g_ds_isrOp = OW_OP_TX_HOLD;
            if (bit != 0U) {
                return 6U;
            }
            return 60U;
        }

        case OW_OP_TX_HOLD: {
            ow_release(g_ds_txPort, g_ds_txPin);
            uint8_t bit = (g_ds_txBuf[g_ds_txPos] >> g_ds_bitIdx) & 1U;
            g_ds_isrOp = OW_OP_TX_RECOVER;
            if (bit != 0U) {
                return 64U;
            }
            return 10U;
        }

        case OW_OP_TX_RECOVER:
            g_ds_bitIdx++;
            if (g_ds_bitIdx >= 8U) {
                g_ds_bitIdx = 0U;
                g_ds_txPos++;
            }
            if (g_ds_txPos < g_ds_txLen) {
                g_ds_isrOp = OW_OP_TX_LOW;
                return 1U;
            }
            if (g_ds_rxLen > 0U) {
                g_ds_rxBuf[0] = 0U;
                g_ds_isrOp = OW_OP_RX_LOW;
                return 1U;
            }
            g_ds_txBusy = false;
            g_ds_isrOp  = OW_OP_NONE;
            return 0U;

        case OW_OP_RX_LOW:
            ow_low(g_ds_txPort, g_ds_txPin);
            g_ds_isrOp = OW_OP_RX_SAMPLE;
            return 2U;

        case OW_OP_RX_SAMPLE:
            ow_release(g_ds_txPort, g_ds_txPin);
            HW_DWT_DelayUs(10U);
            if (ow_read_pin(g_ds_txPort, g_ds_txPin) != 0U) {
                g_ds_rxBuf[g_ds_rxPos] |= (uint8_t)(1U << g_ds_bitIdx);
            }
            g_ds_isrOp = OW_OP_RX_RECOVER;
            return 52U;

        case OW_OP_RX_RECOVER:
            g_ds_bitIdx++;
            if (g_ds_bitIdx >= 8U) {
                g_ds_bitIdx = 0U;
                g_ds_rxPos++;
                if (g_ds_rxPos < g_ds_rxLen) {
                    g_ds_rxBuf[g_ds_rxPos] = 0U;
                }
            }
            if (g_ds_rxPos < g_ds_rxLen) {
                g_ds_isrOp = OW_OP_RX_LOW;
                return 1U;
            }
            g_ds_txBusy = false;
            g_ds_isrOp  = OW_OP_NONE;
            return 0U;

        default:
            g_ds_txBusy = false;
            g_ds_isrOp  = OW_OP_NONE;
            return 0U;
    }
}

static bool start_async_tx_rx(GPIO_TypeDef *p_port, uint16_t pin, uint32_t nowMs,
                              const uint8_t *p_tx, uint8_t txLen, uint8_t rxLen)
{
    if (txLen > sizeof(g_ds_txBuf) || rxLen > sizeof(g_ds_rxBuf)) {
        return false;
    }
    bool started = false;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (!g_ds_txBusy && !g_ds_scanActive && !HW_TIM7_IsBusy()) {
        memcpy(g_ds_txBuf, p_tx, txLen);
        memset(g_ds_rxBuf, 0, sizeof(g_ds_rxBuf));
        g_ds_txPort     = p_port;
        g_ds_txPin      = pin;
        g_ds_txLen      = txLen;
        g_ds_rxLen      = rxLen;
        g_ds_presenceOk = false;
        g_ds_txStartMs  = nowMs;
        g_ds_txBusy     = true;
        g_ds_isrOp      = OW_OP_RESET_PRE;
        HW_TIM7_ScheduleUs(1U, ds18b20_tim7_step);
        started = true;
    }
    __set_PRIMASK(primask);
    return started;
}

// Drop a transaction the ISR never finished (fails as "no presence").
static void abort_tx(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (g_ds_txBusy) {
        HW_TIM7_Cancel();
        ow_release(g_ds_txPort, g_ds_txPin);
        g_ds_isrOp      = OW_OP_NONE;
        g_ds_presenceOk = false;
        g_ds_txBusy     = false;
    }
    __set_PRIMASK(primask);
    CH455G_PumpQueue();
}

static bool scan_lock_try(void)
{
    bool locked = false;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (!g_ds_txBusy && !g_ds_scanActive) {
        g_ds_scanActive = true;
        locked = true;
    }
    __set_PRIMASK(primask);
    return locked;
}

static void scan_unlock(void)
{
    g_ds_scanActive = false;
}

static void configure_pin_od(GPIO_TypeDef *p_port, uint16_t pin)
{
    GPIO_InitTypeDef gpio = {0};
    gpio.Pin   = pin;
    gpio.Mode  = GPIO_MODE_OUTPUT_OD;
    gpio.Pull  = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    HAL_GPIO_Init(p_port, &gpio);
    ow_release(p_port, pin);
    HW_DWT_DelayUs(1000U);
}

// Search ROM over the whole bus (caller holds the scan lock). Stops at the first bad ROM.
// Returns only temperature sensors of a supported family.
static uint8_t search_roms(GPIO_TypeDef *p_port, uint16_t pin, uint8_t *p_outRoms8, uint8_t maxSensors)
{
    uint8_t found = 0U;
    uint8_t rom[8] = {0};
    uint8_t lastDiscrepancy = 0U;
    bool    lastDeviceFlag = false;

    while (!lastDeviceFlag && found < maxSensors) {
        if (!ow_sync_reset(p_port, pin)) {
            break;
        }
        ow_sync_write_byte(p_port, pin, OW_CMD_SEARCH_ROM);

        uint8_t idBitNumber = 1U;
        uint8_t lastZero = 0U;
        uint8_t romByteNumber = 0U;
        uint8_t romByteMask = 1U;
        bool    searchOk = true;

        while (romByteNumber < 8U) {
            uint8_t idBit    = ow_sync_read_bit(p_port, pin);
            uint8_t cmpIdBit = ow_sync_read_bit(p_port, pin);

            if (idBit == 1U && cmpIdBit == 1U) {
                searchOk = false;
                break;
            }

            uint8_t searchDir;
            if (idBit != cmpIdBit) {
                searchDir = idBit;
            } else {
                if (idBitNumber < lastDiscrepancy) {
                    searchDir = ((rom[romByteNumber] & romByteMask) > 0U) ? 1U : 0U;
                } else {
                    searchDir = (idBitNumber == lastDiscrepancy) ? 1U : 0U;
                }
                if (searchDir == 0U) {
                    lastZero = idBitNumber;
                }
            }

            if (searchDir == 1U) {
                rom[romByteNumber] |= romByteMask;
            } else {
                rom[romByteNumber] &= (uint8_t)~romByteMask;
            }

            ow_sync_write_bit(p_port, pin, searchDir);
            idBitNumber++;
            romByteMask <<= 1U;
            if (romByteMask == 0U) {
                romByteNumber++;
                romByteMask = 1U;
            }
        }

        if (!searchOk || rom[0] == 0x00U || DsCrc8(rom, 7U) != rom[7]) {
            break;
        }

        // Other 1-Wire devices on the bus are passed over; the search goes on past them.
        if (DsFamilySupported(rom[0])) {
            memcpy(&p_outRoms8[(uint32_t)found * 8U], rom, 8U);
            found++;
        }

        lastDiscrepancy = lastZero;
        if (lastDiscrepancy == 0U) {
            lastDeviceFlag = true;
        }
    }

    return found;
}

void DS18B20_ResetAll(void)
{
    g_ds_scanActive = false;
    g_ds_txBusy     = false;
    g_ds_isrOp      = OW_OP_NONE;
    g_ds_txPort     = NULL;
    g_ds_txPin      = 0U;
    memset(g_ds_buses, 0, sizeof(g_ds_buses));
}

uint8_t DS18B20_ScanBus(GPIO_TypeDef *p_port, uint16_t pin, uint8_t *p_outRoms8, uint8_t maxSensors)
{
    if (p_port == NULL || p_outRoms8 == NULL || maxSensors == 0U) {
        return 0U;
    }
    HW_DWT_EnsureInit();

    uint32_t waitStart = HAL_GetTick();
    while (!scan_lock_try()) {
        if ((HAL_GetTick() - waitStart) >= DS_SCAN_LOCK_WAIT_MS) {
            return 0U;
        }
        osDelay(1);
    }
    configure_pin_od(p_port, pin);
    uint8_t found = search_roms(p_port, pin, p_outRoms8, maxSensors);
    scan_unlock();
    return found;
}

static DsBus_t *get_bus(GPIO_TypeDef *p_port, uint16_t pin)
{
    DsBus_t *p_free = NULL;
    for (uint8_t i = 0U; i < DS18B20_MAX_BUSES; i++) {
        DsBus_t *p_b = &g_ds_buses[i];
        if (p_b->used && p_b->p_port == p_port && p_b->pin == pin) {
            return p_b;
        }
        if (!p_b->used && p_free == NULL) {
            p_free = p_b;
        }
    }
    if (p_free == NULL) {
        return NULL;
    }
    memset(p_free, 0, sizeof(*p_free));
    p_free->used   = true;
    p_free->p_port = p_port;
    p_free->pin    = pin;
    p_free->state  = DS_BUS_IDLE;
    DsTable_Init(&p_free->table);
    HW_DWT_EnsureInit();
    HW_TIM7_EnsureInit();
    configure_pin_od(p_port, pin);
    return p_free;
}

static void bus_rescan(DsBus_t *p_b, uint32_t nowMs)
{
    if (!scan_lock_try()) {
        return;   // another transaction or search is running: try on the next poll
    }
    uint8_t roms[DS18B20_MAX_SENSORS * 8U];
    uint8_t found = search_roms(p_b->p_port, p_b->pin, roms, DS18B20_MAX_SENSORS);
    scan_unlock();
    DsTable_ScanDone(&p_b->table, roms, found, nowMs);
}

static void bus_start_read(DsBus_t *p_b, uint32_t nowMs)
{
    uint8_t cmd[10];
    cmd[0] = OW_CMD_MATCH_ROM;
    memcpy(&cmd[1], p_b->table.slots[p_b->curIdx].rom, 8U);
    cmd[9] = OW_CMD_READ_SCRATCHPAD;
    p_b->txPending = start_async_tx_rx(p_b->p_port, p_b->pin, nowMs, cmd, 10U, 9U);
}

static void bus_step(DsBus_t *p_b, uint32_t nowMs)
{
    // Finish this bus's transaction once the ISR is done with it.
    if (p_b->txPending) {
        if (g_ds_txBusy) {
            if ((nowMs - g_ds_txStartMs) < DS_TX_TIMEOUT_MS) {
                return;
            }
            abort_tx();
        }
        __DMB();
        p_b->txPending = false;
        if (p_b->state == DS_BUS_CONVERT) {
            // Without a presence pulse the reads that follow fail and count as such.
            p_b->convStartMs = nowMs;
            p_b->state       = DS_BUS_WAIT_CONVERSION;
        } else if (p_b->state == DS_BUS_READ) {
            uint8_t sp[9];
            memcpy(sp, g_ds_rxBuf, sizeof(sp));
            (void)DsTable_ApplyRead(&p_b->table, p_b->curIdx, g_ds_presenceOk, sp);
            p_b->curIdx++;
        }
    }

    switch (p_b->state) {
        case DS_BUS_IDLE: {
            if (DsTable_RescanDue(&p_b->table, nowMs)) {
                bus_rescan(p_b, nowMs);
            }
            if (p_b->table.count == 0U) {
                break;
            }
            uint8_t cmd[2] = {OW_CMD_SKIP_ROM, OW_CMD_CONVERT_T};
            if (start_async_tx_rx(p_b->p_port, p_b->pin, nowMs, cmd, 2U, 0U)) {
                p_b->txPending = true;
                p_b->state     = DS_BUS_CONVERT;
            }
            break;
        }

        case DS_BUS_CONVERT:
            break;

        case DS_BUS_WAIT_CONVERSION:
            if ((nowMs - p_b->convStartMs) < DS18B20_CONV_WAIT_MS) {
                break;
            }
            p_b->curIdx = 0U;
            p_b->state  = DS_BUS_READ;
            // fall through
        case DS_BUS_READ:
            if (p_b->curIdx >= p_b->table.count) {
                p_b->state = DS_BUS_IDLE;
            } else if (!p_b->txPending) {
                bus_start_read(p_b, nowMs);   // busy TIM7: retried on the next poll
            }
            break;
    }
}

bool DS18B20_PollAndRead(GPIO_TypeDef *p_port, uint16_t pin,
                         uint64_t rom64, uint8_t busIndex,
                         uint32_t nowMs, float *p_tempC, bool *p_ok)
{
    int8_t idx = -1;
    DsBus_t *p_b = (p_port != NULL) ? get_bus(p_port, pin) : NULL;
    if (p_b != NULL) {
        if (rom64 != 0ULL) {
            uint8_t rom[8];
            for (uint8_t i = 0U; i < 8U; i++) {
                rom[i] = (uint8_t)((rom64 >> (i * 8U)) & 0xFFU);
            }
            idx = DsTable_ForRom(&p_b->table, rom);
        }
        bus_step(p_b, nowMs);
        if (rom64 == 0ULL) {
            idx = DsTable_ForIndex(&p_b->table, busIndex);
        }
    }

    if (idx < 0) {
        if (p_tempC != NULL) { *p_tempC = 0.0f; }
        if (p_ok != NULL)    { *p_ok = false; }
        return false;
    }

    const DsSlot_t *p_s = &p_b->table.slots[idx];
    if (p_tempC != NULL) { *p_tempC = p_s->tempC; }
    if (p_ok != NULL)    { *p_ok = p_s->ok; }
    return p_s->ok;
}
