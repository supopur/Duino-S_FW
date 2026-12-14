// Non-blocking TIM7-ISR 2-wire driver for WCH CH455G 7-Segment LED Display.

#include "ch455g.h"
#include "hw_tim7.h"
#include <string.h>

#define CH455G_QUEUE_CAP       16U
#define CH455G_HALF_CLK_US     6U
// Displays on different pins (MaraFlow warns about more than one, but allows it).
#define CH455G_MAX_DISPLAYS    4U

typedef struct {
    uint8_t cmd;
    uint8_t data;
    uint8_t disp;     // index into g_ch455_disps: frames go out on their own display's pins
} Ch455gFrame_t;

typedef struct {
    bool          used;
    GPIO_TypeDef *p_sclPort;
    uint16_t      sclPin;
    GPIO_TypeDef *p_sdaPort;
    uint16_t      sdaPin;
    uint8_t       lastSys;
    uint8_t       lastSeg[4];
} Ch455gDisp_t;

static const uint8_t kSegHexLut[16] = {
    0x3FU, // 0
    0x06U, // 1
    0x5BU, // 2
    0x4FU, // 3
    0x66U, // 4
    0x6DU, // 5
    0x7DU, // 6
    0x07U, // 7
    0x7FU, // 8
    0x6FU, // 9
    0x77U, // A
    0x7CU, // b
    0x39U, // C
    0x5EU, // d
    0x79U, // E
    0x71U  // F
};

static const uint8_t kDigCmds[4] = {
    CH455G_CMD_DIG0, CH455G_CMD_DIG1, CH455G_CMD_DIG2, CH455G_CMD_DIG3
};

static bool          g_ch455_initialized = false;
static Ch455gDisp_t  g_ch455_disps[CH455G_MAX_DISPLAYS];
static int8_t        g_ch455_selDisp = -1;    // display picked by the last CH455G_EnsureInit

// Pins of the frame being clocked out (set by the ISR when it takes a frame)
static GPIO_TypeDef *g_ch455_sclPort = NULL;
static uint16_t      g_ch455_sclPin  = 0U;
static GPIO_TypeDef *g_ch455_sdaPort = NULL;
static uint16_t      g_ch455_sdaPin  = 0U;

static Ch455gFrame_t g_ch455_queue[CH455G_QUEUE_CAP];
static volatile uint8_t g_ch455_qHead = 0U;
static volatile uint8_t g_ch455_qTail = 0U;

// ISR state machine variables
static volatile uint8_t g_ch455_phase  = 0U;
static volatile uint8_t g_ch455_curCmd = 0U;
static volatile uint8_t g_ch455_curDat = 0U;
static volatile uint8_t g_ch455_bitIdx = 0U;

static inline void scl_high(void) { g_ch455_sclPort->BSRR = g_ch455_sclPin; }
static inline void scl_low(void)  { g_ch455_sclPort->BSRR = ((uint32_t)g_ch455_sclPin << 16U); }
static inline void sda_high(void) { g_ch455_sdaPort->BSRR = g_ch455_sdaPin; }
static inline void sda_low(void)  { g_ch455_sdaPort->BSRR = ((uint32_t)g_ch455_sdaPin << 16U); }

// False when the queue is full: the caller must not record the value as sent.
static bool queue_push(uint8_t disp, uint8_t cmd, uint8_t data)
{
    uint8_t nextHead = (uint8_t)((g_ch455_qHead + 1U) % CH455G_QUEUE_CAP);
    if (nextHead == g_ch455_qTail) {
        return false;
    }
    g_ch455_queue[g_ch455_qHead].cmd  = cmd;
    g_ch455_queue[g_ch455_qHead].data = data;
    g_ch455_queue[g_ch455_qHead].disp = disp;
    g_ch455_qHead = nextHead;
    return true;
}

// TIM7 ISR state machine: shifts out (cmd, data) with 9th-clock NACK tolerance.
static uint32_t ch455g_tim7_step(void)
{
    switch (g_ch455_phase) {
        case 0U: { // Pop next frame & start condition setup (SDA=1, SCL=1)
            if (g_ch455_qTail == g_ch455_qHead) {
                if (g_ch455_sclPort != NULL && g_ch455_sdaPort != NULL) {
                    scl_high();
                    sda_high();
                }
                return 0U;
            }
            const Ch455gFrame_t *p_f = &g_ch455_queue[g_ch455_qTail];
            const Ch455gDisp_t  *p_d = &g_ch455_disps[p_f->disp];
            g_ch455_curCmd  = p_f->cmd;
            g_ch455_curDat  = p_f->data;
            g_ch455_sclPort = p_d->p_sclPort;
            g_ch455_sclPin  = p_d->sclPin;
            g_ch455_sdaPort = p_d->p_sdaPort;
            g_ch455_sdaPin  = p_d->sdaPin;
            g_ch455_qTail   = (uint8_t)((g_ch455_qTail + 1U) % CH455G_QUEUE_CAP);
            sda_high();
            scl_high();
            g_ch455_phase = 1U;
            return CH455G_HALF_CLK_US;
        }

        case 1U: // START: SDA=0 while SCL=1
            sda_low();
            g_ch455_phase  = 2U;
            g_ch455_bitIdx = 0U;
            return CH455G_HALF_CLK_US;

        case 2U: // Byte 1 (cmd) or Byte 2 (data): SCL=0, drive bit
        case 4U: {
            uint8_t byteVal = (g_ch455_phase == 2U) ? g_ch455_curCmd : g_ch455_curDat;
            scl_low();
            if (g_ch455_bitIdx < 8U) {
                uint8_t bit = (byteVal >> (7U - g_ch455_bitIdx)) & 1U;
                if (bit != 0U) { sda_high(); } else { sda_low(); }
            } else {
                // 9th clock cycle: release SDA (ignore ACK/NACK)
                sda_high();
            }
            g_ch455_phase++;
            return CH455G_HALF_CLK_US;
        }

        case 3U: // Rising edge of SCL for cmd/data bit or 9th clock
        case 5U:
            scl_high();
            g_ch455_bitIdx++;
            if (g_ch455_bitIdx < 9U) {
                g_ch455_phase--; // Next bit
            } else if (g_ch455_phase == 3U) {
                g_ch455_bitIdx = 0U;
                g_ch455_phase  = 4U; // Move to data byte
            } else {
                g_ch455_phase = 6U; // Move to STOP
            }
            return CH455G_HALF_CLK_US;

        case 6U: // STOP prep: SCL=0, SDA=0
            scl_low();
            sda_low();
            g_ch455_phase = 7U;
            return CH455G_HALF_CLK_US;

        case 7U: // STOP: SCL=1
            scl_high();
            g_ch455_phase = 8U;
            return CH455G_HALF_CLK_US;

        case 8U: // STOP: SDA=1
            sda_high();
            if (g_ch455_qTail != g_ch455_qHead) {
                g_ch455_phase = 0U;
                return CH455G_HALF_CLK_US;
            }
            g_ch455_phase = 0U;
            return 0U;

        default:
            g_ch455_phase = 0U;
            return 0U;
    }
}

void CH455G_ResetAll(void)
{
    g_ch455_initialized = false;
    g_ch455_selDisp     = -1;
    g_ch455_sclPort     = NULL;
    g_ch455_sdaPort     = NULL;
    g_ch455_qHead       = 0U;
    g_ch455_qTail       = 0U;
    g_ch455_phase       = 0U;
    memset(g_ch455_disps, 0, sizeof(g_ch455_disps));
}

void CH455G_EnsureInit(GPIO_TypeDef *p_sclPort, uint16_t sclPin,
                       GPIO_TypeDef *p_sdaPort, uint16_t sdaPin)
{
    g_ch455_selDisp = -1;
    if (p_sclPort == NULL || p_sdaPort == NULL) {
        return;
    }
    int8_t freeIdx = -1;
    for (uint8_t i = 0U; i < CH455G_MAX_DISPLAYS; i++) {
        const Ch455gDisp_t *p_d = &g_ch455_disps[i];
        if (p_d->used && p_d->p_sclPort == p_sclPort && p_d->sclPin == sclPin &&
            p_d->p_sdaPort == p_sdaPort && p_d->sdaPin == sdaPin) {
            g_ch455_selDisp = (int8_t)i;
            return;
        }
        if (!p_d->used && freeIdx < 0) {
            freeIdx = (int8_t)i;
        }
    }
    if (freeIdx < 0) {
        return;   // more displays than slots: this one stays dark
    }

    // A new display gets its own slot, so frames queued for another one keep their pins.
    GPIO_InitTypeDef gpio = {0};
    gpio.Mode  = GPIO_MODE_OUTPUT_OD;
    gpio.Pull  = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;

    gpio.Pin = sclPin;
    HAL_GPIO_Init(p_sclPort, &gpio);
    gpio.Pin = sdaPin;
    HAL_GPIO_Init(p_sdaPort, &gpio);

    p_sclPort->BSRR = sclPin;
    p_sdaPort->BSRR = sdaPin;

    HW_TIM7_EnsureInit();

    Ch455gDisp_t *p_d = &g_ch455_disps[freeIdx];
    p_d->p_sclPort = p_sclPort;
    p_d->sclPin    = sclPin;
    p_d->p_sdaPort = p_sdaPort;
    p_d->sdaPin    = sdaPin;
    p_d->lastSys   = 0xFFU;
    memset(p_d->lastSeg, 0xFF, sizeof(p_d->lastSeg));
    p_d->used      = true;
    g_ch455_selDisp     = freeIdx;
    g_ch455_initialized = true;
}

void CH455G_Update(bool enable, uint8_t brightness1to8, const uint8_t segBytes[4])
{
    if (!g_ch455_initialized || g_ch455_selDisp < 0 || segBytes == NULL) {
        return;
    }
    uint8_t       disp = (uint8_t)g_ch455_selDisp;
    Ch455gDisp_t *p_d  = &g_ch455_disps[disp];

    uint8_t brt = brightness1to8;
    if (brt < 1U) { brt = 1U; }
    if (brt > 8U) { brt = 8U; }
    // CH455G INTENS[6:4]: 0 = 8/8 (max), 1..7 = 1/8..7/8
    uint8_t intens = (brt == 8U) ? 0U : brt;
    uint8_t sysVal = (uint8_t)((intens << 4U) | (enable ? 0x01U : 0x00U));

    // Record a value as sent only once it is queued; a full queue retries on the next scan.
    if (sysVal != p_d->lastSys && queue_push(disp, CH455G_CMD_SYS, sysVal)) {
        p_d->lastSys = sysVal;
    }

    for (uint8_t i = 0U; i < 4U; i++) {
        uint8_t seg = enable ? segBytes[i] : 0x00U;
        if (seg != p_d->lastSeg[i] && queue_push(disp, kDigCmds[i], seg)) {
            p_d->lastSeg[i] = seg;
        }
    }

    CH455G_PumpQueue();
}

void CH455G_PumpQueue(void)
{
    if (!g_ch455_initialized || g_ch455_qTail == g_ch455_qHead) {
        return;
    }
    if (!HW_TIM7_IsBusy()) {
        g_ch455_phase = 0U;
        HW_TIM7_ScheduleUs(CH455G_HALF_CLK_US, ch455g_tim7_step);
    }
}

uint8_t CH455G_EncodeDigit(int32_t code, bool dp)
{
    uint8_t seg = 0x00U;
    if (code >= 0 && code <= 15) {
        seg = kSegHexLut[code];
    } else if (code == -2) {
        seg = 0x40U; // Minus '-' (segment G)
    } else if (code >= 0x100) {
        seg = (uint8_t)(code & 0xFF); // Raw segment bitmask override
    }
    if (dp) {
        seg |= 0x80U;
    }
    return seg;
}
