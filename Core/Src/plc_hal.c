// STM32F407 hardware abstraction glue for MaraVM, MaraProt, USB CDC, and BL24C256A EEPROM.

#include "plc_hal.h"
#include "bl24c256a.h"
#include "bme280.h"
#include "ch455g.h"
#include "cmsis_os.h"
#include "dac.h"
#include "ds18b20.h"
#include "http_auth.h"
#include "http_server.h"
#include "hw_tim7.h"
#include "i2c.h"
#include "iwdg.h"
#include "lwip.h"
#include "lwip/tcp.h"
#include "lwip/tcpip.h"
#include "main.h"
#include "modbus_rtu.h"
#include "mqtt_pub.h"
#include "plc_img_hdr.h"
#include "rest_client.h"
#include "rng.h"
#include "rtc.h"
#include "sht40.h"
#include "sntp_client.h"
#include "tim.h"
#include "tmp75.h"
#include "tz.h"
#include "usart.h"
#include "usbd_cdc_if.h"
#include <math.h>
#include <string.h>

#define PLC_HAL_STR_(x) #x
#define PLC_HAL_STR(x)  PLC_HAL_STR_(x)
// Read from the .bin by the release tool (maraview cdn/updates/release.mjs), so an image can only be
// published under the version and model it reports.
__attribute__((used, section(".fw_version_tag"))) const char g_plc_hal_fwVersionTag[] =
    "MARAFW:" PLC_HAL_STR(PLC_HAL_FW_VERSION_MAJOR) "." PLC_HAL_STR(PLC_HAL_FW_VERSION_MINOR) "."
    PLC_HAL_STR(PLC_HAL_FW_VERSION_PATCH) ":0407;";
_Static_assert(PLC_HAL_MODEL_ID == 0x0407U, "update the model in g_plc_hal_fwVersionTag");

#define PLC_DIO_MAX_INDEX        28U
#define PLC_PWM_COUNT            8U
#define PLC_ADC_COUNT            4U
#define PLC_DAC_COUNT            2U
#define PLC_PWM_TIM_CLK_HZ       1000000U
#define PLC_PWM_DEFAULT_ARR      999U
#define PLC_CDC_TX_RETRIES       20U
#define PLC_DFU_BKP_MAGIC        0xDEADBEEFU
#define PLC_ETH_BKP_MAGIC        0x45544831U
#define PLC_ETH_TCP_PORT         5020U
#define PLC_MODE_HOLD_MS         10000U
#define PLC_HAL_RET_SLOTS        64U
#define MODBUS_MASTER_MAX_SLOTS  32U   /* 32 B each; MaraFlow should warn above this many distinct requests */

typedef enum {
    DIO_MODE_UNCONFIGURED = 0,
    DIO_MODE_INPUT        = 1,
    DIO_MODE_OUTPUT       = 2,
    DIO_MODE_PWM          = 3,
    DIO_MODE_PWM_ALT      = 4,
    DIO_MODE_SOFTPWM      = 5,
    DIO_MODE_PERIPH       = 6,
    DIO_MODE_EXTI         = 7,
    DIO_MODE_ENCODER_AF   = 8
} PlcDioMode_t;

typedef struct {
    GPIO_TypeDef      *p_port;
    uint16_t           pin;
    TIM_HandleTypeDef *p_htim;
    uint32_t           timChannel;
    uint8_t            gpioAf;
    TIM_HandleTypeDef *p_altHtim;
    uint32_t           altTimChannel;
    uint8_t            altGpioAf;
} PlcDioDesc_t;

typedef struct {
    uint32_t magic;
    uint32_t version;
} PlcEepromRetHeader_t;

_Static_assert(PLC_IMG_HDR_MAGIC == PLC_HAL_EEPROM_MAGIC, "header magic mismatch");
_Static_assert(sizeof(PlcEepromHeader_t) == 16U, "PlcEepromHeader_t size changed");

typedef struct {
    uint32_t         magic;
    uint32_t         crc32;
    ProtUnitConfig_t config;
    char             password[PROT_MAX_PASSWORD_BYTES + 1U];
} PlcEepromUnitConfig_t;

typedef struct {
    uint32_t magic;
    uint32_t crc32;
    uint8_t  layoutVersion;
    uint8_t  dstRule;
    int16_t  utcOffsetMin;
    uint8_t  dnsServer[4];
    char     operatorPin[PROT_MAX_PIN_BYTES + 1U];
    uint8_t  reserved[7];
} PlcEepromUnitConfigExt_t;

_Static_assert(sizeof(PlcEepromUnitConfigExt_t) == 40U, "PlcEepromUnitConfigExt_t size changed");
_Static_assert((PLC_HAL_EEPROM_CFGX_ADDR + sizeof(PlcEepromUnitConfigExt_t)) <= PLC_HAL_EEPROM_CFG_ADDR,
               "extended unit config overlaps base unit config");

typedef struct {
    uint32_t             magic;
    uint32_t             crc32;
    uint8_t              count;
    uint8_t              reserved[3];
    ProtModbusMapEntry_t entries[PROT_MAX_MODBUS_MAP_ENTRIES];
} PlcEepromModbusMap_t;

typedef struct {
    uint32_t         magic;
    uint32_t         crc32;
    ProtMqttConfig_t config;
} PlcEepromMqttConfig_t;

typedef struct {
    uint32_t           magic;
    uint32_t           crc32;
    uint8_t            count;
    uint8_t            reserved[3];
    ProtMqttMapEntry_t entries[PROT_MAX_MQTT_MAP_ENTRIES];
} PlcEepromMqttMap_t;

extern volatile uint16_t plc_adc_raw[PLC_ADC_COUNT];

// Indexed directly by logical DIO channel number (DIO2 .. DIO27).
// Entries 0, 1, and 8 are unmapped.
static const PlcDioDesc_t kDioMap[PLC_DIO_MAX_INDEX] = {
    [0]  = {NULL,           0U,       NULL,   0U,            0U,             NULL,   0U,            0U},
    [1]  = {NULL,           0U,       NULL,   0U,            0U,             NULL,   0U,            0U},
    [2]  = {DIO2_GPIO_Port,  DIO2_Pin,  NULL,   0U,            0U,             NULL,   0U,            0U},
    [3]  = {DIO3_GPIO_Port,  DIO3_Pin,  NULL,   0U,            0U,             NULL,   0U,            0U},
    [4]  = {DIO4_GPIO_Port,  DIO4_Pin,  &htim4, TIM_CHANNEL_1, GPIO_AF2_TIM4,  NULL,   0U,            0U},
    [5]  = {DIO5_GPIO_Port,  DIO5_Pin,  &htim4, TIM_CHANNEL_2, GPIO_AF2_TIM4,  NULL,   0U,            0U},
    [6]  = {DIO6_GPIO_Port,  DIO6_Pin,  &htim4, TIM_CHANNEL_3, GPIO_AF2_TIM4,  NULL,   0U,            0U},
    [7]  = {DIO7_GPIO_Port,  DIO7_Pin,  &htim4, TIM_CHANNEL_4, GPIO_AF2_TIM4,  NULL,   0U,            0U},
    [8]  = {NULL,           0U,       NULL,   0U,            0U,             NULL,   0U,            0U},
    [9]  = {DIO9_GPIO_Port,  DIO9_Pin,  &htim3, TIM_CHANNEL_1, GPIO_AF2_TIM3,  &htim8, TIM_CHANNEL_1, GPIO_AF3_TIM8},
    [10] = {DIO10_GPIO_Port, DIO10_Pin, &htim3, TIM_CHANNEL_2, GPIO_AF2_TIM3,  &htim8, TIM_CHANNEL_2, GPIO_AF3_TIM8},
    [11] = {DIO11_GPIO_Port, DIO11_Pin, &htim3, TIM_CHANNEL_3, GPIO_AF2_TIM3,  &htim8, TIM_CHANNEL_3, GPIO_AF3_TIM8},
    [12] = {DIO12_GPIO_Port, DIO12_Pin, &htim3, TIM_CHANNEL_4, GPIO_AF2_TIM3,  &htim8, TIM_CHANNEL_4, GPIO_AF3_TIM8},
    [13] = {DIO13_GPIO_Port, DIO13_Pin, NULL,   0U,            0U,             NULL,   0U,            0U},
    [14] = {DIO14_GPIO_Port, DIO14_Pin, NULL,   0U,            0U,             NULL,   0U,            0U},
    [15] = {DIO15_GPIO_Port, DIO15_Pin, NULL,   0U,            0U,             NULL,   0U,            0U},
    [16] = {DIO16_GPIO_Port, DIO16_Pin, NULL,   0U,            0U,             NULL,   0U,            0U},
    [17] = {DIO17_GPIO_Port, DIO17_Pin, NULL,   0U,            0U,             NULL,   0U,            0U},
    [18] = {DIO18_GPIO_Port, DIO18_Pin, NULL,   0U,            0U,             NULL,   0U,            0U},
    [19] = {DIO19_GPIO_Port, DIO19_Pin, NULL,   0U,            0U,             NULL,   0U,            0U},
    [20] = {DIO20_GPIO_Port, DIO20_Pin, NULL,   0U,            0U,             NULL,   0U,            0U},
    [21] = {DIO21_GPIO_Port, DIO21_Pin, NULL,   0U,            0U,             NULL,   0U,            0U},
    [22] = {DIO22_GPIO_Port, DIO22_Pin, NULL,   0U,            0U,             NULL,   0U,            0U},
    [23] = {DIO23_GPIO_Port, DIO23_Pin, &htim1, TIM_CHANNEL_4, GPIO_AF1_TIM1,  NULL,   0U,            0U},
    [24] = {DIO24_GPIO_Port, DIO24_Pin, &htim1, TIM_CHANNEL_3, GPIO_AF1_TIM1,  NULL,   0U,            0U},
    [25] = {DIO25_GPIO_Port, DIO25_Pin, NULL,   0U,            0U,             NULL,   0U,            0U},
    [26] = {DIO26_GPIO_Port, DIO26_Pin, NULL,   0U,            0U,             NULL,   0U,            0U},
    [27] = {DIO27_GPIO_Port, DIO27_Pin, NULL,   0U,            0U,             NULL,   0U,            0U}
};

// Maps logical PWM index (0..7) to its DIO pin when referenced as PWM0..PWM7
static const uint8_t kPwmIndexToDio[PLC_PWM_COUNT] = {
    4U, 5U, 6U, 7U, 9U, 10U, 11U, 12U
};

// Place VM workspace and protocol buffers in zero-wait-state 64 KB CCMRAM
__attribute__((section(".ccmram"))) static VmInstance_t   g_plc_hal_vm;
__attribute__((section(".ccmram"))) static ProtInstance_t g_plc_hal_prot;
__attribute__((section(".ccmram"))) static ProtInstance_t g_plc_hal_httpProt;
static ProtInstance_t g_plc_hal_rs485Prot;
static ProtInstance_t g_plc_hal_usbProt;
static bool           g_plc_hal_ethMode = false;
static char           g_plc_hal_usbSyncedPw[PROT_MAX_PASSWORD_BYTES + 1U];
static uint8_t          *g_plc_hal_httpResp    = NULL;
static uint16_t          g_plc_hal_httpRespLen = 0U;
static volatile bool     g_plc_hal_flashBusy   = false;

static PlcDioMode_t      g_plc_hal_dioMode[PLC_DIO_MAX_INDEX];
static Bl24c256aDev_t    g_plc_hal_eeprom;
static osMutexId_t       g_plc_hal_eepromMutex = NULL;
static bool              g_plc_hal_eepromReady = false;
static volatile bool     g_plc_hal_ready = false;
static uint8_t           g_plc_hal_cdcRxBuf[PLC_HAL_CDC_RX_BUF_SIZE];
static volatile uint16_t g_plc_hal_rxHead = 0U;
static volatile uint16_t g_plc_hal_rxTail = 0U;
static uint8_t           g_plc_hal_tcpRxBuf[PLC_HAL_CDC_RX_BUF_SIZE];
static volatile uint16_t g_plc_hal_tcpRxHead = 0U;
static volatile uint16_t g_plc_hal_tcpRxTail = 0U;
static uint8_t           g_plc_hal_rs485RxBuf[PLC_HAL_RS485_RX_BUF_SIZE];
static uint16_t          g_plc_hal_rs485RxTail = 0U;
static ProtModbusMapEntry_t g_plc_hal_modbusMap[PROT_MAX_MODBUS_MAP_ENTRIES];
static uint8_t              g_plc_hal_modbusMapCount = 0U;

static const uint32_t kRs485BaudRates[8] = {
    9600U, 19200U, 38400U, 57600U, 115200U, 230400U, 460800U, 921600U
};
static uint32_t          g_plc_hal_modeHoldStartMs = 0U;
static bool              g_plc_hal_modeHolding = false;

static struct tcp_pcb   *g_plc_hal_listenPcb = NULL;
static struct tcp_pcb   *g_plc_hal_clientPcb = NULL;
static osSemaphoreId_t   g_plc_hal_tcpTxSem = NULL;
static uint8_t           g_plc_hal_tcpTxBuf[PROT_MAX_FRAME_BYTES];
static uint16_t          g_plc_hal_tcpTxLen = 0U;
static bool              g_plc_hal_tcpTxOk  = false;
static bool              g_plc_hal_tcpTxLate = false;   /* a timed-out tcp_tx_cb has not run yet */
static volatile bool     g_plc_hal_tcpSessionReset = false;   /* set in tcpip_thread on accept/close */
static volatile uint16_t g_plc_hal_tcpResetHead = 0U;   /* ring bytes before this are the old client's */
static volatile bool     g_plc_hal_rs485CfgPending = false;   /* re-init the UART once TX is idle */
static uint32_t          g_plc_hal_dsPinMask = 0U;      /* DIO pins the program uses as DS18B20 buses */
static uint16_t          g_plc_hal_boundTcpPort = 0U;
static ProtUnitConfig_t    g_plc_hal_unitConfig;
static ProtUnitConfigExt_t g_plc_hal_unitConfigExt;
static char                g_plc_hal_password[PROT_MAX_PASSWORD_BYTES + 1U] = "admin";
static char                g_plc_hal_operatorPin[PROT_MAX_PIN_BYTES + 1U];
static bool                g_plc_hal_unitConfigLoaded = false;
static bool                g_plc_hal_netCfgPending = false;
static uint32_t            g_plc_hal_netCfgApplyTickMs = 0U;
static volatile bool       g_plc_hal_stationIdSavePending = false;

static uint32_t unit_config_crc32(const PlcEepromUnitConfig_t *p_rec);
static uint32_t unit_config_ext_crc32(const PlcEepromUnitConfigExt_t *p_rec);

static ProtMqttConfig_t   g_plc_hal_mqttCfg;
static PlcEepromMqttMap_t g_plc_hal_mqttMapStage;      /* page staging + EEPROM image */
static uint8_t            g_plc_hal_mqttMapTotal = 0U;
static uint8_t            g_plc_hal_mqttMapNext  = 0U;
static bool               g_plc_hal_mqttMapStaging = false;

typedef struct {
    volatile uint8_t  active;
    volatile uint32_t periodMs;
    volatile uint32_t onMs;
    volatile uint32_t counterMs;
} PlcSoftPwmSlot_t;

static PlcSoftPwmSlot_t g_plc_hal_softPwm[PLC_DIO_MAX_INDEX];
static float            g_plc_hal_timFreqHz[4] = {0.0f, 0.0f, 0.0f, 0.0f}; /* 0:TIM1, 1:TIM3, 2:TIM4, 3:TIM8 */
static uint16_t         g_plc_hal_timActiveMask[4] = {0U, 0U, 0U, 0U};
static bool             g_plc_hal_safeOutputsApplied = false;

static int tim_bank_index(TIM_HandleTypeDef *p_htim)
{
    if (p_htim == &htim1) { return 0; }
    if (p_htim == &htim3) { return 1; }
    if (p_htim == &htim4) { return 2; }
    if (p_htim == &htim8) { return 3; }
    return -1;
}

static uint32_t tim_clock_hz(TIM_HandleTypeDef *p_htim)
{
    RCC_ClkInitTypeDef clk = {0};
    uint32_t lat = 0U;
    HAL_RCC_GetClockConfig(&clk, &lat);
    if (p_htim == &htim1 || p_htim == &htim8) {
        uint32_t pclk2 = HAL_RCC_GetPCLK2Freq();
        return (clk.APB2CLKDivider == RCC_HCLK_DIV1) ? pclk2 : (2U * pclk2);
    }
    uint32_t pclk1 = HAL_RCC_GetPCLK1Freq();
    return (clk.APB1CLKDivider == RCC_HCLK_DIV1) ? pclk1 : (2U * pclk1);
}

/* Keeps other tasks from running while interrupts stay on: for GPIO config read-modify-writes and
 * multi-step resets the VM task must not see half done. No-op before the scheduler starts. */
static int32_t task_lock(void)
{
    return (osKernelGetState() == osKernelRunning) ? osKernelLock() : -1;
}

static void task_unlock(int32_t prevLock)
{
    if (prevLock >= 0) {
        (void)osKernelRestoreLock(prevLock);
    }
}

static void ensure_dio_mode(uint16_t dioNum, PlcDioMode_t targetMode)
{
    if (dioNum >= PLC_DIO_MAX_INDEX || kDioMap[dioNum].p_port == NULL) {
        return;
    }
    if (g_plc_hal_dioMode[dioNum] == targetMode) {
        return;
    }

    if (g_plc_hal_dioMode[dioNum] == DIO_MODE_SOFTPWM && targetMode != DIO_MODE_SOFTPWM) {
        g_plc_hal_softPwm[dioNum].active = 0U;
    }

    GPIO_InitTypeDef gpioInit = {0};
    gpioInit.Pin  = kDioMap[dioNum].pin;
    gpioInit.Pull = GPIO_NOPULL;

    int32_t lock = task_lock();
    if (targetMode == DIO_MODE_INPUT) {
        gpioInit.Mode = GPIO_MODE_INPUT;
        HAL_GPIO_Init(kDioMap[dioNum].p_port, &gpioInit);
    } else if (targetMode == DIO_MODE_OUTPUT || targetMode == DIO_MODE_SOFTPWM) {
        gpioInit.Mode  = GPIO_MODE_OUTPUT_PP;
        gpioInit.Speed = GPIO_SPEED_FREQ_LOW;
        HAL_GPIO_Init(kDioMap[dioNum].p_port, &gpioInit);
    } else if (targetMode == DIO_MODE_PWM && kDioMap[dioNum].p_htim != NULL) {
        gpioInit.Mode      = GPIO_MODE_AF_PP;
        gpioInit.Speed     = GPIO_SPEED_FREQ_HIGH;
        gpioInit.Alternate = kDioMap[dioNum].gpioAf;
        HAL_GPIO_Init(kDioMap[dioNum].p_port, &gpioInit);
    } else if (targetMode == DIO_MODE_PWM_ALT && kDioMap[dioNum].p_altHtim != NULL) {
        gpioInit.Mode      = GPIO_MODE_AF_PP;
        gpioInit.Speed     = GPIO_SPEED_FREQ_HIGH;
        gpioInit.Alternate = kDioMap[dioNum].altGpioAf;
        HAL_GPIO_Init(kDioMap[dioNum].p_port, &gpioInit);
    }
    task_unlock(lock);

    g_plc_hal_dioMode[dioNum] = targetMode;
}

typedef struct {
    volatile uint8_t  active;
    volatile uint8_t  dioNum;
    volatile uint8_t  capMode;
    volatile uint8_t  edgeMode;
    volatile uint16_t minPulseUs;
    volatile uint32_t edgeCount;
    volatile uint32_t lastEdgeUs;
    volatile uint32_t riseUs;
    volatile uint32_t lastValUs;
    volatile uint32_t isrHitsThisScan;
    volatile uint8_t  lastGpioState;
    volatile uint8_t  stormOverflow;
} PlcExtiLine_t;

#define PLC_EXTI_STORM_LIMIT_PER_SCAN 500U
static PlcExtiLine_t g_plc_hal_exti[16];

#define PLC_MOTION_ISR_HZ 20000U

typedef struct {
    volatile uint8_t  configured;
    volatile uint8_t  kind;         /* 0 = Coil, 1 = Step/Dir */
    volatile uint8_t  subMode;      /* Coil: bits0..1=seq(0=Full,1=Wave,2=Half), bits2..3=coilCount(3/4/5) | SD: enActiveLow */
    volatile uint8_t  ctrlMode;     /* 0 = Rel, 1 = Abs, 2 = Vel */
    volatile uint8_t  enabled;
    volatile uint8_t  busy;
    volatile uint8_t  done;
    volatile uint8_t  err;
    volatile uint8_t  prevRun;
    volatile uint8_t  holdTorque;
    volatile uint8_t  pins[5];
    volatile int64_t  pos;
    volatile int64_t  targetSteps;  /* Abs target or Rel remaining steps */
    volatile int32_t  relSign;
    volatile float    curSpeedHz;
    volatile float    targetSpeedHz;
    volatile float    accelHz2;
    volatile uint32_t phaseAcc;     /* 32-bit DDS phase accumulator */
    volatile uint8_t  coilPhase;
    volatile uint8_t  stepPinState;
    volatile uint8_t  dirLevel;     /* DIR level last written; PLC_STEPPER_DIR_UNKNOWN after a stop */
} PlcStepperAxis_t;

#define PLC_STEPPER_DIR_UNKNOWN 0xFFU

typedef struct {
    volatile uint8_t  configured;
    volatile uint8_t  hwMode;       /* 0 = HW Timer (TIM3/TIM4), 1 = SW EXTI */
    volatile uint16_t pinA;
    volatile uint16_t pinB;
    volatile int64_t  count;
    volatile int64_t  prevCount;
    volatile uint32_t lastPollMs;
    volatile uint16_t lastHwCnt;
    volatile uint8_t  prevAB;
} PlcEncoderInst_t;

static PlcStepperAxis_t g_plc_hal_steppers[VM_MAX_STEPPER_AXES];
static PlcEncoderInst_t g_plc_hal_encoders[4];
static bool             g_plc_hal_tim5Running = false;

static const uint8_t kCoilFull4[4] = { 0x03U, 0x06U, 0x0CU, 0x09U };
static const uint8_t kCoilWave4[4] = { 0x01U, 0x02U, 0x04U, 0x08U };
static const uint8_t kCoilHalf4[8] = { 0x01U, 0x03U, 0x02U, 0x06U, 0x04U, 0x0CU, 0x08U, 0x09U };
static const uint8_t kCoilFull3[3] = { 0x03U, 0x06U, 0x05U };
static const uint8_t kCoilWave3[3] = { 0x01U, 0x02U, 0x04U };
static const uint8_t kCoilHalf3[6] = { 0x01U, 0x03U, 0x02U, 0x06U, 0x04U, 0x05U };
static const uint8_t kCoilWave5[5] = { 0x01U, 0x02U, 0x04U, 0x08U, 0x10U };
static const uint8_t kCoilFull5[5] = { 0x03U, 0x06U, 0x0CU, 0x18U, 0x11U };
static const uint8_t kCoilHalf5[10]= { 0x01U, 0x03U, 0x02U, 0x06U, 0x04U, 0x0CU, 0x08U, 0x18U, 0x10U, 0x11U };

static inline void fast_dio_write(uint8_t dioNum, uint8_t val)
{
    if (dioNum < PLC_DIO_MAX_INDEX && kDioMap[dioNum].p_port != NULL) {
        kDioMap[dioNum].p_port->BSRR = (val != 0U)
                ? (uint32_t)kDioMap[dioNum].pin
                : ((uint32_t)kDioMap[dioNum].pin << 16U);
    }
}

static void apply_coil_pattern(const PlcStepperAxis_t *ax, uint8_t mask)
{
    uint8_t count = (uint8_t)((ax->subMode >> 2U) & 0x07U);
    if (count < 3U || count > 5U) { count = 4U; }
    for (uint8_t i = 0U; i < count; i++) {
        fast_dio_write(ax->pins[i], (mask >> i) & 0x01U);
    }
}

static uint8_t coil_pattern_for_phase(uint8_t subMode, uint8_t phase, uint8_t *p_period)
{
    uint8_t seq   = (uint8_t)(subMode & 0x03U); /* 0=Full, 1=Wave, 2=Half */
    uint8_t count = (uint8_t)((subMode >> 2U) & 0x07U);
    if (count == 3U) {
        if (seq == 2U) { *p_period = 6U; return kCoilHalf3[phase % 6U]; }
        if (seq == 1U) { *p_period = 3U; return kCoilWave3[phase % 3U]; }
        *p_period = 3U; return kCoilFull3[phase % 3U];
    } else if (count == 5U) {
        if (seq == 2U) { *p_period = 10U; return kCoilHalf5[phase % 10U]; }
        if (seq == 1U) { *p_period = 5U; return kCoilWave5[phase % 5U]; }
        *p_period = 5U; return kCoilFull5[phase % 5U];
    } else {
        if (seq == 2U) { *p_period = 8U; return kCoilHalf4[phase % 8U]; }
        if (seq == 1U) { *p_period = 4U; return kCoilWave4[phase % 4U]; }
        *p_period = 4U; return kCoilFull4[phase % 4U];
    }
}

static void motion_timer_set_running(bool run)
{
    if (run && !g_plc_hal_tim5Running) {
        RCC_ClkInitTypeDef clk = {0};
        uint32_t lat = 0U;
        HAL_RCC_GetClockConfig(&clk, &lat);
        uint32_t pclk1 = HAL_RCC_GetPCLK1Freq();
        uint32_t tim5Clk = (clk.APB1CLKDivider == RCC_HCLK_DIV1) ? pclk1 : (2U * pclk1);

        __HAL_RCC_TIM5_CLK_ENABLE();
        TIM5->CR1  = 0U;
        TIM5->PSC  = 0U;
        TIM5->ARR  = (tim5Clk / PLC_MOTION_ISR_HZ) - 1U;
        TIM5->EGR  = TIM_EGR_UG;
        TIM5->SR   = 0U;
        TIM5->DIER = TIM_DIER_UIE;
        HAL_NVIC_SetPriority(TIM5_IRQn, 2U, 0U);
        HAL_NVIC_EnableIRQ(TIM5_IRQn);
        TIM5->CR1  = TIM_CR1_CEN;
        g_plc_hal_tim5Running = true;
    } else if (!run && g_plc_hal_tim5Running) {
        TIM5->CR1  &= ~TIM_CR1_CEN;
        TIM5->DIER &= ~TIM_DIER_UIE;
        TIM5->SR    = 0U;
        HAL_NVIC_DisableIRQ(TIM5_IRQn);
        g_plc_hal_tim5Running = false;
    }
}

/* Stops every axis but keeps positions, encoder counts and the axis setup: a STOP to RUN is a warm
 * restart (VM RAM kept), and a Web HMI flash write pauses a running program. Only a new program
 * (reset_shield_peripherals) or the block's Rst input zeroes them. */
static void stop_all_motion_axes(void)
{
    motion_timer_set_running(false);
    for (uint8_t i = 0U; i < VM_MAX_STEPPER_AXES; i++) {
        PlcStepperAxis_t *ax = &g_plc_hal_steppers[i];
        if (ax->configured != 0U) {
            ax->busy       = 0U;
            ax->curSpeedHz = 0.0f;
            ax->dirLevel   = PLC_STEPPER_DIR_UNKNOWN;   /* safe-output code may drive DIR low */
            if (ax->kind == 0U) {
                apply_coil_pattern(ax, 0U);
            } else {
                fast_dio_write(ax->pins[0], 0U);
                ax->stepPinState = 0U;
                if (ax->pins[2] < PLC_DIO_MAX_INDEX) {
                    uint8_t enOff = ((ax->subMode & 0x01U) != 0U) ? 1U : 0U;
                    fast_dio_write(ax->pins[2], enOff);
                }
            }
        }
    }
}

static void reset_motion_state(void)
{
    motion_timer_set_running(false);
    memset(g_plc_hal_steppers, 0, sizeof(g_plc_hal_steppers));
    memset(g_plc_hal_encoders, 0, sizeof(g_plc_hal_encoders));
}

void PLC_HAL_MotionTimerIsr(void)
{
    const float dt = 1.0f / (float)PLC_MOTION_ISR_HZ;
    for (uint8_t i = 0U; i < VM_MAX_STEPPER_AXES; i++) {
        PlcStepperAxis_t *ax = &g_plc_hal_steppers[i];
        if (ax->configured == 0U) {
            continue;
        }
        /* Always finish any active STEP high pulse first, even on the tick after the last step
         * or if the axis was disabled/stopped, so STEP never idles high. */
        if (ax->kind == 1U && ax->stepPinState != 0U) {
            fast_dio_write(ax->pins[0], 0U);
            ax->stepPinState = 0U;
        }
        if (ax->enabled == 0U || ax->busy == 0U) {
            continue;
        }

        int32_t stepDir = 1;
        if (ax->ctrlMode == 1U) {
            int64_t rem = ax->targetSteps - ax->pos;
            if (rem == 0) {
                ax->busy = 0U;
                ax->done = 1U;
                ax->curSpeedHz = 0.0f;
                if (ax->kind == 0U && ax->holdTorque == 0U) { apply_coil_pattern(ax, 0U); }
                continue;
            }
            stepDir = (rem > 0) ? 1 : -1;
        } else if (ax->ctrlMode == 0U) {
            if (ax->targetSteps <= 0) {
                ax->busy = 0U;
                ax->done = 1U;
                ax->curSpeedHz = 0.0f;
                if (ax->kind == 0U && ax->holdTorque == 0U) { apply_coil_pattern(ax, 0U); }
                continue;
            }
            stepDir = (ax->relSign >= 0) ? 1 : -1;
        } else {
            stepDir = (ax->relSign >= 0) ? 1 : -1;
        }

        float tgtSpd = ax->targetSpeedHz;
        if (tgtSpd > 10000.0f) { tgtSpd = 10000.0f; }
        if (ax->accelHz2 <= 0.0f) {
            ax->curSpeedHz = tgtSpd;
        } else {
            float dv = ax->accelHz2 * dt;
            if (ax->curSpeedHz < tgtSpd) {
                ax->curSpeedHz += dv;
                if (ax->curSpeedHz > tgtSpd) { ax->curSpeedHz = tgtSpd; }
            } else if (ax->curSpeedHz > tgtSpd) {
                ax->curSpeedHz -= dv;
                if (ax->curSpeedHz < tgtSpd) { ax->curSpeedHz = tgtSpd; }
            }
        }
        if (ax->curSpeedHz <= 0.01f) {
            continue;
        }

        /* Phase increment in 1/2^32 of a step per tick. Float-only: the old double literal
         * pulled software double multiply into this 20 kHz ISR. */
        uint32_t inc = (uint32_t)(ax->curSpeedHz * (4294967296.0f / (float)PLC_MOTION_ISR_HZ));
        uint32_t prevAcc = ax->phaseAcc;
        ax->phaseAcc = prevAcc + inc;
        if (ax->phaseAcc < prevAcc) {
            uint8_t dirLevel = (stepDir > 0) ? 1U : 0U;
            if (ax->kind == 1U && ax->dirLevel != dirLevel) {
                /* DIR changes: set it now and step on the next tick, so the driver gets at least
                 * 50 us of DIR setup (TB6600 / DM542 need about 5 us). */
                fast_dio_write(ax->pins[1], dirLevel);
                ax->dirLevel = dirLevel;
                ax->phaseAcc = 0xFFFFFFFFU;
                continue;
            }
            /* Step pulse! */
            if (ax->kind == 0U) {
                uint8_t period = 4U;
                coil_pattern_for_phase(ax->subMode, ax->coilPhase, &period);
                if (stepDir > 0) {
                    ax->coilPhase = (uint8_t)((ax->coilPhase + 1U) % period);
                } else {
                    ax->coilPhase = (uint8_t)((ax->coilPhase + period - 1U) % period);
                }
                uint8_t pat = coil_pattern_for_phase(ax->subMode, ax->coilPhase, &period);
                apply_coil_pattern(ax, pat);
            } else {
                fast_dio_write(ax->pins[0], 1U);
                ax->stepPinState = 1U;
            }
            ax->pos += stepDir;
            if (ax->ctrlMode == 0U && ax->targetSteps > 0) {
                ax->targetSteps--;
                if (ax->targetSteps == 0 && ax->kind == 0U) {
                    ax->busy = 0U;
                    ax->done = 1U;
                    ax->curSpeedHz = 0.0f;
                    if (ax->holdTorque == 0U) { apply_coil_pattern(ax, 0U); }
                }
            } else if (ax->ctrlMode == 1U && ax->pos == ax->targetSteps && ax->kind == 0U) {
                ax->busy = 0U;
                ax->done = 1U;
                ax->curSpeedHz = 0.0f;
                if (ax->holdTorque == 0U) { apply_coil_pattern(ax, 0U); }
            }
        }
    }
}

static bool hal_stepper_update(uint8_t axisIdx, uint8_t kind, uint8_t subMode, uint8_t ctrlMode,
                               uint8_t enabled, uint8_t run, uint8_t dir, uint8_t hold, uint8_t rst,
                               int64_t target, float speedHz, float accelHz2,
                               const uint8_t *p_pins5,
                               int64_t *p_pos, uint8_t *p_busy, uint8_t *p_done, uint8_t *p_err)
{
    if (axisIdx >= VM_MAX_STEPPER_AXES || p_pins5 == NULL) {
        if (p_err != NULL) { *p_err = 1U; }
        return false;
    }
    PlcStepperAxis_t *ax = &g_plc_hal_steppers[axisIdx];

    if (ax->configured == 0U || ax->kind != kind || memcmp((const void *)ax->pins, p_pins5, 5U) != 0) {
        if (ax->configured != 0U && ax->kind == 1U && ax->stepPinState != 0U) {
            fast_dio_write(ax->pins[0], 0U);
            ax->stepPinState = 0U;
        }
        uint8_t nPins = (kind == 0U) ? 5U : 3U;
        for (uint8_t i = 0U; i < nPins; i++) {
            if (p_pins5[i] < PLC_DIO_MAX_INDEX && kDioMap[p_pins5[i]].p_port != NULL) {
                ensure_dio_mode(p_pins5[i], DIO_MODE_OUTPUT);
                uint8_t initVal = (kind == 1U && i == 2U && (subMode & 0x01U) != 0U) ? 1U : 0U;
                fast_dio_write(p_pins5[i], initVal);
            }
        }
        __disable_irq();
        memset(ax, 0, sizeof(*ax));
        memcpy((void *)ax->pins, p_pins5, 5U);
        ax->kind       = kind;
        ax->subMode    = subMode;
        ax->ctrlMode   = ctrlMode;
        ax->configured = 1U;
        __enable_irq();
    }

    if (rst != 0U) {
        __disable_irq();
        ax->pos = 0;
        ax->done = 0U;
        __enable_irq();
    }

    bool pinErr = false;
    if (kind == 0U) {
        uint8_t c = (uint8_t)((subMode >> 2U) & 0x07U);
        if (c < 3U || c > 5U) { c = 4U; }
        for (uint8_t i = 0U; i < c; i++) {
            if (ax->pins[i] >= PLC_DIO_MAX_INDEX || kDioMap[ax->pins[i]].p_port == NULL) { pinErr = true; }
        }
    } else {
        if (ax->pins[0] >= PLC_DIO_MAX_INDEX || kDioMap[ax->pins[0]].p_port == NULL ||
            ax->pins[1] >= PLC_DIO_MAX_INDEX || kDioMap[ax->pins[1]].p_port == NULL) {
            pinErr = true;
        }
    }

    if (enabled == 0U || pinErr) {
        __disable_irq();
        ax->enabled = 0U;
        ax->busy = 0U;
        ax->curSpeedHz = 0.0f;
        if (kind == 1U && ax->stepPinState != 0U) {
            fast_dio_write(ax->pins[0], 0U);
            ax->stepPinState = 0U;
        }
        __enable_irq();
        if (kind == 0U) {
            apply_coil_pattern(ax, 0U);
        } else if (ax->pins[2] < PLC_DIO_MAX_INDEX) {
            fast_dio_write(ax->pins[2], ((subMode & 0x01U) != 0U) ? 1U : 0U);
        }
    } else {
        if (kind == 1U && ax->pins[2] < PLC_DIO_MAX_INDEX) {
            fast_dio_write(ax->pins[2], ((subMode & 0x01U) != 0U) ? 0U : 1U);
        }
        ax->enabled       = 1U;
        ax->subMode       = subMode;
        ax->ctrlMode      = ctrlMode;
        ax->holdTorque    = hold;
        ax->targetSpeedHz = (speedHz > 0.0f && !isnan(speedHz) && !isinf(speedHz)) ? speedHz : 0.0f;
        ax->accelHz2      = (accelHz2 > 0.0f && !isnan(accelHz2) && !isinf(accelHz2)) ? accelHz2 : 0.0f;

        if (ctrlMode == 2U) {
            /* Velocity mode */
            __disable_irq();
            ax->relSign = (dir != 0U) ? -1 : 1;
            ax->busy    = (run != 0U && ax->targetSpeedHz > 0.0f) ? 1U : 0U;
            ax->done    = 0U;
            if (ax->busy == 0U) {
                ax->curSpeedHz = 0.0f;
                if (kind == 1U && ax->stepPinState != 0U) {
                    fast_dio_write(ax->pins[0], 0U);
                    ax->stepPinState = 0U;
                }
            }
            __enable_irq();
        } else if (ctrlMode == 1U) {
            /* Absolute position mode: 64-bit target and pos are shared with the TIM5 ISR */
            __disable_irq();
            ax->targetSteps = target;
            bool atTarget   = (ax->pos == target);
            if (run != 0U && !atTarget && ax->targetSpeedHz > 0.0f) {
                ax->busy = 1U;
                ax->done = 0U;
            } else if (run == 0U || ax->targetSpeedHz <= 0.0f) {
                ax->busy       = 0U;
                ax->curSpeedHz = 0.0f;
                if (kind == 1U && ax->stepPinState != 0U) {
                    fast_dio_write(ax->pins[0], 0U);
                    ax->stepPinState = 0U;
                }
            }
            __enable_irq();
        } else {
            /* Relative steps on rising edge of Run */
            if (run != 0U && ax->prevRun == 0U && target != 0 && ax->targetSpeedHz > 0.0f) {
                __disable_irq();
                ax->targetSteps = (target < 0) ? -target : target;
                ax->relSign     = (target < 0 || dir != 0U) ? -1 : 1;
                ax->busy        = 1U;
                ax->done        = 0U;
                __enable_irq();
            } else if (run == 0U && ax->busy == 0U) {
                ax->done = 0U;
            }
        }
        ax->prevRun = run;

        if (kind == 0U && ax->busy == 0U) {
            if (hold != 0U) {
                uint8_t period = 4U;
                apply_coil_pattern(ax, coil_pattern_for_phase(subMode, ax->coilPhase, &period));
            } else {
                apply_coil_pattern(ax, 0U);
            }
        }
    }

    bool anyBusy = false;
    for (uint8_t i = 0U; i < VM_MAX_STEPPER_AXES; i++) {
        if (g_plc_hal_steppers[i].configured != 0U && g_plc_hal_steppers[i].busy != 0U) {
            anyBusy = true;
            break;
        }
    }
    motion_timer_set_running(anyBusy);

    __disable_irq();
    int64_t posSnap = ax->pos;
    uint8_t bsySnap = ax->busy;
    uint8_t dnSnap  = ax->done;
    __enable_irq();

    if (p_pos  != NULL) { *p_pos  = posSnap; }
    if (p_busy != NULL) { *p_busy = bsySnap; }
    if (p_done != NULL) { *p_done = dnSnap; }
    if (p_err  != NULL) { *p_err  = pinErr ? 1U : 0U; }
    return !pinErr;
}

static bool hal_encoder_poll(uint8_t encIdx, uint8_t mode, uint16_t pinA, uint16_t pinB,
                             uint8_t rst, int64_t *p_cnt, int32_t *p_vel)
{
    if (encIdx >= 4U || pinA >= PLC_DIO_MAX_INDEX || pinB >= PLC_DIO_MAX_INDEX ||
        kDioMap[pinA].p_port == NULL || kDioMap[pinB].p_port == NULL) {
        return false;
    }
    PlcEncoderInst_t *e = &g_plc_hal_encoders[encIdx];
    bool wantHw = (mode == 0U) && ((pinA == 4U && pinB == 5U) || (pinA == 9U && pinB == 10U));

    if (e->configured == 0U || e->pinA != pinA || e->pinB != pinB || e->hwMode != (wantHw ? 1U : 0U)) {
        memset(e, 0, sizeof(*e));
        e->pinA   = pinA;
        e->pinB   = pinB;
        e->hwMode = wantHw ? 1U : 0U;
        e->lastPollMs = HAL_GetTick();
        if (wantHw) {
            TIM_TypeDef *tim = (pinA == 4U) ? TIM4 : TIM3;
            uint8_t af       = (pinA == 4U) ? GPIO_AF2_TIM4 : GPIO_AF2_TIM3;
            GPIO_InitTypeDef gi = {0};
            gi.Mode      = GPIO_MODE_AF_PP;
            gi.Pull      = GPIO_PULLUP;
            gi.Speed     = GPIO_SPEED_FREQ_HIGH;
            gi.Alternate = af;
            int32_t lock = task_lock();
            gi.Pin       = kDioMap[pinA].pin;
            HAL_GPIO_Init(kDioMap[pinA].p_port, &gi);
            gi.Pin       = kDioMap[pinB].pin;
            HAL_GPIO_Init(kDioMap[pinB].p_port, &gi);
            task_unlock(lock);
            g_plc_hal_dioMode[pinA] = DIO_MODE_ENCODER_AF;
            g_plc_hal_dioMode[pinB] = DIO_MODE_ENCODER_AF;

            tim->CR1   = 0U;
            tim->SMCR  = TIM_ENCODERMODE_TI12;
            tim->CCMR1 = TIM_CCMR1_CC1S_0 | TIM_CCMR1_CC2S_0 | (0x04U << TIM_CCMR1_IC1F_Pos) | (0x04U << TIM_CCMR1_IC2F_Pos);
            tim->CCER  = 0U;
            tim->PSC   = 0U;
            tim->ARR   = 0xFFFFU;
            tim->CNT   = 0U;
            tim->CR1   = TIM_CR1_CEN;
            e->lastHwCnt = 0U;
        } else {
            ensure_dio_mode(pinA, DIO_MODE_INPUT);
            ensure_dio_mode(pinB, DIO_MODE_INPUT);
            uint8_t a = (HAL_GPIO_ReadPin(kDioMap[pinA].p_port, kDioMap[pinA].pin) == GPIO_PIN_SET) ? 1U : 0U;
            uint8_t b = (HAL_GPIO_ReadPin(kDioMap[pinB].p_port, kDioMap[pinB].pin) == GPIO_PIN_SET) ? 1U : 0U;
            e->prevAB = (uint8_t)((a << 1U) | b);
        }
        e->configured = 1U;
    }

    if (rst != 0U) {
        e->count = 0;
        e->prevCount = 0;
        if (e->hwMode != 0U) {
            TIM_TypeDef *tim = (pinA == 4U) ? TIM4 : TIM3;
            tim->CNT = 0U;
            e->lastHwCnt = 0U;
        }
    }

    if (e->hwMode != 0U) {
        TIM_TypeDef *tim = (pinA == 4U) ? TIM4 : TIM3;
        uint16_t cur = (uint16_t)tim->CNT;
        int16_t delta = (int16_t)(cur - e->lastHwCnt);
        e->lastHwCnt = cur;
        e->count += (int64_t)delta;
    } else {
        static const int8_t kQuadLut[16] = { 0, -1, 1, 0, 1, 0, 0, -1, -1, 0, 0, 1, 0, 1, -1, 0 };
        uint8_t a = (HAL_GPIO_ReadPin(kDioMap[pinA].p_port, kDioMap[pinA].pin) == GPIO_PIN_SET) ? 1U : 0U;
        uint8_t b = (HAL_GPIO_ReadPin(kDioMap[pinB].p_port, kDioMap[pinB].pin) == GPIO_PIN_SET) ? 1U : 0U;
        uint8_t ab = (uint8_t)((a << 1U) | b);
        uint8_t idx = (uint8_t)((e->prevAB << 2U) | ab);
        e->count += (int64_t)kQuadLut[idx];
        e->prevAB = ab;
    }

    uint32_t nowMs = HAL_GetTick();
    uint32_t dtMs  = nowMs - e->lastPollMs;
    int32_t vel    = 0;
    if (dtMs > 0U) {
        int64_t dCnt = e->count - e->prevCount;
        vel = (int32_t)((dCnt * 1000LL) / (int64_t)dtMs);
        if (dtMs >= 50U) {
            e->prevCount  = e->count;
            e->lastPollMs = nowMs;
        }
    }

    if (p_cnt != NULL) { *p_cnt = e->count; }
    if (p_vel != NULL) { *p_vel = vel; }
    return true;
}

static uint8_t exti_line_from_pin(uint16_t pin)
{
    for (uint8_t i = 0U; i < 16U; i++) {
        if (pin == (uint16_t)(1U << i)) {
            return i;
        }
    }
    return 0xFFU;
}

static IRQn_Type exti_irqn_for_line(uint8_t line)
{
    switch (line) {
        case 0U: return EXTI0_IRQn;
        case 1U: return EXTI1_IRQn;
        case 2U: return EXTI2_IRQn;
        case 3U: return EXTI3_IRQn;
        case 4U: return EXTI4_IRQn;
        default: return (line <= 9U) ? EXTI9_5_IRQn : EXTI15_10_IRQn;
    }
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    uint8_t line = exti_line_from_pin(GPIO_Pin);
    if (line >= 16U) {
        return;
    }
    PlcExtiLine_t *p = &g_plc_hal_exti[line];
    if (p->active == 0U || p->dioNum >= PLC_DIO_MAX_INDEX || kDioMap[p->dioNum].p_port == NULL) {
        return;
    }

    /* Storm protection: mask EXTI line immediately if a noisy pin floods the CPU */
    p->isrHitsThisScan++;
    if (p->isrHitsThisScan >= PLC_EXTI_STORM_LIMIT_PER_SCAN) {
        EXTI->IMR &= ~(uint32_t)GPIO_Pin;
        p->stormOverflow = 1U;
        return;
    }

    uint32_t nowUs = HW_DWT_Micros();
    uint32_t dtUs  = nowUs - p->lastEdgeUs;
    if (p->minPulseUs > 0U && p->lastEdgeUs != 0U && dtUs < (uint32_t)p->minPulseUs) {
        return;
    }

    uint8_t gpioState = (HAL_GPIO_ReadPin(kDioMap[p->dioNum].p_port, GPIO_Pin) == GPIO_PIN_SET) ? 1U : 0U;
    p->lastGpioState = gpioState;

    if (p->capMode == 0U) {
        /* PULSE_WIDTH_US: measure high pulse (RISING -> FALLING) */
        if (gpioState != 0U) {
            p->riseUs = nowUs;
        } else if (p->riseUs != 0U) {
            p->lastValUs = nowUs - p->riseUs;
            p->edgeCount++;
        }
    } else if (p->capMode == 3U) {
        /* PERIOD_US: measure edge-to-edge period */
        if (p->lastEdgeUs != 0U) {
            p->lastValUs = dtUs;
        }
        p->edgeCount++;
    } else {
        /* EDGE_COUNT (1) or GPIO_STATE (2) */
        p->edgeCount++;
    }
    p->lastEdgeUs = nowUs;
}

static bool hal_int_capture_poll(uint16_t dioNum, uint8_t capMode, uint8_t edgeMode, uint16_t minPulseUs,
                                 uint32_t *p_edgeCount, uint32_t *p_lastValUs, uint8_t *p_gpioState, uint8_t *p_overflow)
{
    if (dioNum >= PLC_DIO_MAX_INDEX || kDioMap[dioNum].p_port == NULL) {
        return false;
    }
    uint8_t line = exti_line_from_pin(kDioMap[dioNum].pin);
    if (line >= 16U) {
        return false;
    }
    PlcExtiLine_t *p = &g_plc_hal_exti[line];
    uint32_t targetItMode = (capMode == 0U || edgeMode == 2U)
            ? GPIO_MODE_IT_RISING_FALLING
            : ((edgeMode == 1U) ? GPIO_MODE_IT_FALLING : GPIO_MODE_IT_RISING);

    if (g_plc_hal_dioMode[dioNum] != DIO_MODE_EXTI || p->active == 0U ||
        p->dioNum != (uint8_t)dioNum || p->capMode != capMode || p->edgeMode != edgeMode) {
        GPIO_InitTypeDef gpioInit = {0};
        gpioInit.Pin  = kDioMap[dioNum].pin;
        gpioInit.Mode = targetItMode;
        gpioInit.Pull = GPIO_NOPULL;
        int32_t lock = task_lock();
        HAL_GPIO_Init(kDioMap[dioNum].p_port, &gpioInit);
        task_unlock(lock);
        g_plc_hal_dioMode[dioNum] = DIO_MODE_EXTI;

        __disable_irq();
        memset(p, 0, sizeof(*p));
        p->active        = 1U;
        p->dioNum        = (uint8_t)dioNum;
        p->capMode       = capMode;
        p->edgeMode      = edgeMode;
        p->minPulseUs    = minPulseUs;
        p->lastGpioState = (HAL_GPIO_ReadPin(kDioMap[dioNum].p_port, kDioMap[dioNum].pin) == GPIO_PIN_SET) ? 1U : 0U;
        __enable_irq();

        IRQn_Type irqn = exti_irqn_for_line(line);
        HAL_NVIC_SetPriority(irqn, 3U, 0U);
        HAL_NVIC_EnableIRQ(irqn);
    } else {
        p->minPulseUs = minPulseUs;
    }

    __disable_irq();
    uint32_t edges = p->edgeCount;
    uint32_t valUs = p->lastValUs;
    uint8_t  gSt   = p->lastGpioState;
    uint8_t  ovf   = p->stormOverflow;
    p->edgeCount       = 0U;
    p->isrHitsThisScan = 0U;
    p->stormOverflow   = 0U;
    __enable_irq();

    if (ovf != 0U) {
        /* Re-arm EXTI line after storm window cleared for next scan */
        EXTI->PR   = (uint32_t)kDioMap[dioNum].pin;
        EXTI->IMR |= (uint32_t)kDioMap[dioNum].pin;
    }

    if (p_edgeCount != NULL) { *p_edgeCount = edges; }
    if (p_lastValUs != NULL) { *p_lastValUs = valUs; }
    if (p_gpioState != NULL) { *p_gpioState = gSt; }
    if (p_overflow != NULL)  { *p_overflow  = ovf; }
    return true;
}

static uint8_t hal_di_read(uint16_t channel)
{
    if (channel >= PLC_DIO_MAX_INDEX || kDioMap[channel].p_port == NULL) {
        return 0U;
    }
    if (g_plc_hal_dioMode[channel] != DIO_MODE_INPUT) {
        ensure_dio_mode(channel, DIO_MODE_INPUT);
    }
    return ((kDioMap[channel].p_port->IDR & kDioMap[channel].pin) != 0U) ? 1U : 0U;
}

static void hal_do_write(uint16_t channel, uint8_t val)
{
    if (channel >= PLC_DIO_MAX_INDEX || kDioMap[channel].p_port == NULL) {
        return;
    }
    if (g_plc_hal_dioMode[channel] != DIO_MODE_OUTPUT) {
        ensure_dio_mode(channel, DIO_MODE_OUTPUT);
    }
    kDioMap[channel].p_port->BSRR = (val != 0U) ? (uint32_t)kDioMap[channel].pin
                                                : ((uint32_t)kDioMap[channel].pin << 16U);
}

static int32_t hal_ai_read(uint16_t channel)
{
    if (channel >= PLC_ADC_COUNT) {
        return 0;
    }
    return (int32_t)plc_adc_raw[channel];
}

static void hal_ao_write(uint16_t channel, int32_t val)
{
    int32_t clamped = val;
    if (clamped < 0)         { clamped = 0; }
    else if (clamped > 4095) { clamped = 4095; }

    if (channel == 0U) {
        HAL_DAC_SetValue(&hdac, DAC_CHANNEL_1, DAC_ALIGN_12B_R, (uint32_t)clamped);
    } else if (channel == 1U) {
        HAL_DAC_SetValue(&hdac, DAC_CHANNEL_2, DAC_ALIGN_12B_R, (uint32_t)clamped);
    }
}

void PLC_HAL_SoftPwmTick1ms(void)
{
    for (uint16_t ch = 2U; ch < PLC_DIO_MAX_INDEX; ch++) {
        PlcSoftPwmSlot_t *p = &g_plc_hal_softPwm[ch];
        if (p->active == 0U || kDioMap[ch].p_port == NULL) {
            continue;
        }
        uint32_t period = p->periodMs;
        if (period == 0U) {
            continue;
        }
        uint32_t cnt = p->counterMs;
        uint32_t on  = p->onMs;
        if (cnt < on) {
            kDioMap[ch].p_port->BSRR = (uint32_t)kDioMap[ch].pin;
        } else {
            kDioMap[ch].p_port->BSRR = ((uint32_t)kDioMap[ch].pin << 16U);
        }
        cnt++;
        if (cnt >= period) {
            cnt = 0U;
        }
        p->counterMs = cnt;
    }
}

static void stop_all_pwm_outputs(void)
{
    for (uint16_t ch = 0U; ch < PLC_DIO_MAX_INDEX; ch++) {
        g_plc_hal_softPwm[ch].active    = 0U;
        g_plc_hal_softPwm[ch].onMs      = 0U;
        g_plc_hal_softPwm[ch].counterMs = 0U;
    }
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, 0U);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, 0U);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0U);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, 0U);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, 0U);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, 0U);
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, 0U);
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_2, 0U);
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, 0U);
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_4, 0U);
    __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_1, 0U);
    __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_2, 0U);
    __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_3, 0U);
    __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_4, 0U);
    for (int i = 0; i < 4; i++) {
        g_plc_hal_timFreqHz[i]     = 0.0f;
        g_plc_hal_timActiveMask[i] = 0U;
    }
}

/* A hardware encoder (hal_encoder_poll) turns TIM3/TIM4 into an input-capture counter. Once no
 * encoder uses the timer, put back what MX_TIMx_Init and HAL_TIM_PWM_Start set up: PWM1 with
 * preload on all four channels, outputs enabled, internal clock. */
static void pwm_timer_restore_after_encoder(TIM_HandleTypeDef *p_htim)
{
    TIM_TypeDef *tim = p_htim->Instance;
    if ((tim != TIM3 && tim != TIM4) || (tim->SMCR & TIM_SMCR_SMS) == 0U) {
        return;
    }
    for (uint8_t i = 0U; i < 4U; i++) {
        const PlcEncoderInst_t *e = &g_plc_hal_encoders[i];
        if (e->configured != 0U && e->hwMode != 0U && ((e->pinA == 4U) ? TIM4 : TIM3) == tim) {
            return;
        }
    }
    const uint32_t ocPwm1 = TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1M_1 | TIM_CCMR1_OC1PE |
                            TIM_CCMR1_OC2M_2 | TIM_CCMR1_OC2M_1 | TIM_CCMR1_OC2PE;
    tim->CR1   = 0U;
    tim->SMCR  = 0U;
    tim->CCMR1 = ocPwm1;
    tim->CCMR2 = ocPwm1;   /* same bit layout for CH3/CH4 */
    tim->CCR1  = 0U;
    tim->CCR2  = 0U;
    tim->CCR3  = 0U;
    tim->CCR4  = 0U;
    tim->CCER  = TIM_CCER_CC1E | TIM_CCER_CC2E | TIM_CCER_CC3E | TIM_CCER_CC4E;
    tim->CNT   = 0U;
    tim->CR1   = TIM_CR1_ARPE | TIM_CR1_CEN;
    int bi = tim_bank_index(p_htim);
    if (bi >= 0) {
        g_plc_hal_timFreqHz[bi] = -1.0f;   /* PSC/ARR hold encoder values: force a recompute */
    }
}

static uint8_t hal_pwm_set(uint16_t channel, uint8_t modeFlags, float freqHz, float dutyPct, uint8_t enabled)
{
    uint16_t dioNum = channel;
    if ((modeFlags & VM_PWM_FLAG_DIRECT_DIO) == 0U && channel < PLC_PWM_COUNT) {
        dioNum = kPwmIndexToDio[channel];
    }
    if (dioNum >= PLC_DIO_MAX_INDEX || kDioMap[dioNum].p_port == NULL) {
        return 0U;
    }

    bool isSoft = ((modeFlags & VM_PWM_FLAG_SOFT) != 0U);

    if (isnan(dutyPct) || isinf(dutyPct)) { dutyPct = 0.0f; }
    if (isnan(freqHz)  || isinf(freqHz))  { freqHz  = 0.0f; }

    float clamped = dutyPct;
    if (clamped < 0.0f)        { clamped = 0.0f; }
    else if (clamped > 100.0f) { clamped = 100.0f; }

    /* Software PWM mode (any valid DO2..DO27, 0.05..20 Hz) */
    if (isSoft) {
        PlcSoftPwmSlot_t *p = &g_plc_hal_softPwm[dioNum];
        if (enabled == 0U || freqHz <= 0.0f) {
            if (p->active != 0U) {
                p->active    = 0U;
                p->onMs      = 0U;
                p->counterMs = 0U;
                HAL_GPIO_WritePin(kDioMap[dioNum].p_port, kDioMap[dioNum].pin, GPIO_PIN_RESET);
            }
            return 0U;
        }
        ensure_dio_mode(dioNum, DIO_MODE_SOFTPWM);
        float fClamped = freqHz;
        if (fClamped < 0.05f) { fClamped = 0.05f; }
        if (fClamped > 20.0f) { fClamped = 20.0f; }
        uint32_t periodMs = (uint32_t)lroundf(1000.0f / fClamped);
        if (periodMs < 50U)    { periodMs = 50U; }
        if (periodMs > 20000U) { periodMs = 20000U; }
        uint32_t onMs = (clamped <= 0.0f) ? 0U :
                        (clamped >= 100.0f) ? periodMs :
                        (uint32_t)lroundf((clamped / 100.0f) * (float)periodMs);
        p->periodMs = periodMs;
        p->onMs     = onMs;
        p->active   = 1U;
        return (clamped > 0.0f) ? 1U : 0U;
    }

    /* Hardware Timer PWM mode */
    if (kDioMap[dioNum].p_htim == NULL) {
        return 0U;
    }

    /* When disabled or freqHz <= 0, turn off output cleanly WITHOUT hijacking GPIO or clobbering ARR */
    if (enabled == 0U || freqHz <= 0.0f) {
        if (g_plc_hal_dioMode[dioNum] == DIO_MODE_PWM) {
            __HAL_TIM_SET_COMPARE(kDioMap[dioNum].p_htim, kDioMap[dioNum].timChannel, 0U);
            int bi = tim_bank_index(kDioMap[dioNum].p_htim);
            if (bi >= 0) { g_plc_hal_timActiveMask[bi] &= (uint16_t)~(1U << (dioNum & 0x0FU)); }
        } else if (g_plc_hal_dioMode[dioNum] == DIO_MODE_PWM_ALT && kDioMap[dioNum].p_altHtim != NULL) {
            __HAL_TIM_SET_COMPARE(kDioMap[dioNum].p_altHtim, kDioMap[dioNum].altTimChannel, 0U);
            int bi = tim_bank_index(kDioMap[dioNum].p_altHtim);
            if (bi >= 0) { g_plc_hal_timActiveMask[bi] &= (uint16_t)~(1U << (dioNum & 0x0FU)); }
        }
        return 0U;
    }

    /* Select primary timer or alternate timer (TIM8 on DIO9..12) to avoid frequency conflicts */
    TIM_HandleTypeDef *p_htim     = kDioMap[dioNum].p_htim;
    uint32_t           timChannel = kDioMap[dioNum].timChannel;
    PlcDioMode_t       pwmMode    = DIO_MODE_PWM;

    if (kDioMap[dioNum].p_altHtim != NULL) {
        int primIdx = tim_bank_index(p_htim);
        int altIdx  = tim_bank_index(kDioMap[dioNum].p_altHtim);
        uint16_t pinBit = (uint16_t)(1U << (dioNum & 0x0FU));
        bool primBusyOther = (primIdx >= 0) && ((g_plc_hal_timActiveMask[primIdx] & ~pinBit) != 0U);
        bool primMatches   = (primIdx >= 0) && (fabsf(g_plc_hal_timFreqHz[primIdx] - freqHz) <= (freqHz * 0.002f + 0.05f));
        bool altFreeOrMatch = (altIdx >= 0) &&
            (((g_plc_hal_timActiveMask[altIdx] & ~pinBit) == 0U) ||
             (fabsf(g_plc_hal_timFreqHz[altIdx] - freqHz) <= (freqHz * 0.002f + 0.05f)));
        if (primBusyOther && !primMatches && altFreeOrMatch) {
            p_htim     = kDioMap[dioNum].p_altHtim;
            timChannel = kDioMap[dioNum].altTimChannel;
            pwmMode    = DIO_MODE_PWM_ALT;
            if (primIdx >= 0) { g_plc_hal_timActiveMask[primIdx] &= (uint16_t)~pinBit; }
        } else if (altIdx >= 0) {
            g_plc_hal_timActiveMask[altIdx] &= (uint16_t)~pinBit;
        }
    }

    pwm_timer_restore_after_encoder(p_htim);
    ensure_dio_mode(dioNum, pwmMode);

    int bankIdx = tim_bank_index(p_htim);
    if (bankIdx >= 0) {
        g_plc_hal_timActiveMask[bankIdx] |= (uint16_t)(1U << (dioNum & 0x0FU));
    }

    /* Recompute PSC and ARR only when frequency actually changes (ARPE = 1 prevents glitches) */
    if (bankIdx < 0 || fabsf(g_plc_hal_timFreqHz[bankIdx] - freqHz) > (freqHz * 0.0005f + 0.01f)) {
        uint32_t clkHz = tim_clock_hz(p_htim);
        /* Float keeps ~6e-8 relative error, far below the crystal's tolerance. */
        float rawTicks = (float)clkHz / freqHz;
        if (rawTicks < 2.0f) { rawTicks = 2.0f; }
        if (rawTicks > (65536.0f * 65535.0f)) { rawTicks = 65536.0f * 65535.0f; }
        uint64_t totalTicks = (uint64_t)(rawTicks + 0.5f);
        /* Keep periodTicks <= 65535 so ARR <= 65534 and ARR+1 (100% duty) never overflows 16-bit CCR */
        uint32_t psc = (uint32_t)((totalTicks - 1ULL) / 65535ULL);
        if (psc > 65535U) { psc = 65535U; }
        uint32_t periodTicks = (uint32_t)((totalTicks + ((uint64_t)(psc + 1U) / 2ULL)) / (uint64_t)(psc + 1U));
        if (periodTicks < 2U)     { periodTicks = 2U; }
        if (periodTicks > 65535U) { periodTicks = 65535U; }
        uint32_t arr = periodTicks - 1U;

        uint32_t oldPsc = p_htim->Instance->PSC;
        __HAL_TIM_SET_PRESCALER(p_htim, psc);
        __HAL_TIM_SET_AUTORELOAD(p_htim, arr);
        if (oldPsc != psc) {
            p_htim->Instance->EGR = TIM_EGR_UG;
        }
        if (bankIdx >= 0) {
            g_plc_hal_timFreqHz[bankIdx] = freqHz;
        }
    }

    uint32_t arr = __HAL_TIM_GET_AUTORELOAD(p_htim);
    uint32_t compare;
    if (clamped <= 0.0f) {
        compare = 0U;
    } else if (clamped >= 100.0f) {
        compare = arr + 1U; /* True 100.0% DC HIGH in PWM1 upcounting mode */
    } else {
        compare = (uint32_t)lroundf((clamped / 100.0f) * (float)(arr + 1U));
        if (compare > (arr + 1U)) { compare = arr + 1U; }
    }
    __HAL_TIM_SET_COMPARE(p_htim, timChannel, compare);
    return (clamped > 0.0f) ? 1U : 0U;
}

static uint32_t hal_time_micros(void)
{
    return HW_DWT_Micros();
}

static int64_t rtc_days_from_civil(int32_t y, uint32_t m, uint32_t d)
{
    y -= (m <= 2U) ? 1 : 0;
    int64_t era = (y >= 0 ? y : y - 399) / 400;
    uint32_t yoe = (uint32_t)(y - (int32_t)(era * 400));
    uint32_t doy = (153U * (m + (m > 2U ? (uint32_t)-3 : 9U)) + 2U) / 5U + d - 1U;
    uint32_t doe = yoe * 365U + yoe / 4U - yoe / 100U + doy;
    return era * 146097 + (int64_t)doe - 719468;
}

static void rtc_civil_from_days(int64_t z, int32_t *p_y, uint32_t *p_m, uint32_t *p_d)
{
    z += 719468;
    int64_t era = (z >= 0 ? z : z - 146096) / 146097;
    uint32_t doe = (uint32_t)(z - era * 146097);
    uint32_t yoe = (doe - doe / 1460U + doe / 36524U - doe / 146096U) / 365U;
    int64_t y = (int64_t)yoe + era * 400;
    uint32_t doy = doe - (365U * yoe + yoe / 4U - yoe / 100U);
    uint32_t mp = (5U * doy + 2U) / 153U;
    *p_d = doy - (153U * mp + 2U) / 5U + 1U;
    *p_m = mp + (mp < 10U ? 3U : (uint32_t)-9);
    *p_y = (int32_t)(y + (*p_m <= 2U ? 1 : 0));
}

static int64_t hal_rtc_unix_sec(void)
{
    RTC_TimeTypeDef sTime = {0};
    RTC_DateTypeDef sDate = {0};
    // STM32F4 shadow registers require reading Date immediately after Time
    HAL_RTC_GetTime(&hrtc, &sTime, RTC_FORMAT_BIN);
    HAL_RTC_GetDate(&hrtc, &sDate, RTC_FORMAT_BIN);
    int32_t year = 2000 + (int32_t)sDate.Year;
    uint32_t mon = (sDate.Month >= 1U && sDate.Month <= 12U) ? sDate.Month : 1U;
    uint32_t day = (sDate.Date >= 1U && sDate.Date <= 31U) ? sDate.Date : 1U;
    int64_t days = rtc_days_from_civil(year, mon, day);
    return days * 86400 + (int64_t)sTime.Hours * 3600 + (int64_t)sTime.Minutes * 60 + (int64_t)sTime.Seconds;
}

static bool hal_rtc_set_unix_sec(int64_t unixSec)
{
    if (unixSec < 946684800LL) { // Before 2000-01-01 00:00:00 UTC (STM32 RTC base year 2000)
        return false;
    }
    int64_t days = unixSec / 86400;
    int64_t rem  = unixSec % 86400;
    int32_t yr   = 2000;
    uint32_t mon = 1U;
    uint32_t day = 1U;
    rtc_civil_from_days(days, &yr, &mon, &day);
    if (yr < 2000 || yr > 2099) {
        return false;
    }

    RTC_TimeTypeDef sTime = {0};
    sTime.Hours          = (uint8_t)(rem / 3600);
    sTime.Minutes        = (uint8_t)((rem % 3600) / 60);
    sTime.Seconds        = (uint8_t)(rem % 60);
    sTime.DayLightSaving = RTC_DAYLIGHTSAVING_NONE;
    sTime.StoreOperation = RTC_STOREOPERATION_RESET;

    // 1970-01-01 was Thursday (4); STM32 RTC_WEEKDAY_MONDAY=1 .. SUNDAY=7
    uint8_t dow0 = (uint8_t)((days + 3) % 7); // 0=Mon .. 6=Sun
    RTC_DateTypeDef sDate = {0};
    sDate.WeekDay = (uint8_t)(dow0 + 1U);
    sDate.Month   = (uint8_t)mon;
    sDate.Date    = (uint8_t)day;
    sDate.Year    = (uint8_t)(yr - 2000);

    HAL_PWR_EnableBkUpAccess();
    if (HAL_RTC_SetTime(&hrtc, &sTime, RTC_FORMAT_BIN) != HAL_OK) {
        return false;
    }
    if (HAL_RTC_SetDate(&hrtc, &sDate, RTC_FORMAT_BIN) != HAL_OK) {
        return false;
    }
    HAL_RTCEx_BKUPWrite(&hrtc, RTC_BKP_DR1, 0x32F2U);
    return true;
}

static int64_t hal_tz_utc_to_local(int64_t utcSec)
{
    return TZ_UtcToLocal(utcSec,
                         g_plc_hal_unitConfigExt.utcOffsetMin,
                         g_plc_hal_unitConfigExt.dstRule);
}

static uint32_t hal_rng_next(void)
{
    uint32_t rnd = 0U;
    if (HAL_RNG_GenerateRandomNumber(&hrng, &rnd) != HAL_OK) {
        return HAL_GetTick();
    }
    return rnd;
}

/* lwIP's LWIP_RAND() (DNS ids, DHCP xid, mDNS/IGMP delays) calls rand(). newlib's rand() lazily
 * mallocs its state and links malloc + assert + fiprintf; the hardware RNG is already running. */
int rand(void)
{
    return (int)(hal_rng_next() & 0x7FFFFFFFU);
}

static void eeprom_lock(void)
{
    if (g_plc_hal_eepromMutex != NULL && osKernelGetState() == osKernelRunning) {
        osMutexAcquire(g_plc_hal_eepromMutex, osWaitForever);
    }
}

static void eeprom_unlock(void)
{
    if (g_plc_hal_eepromMutex != NULL && osKernelGetState() == osKernelRunning) {
        osMutexRelease(g_plc_hal_eepromMutex);
    }
}

// Stuck-bus I2C operations in a row before the sensor poller clears the bus.
#define PLC_HAL_I2C_RECOVER_FAULTS 3U

// 9 SCL clocks plus STOP (in MX_I2C1_Init), then a fresh peripheral. Call with the EEPROM lock.
static void recover_i2c1(void)
{
    /* MX_I2C1_Init reconfigures GPIOB, which DIO14 shares; about 0.3 ms of bus recovery. */
    int32_t lock = task_lock();
    HAL_I2C_DeInit(&hi2c1);
    MX_I2C1_Init();
    task_unlock(lock);
}

static void ensure_eeprom_ready(void);

/* Caller holds the EEPROM lock. An EEPROM that failed to answer at boot (or after a failed header
 * write) is probed again, so one bad moment does not turn persistence off until the next reboot. */
static bool eeprom_probe_locked(void)
{
    if (!g_plc_hal_eepromReady) {
        ensure_eeprom_ready();
    }
    return g_plc_hal_eepromReady;
}

/* Writes a record (with one bus recovery and retry) and reports the result. A failure leaves the
 * EEPROM enabled, so the next save tries again. */
static bool eeprom_update_record(uint16_t addr, const void *p_rec, size_t lenBytes)
{
    eeprom_lock();
    bool ok = eeprom_probe_locked();
    if (ok) {
        Bl24c256aStatus_t st = BL24C256A_Update(&g_plc_hal_eeprom, addr, (const uint8_t *)p_rec, lenBytes);
        if (st != BL24C256A_OK) {
            recover_i2c1();
            st = BL24C256A_Update(&g_plc_hal_eeprom, addr, (const uint8_t *)p_rec, lenBytes);
        }
        ok = (st == BL24C256A_OK);
    }
    eeprom_unlock();
    return ok;
}

/* Retentive slots are written per EEPROM page: the slots that share a page go out in one page
 * write. A page is rewritten at most once every PLC_HAL_RET_FLUSH_MIN_MS, so a value that changes
 * every scan costs at most 1440 page writes a day, about two years of the 10^6-cycle endurance
 * (5 s gave weeks). The price is up to 60 s of changes lost on a power cut; FLUSH_RETENTIVE,
 * REBOOT and ENTER_DFU write without waiting. */
#define PLC_HAL_RET_FLUSH_MIN_MS  60000U
#define PLC_HAL_RET_PAGE_BASE     (PLC_HAL_EEPROM_RET_ADDR / BL24C256A_PAGE_SIZE)
#define PLC_HAL_RET_PAGE_OF(slot) ((uint16_t)(((PLC_HAL_EEPROM_RET_ADDR + (uint32_t)(slot) * 8U) / \
                                               BL24C256A_PAGE_SIZE) - PLC_HAL_RET_PAGE_BASE))
#define PLC_HAL_RET_PAGES         (PLC_HAL_RET_PAGE_OF(PLC_HAL_RET_SLOTS - 1U) + 1U)
#define PLC_HAL_RET_PAGE_SLOTS    (BL24C256A_PAGE_SIZE / 8U)
_Static_assert((PLC_HAL_EEPROM_RET_ADDR % 8U) == 0U, "retentive slots must not straddle EEPROM pages");
_Static_assert((PLC_HAL_EEPROM_RET_ADDR + PLC_HAL_RET_SLOTS * 8U) <= PLC_HAL_EEPROM_RET_HDR_ADDR,
               "retentive slots overlap their header");

static uint64_t          g_plc_hal_retRam[PLC_HAL_RET_SLOTS];
static volatile bool     g_plc_hal_retDirty[PLC_HAL_RET_SLOTS];
static uint32_t          g_plc_hal_retLastFlushMs[PLC_HAL_RET_PAGES];   /* 0 = flush now */
static bool              g_plc_hal_retHeaderWritten = false;

static void retentive_load_from_eeprom(void)
{
    memset(g_plc_hal_retRam, 0, sizeof(g_plc_hal_retRam));
    memset((void *)g_plc_hal_retDirty, 0, sizeof(g_plc_hal_retDirty));
    memset(g_plc_hal_retLastFlushMs, 0, sizeof(g_plc_hal_retLastFlushMs));
    g_plc_hal_retHeaderWritten = false;
    if (!g_plc_hal_eepromReady) {
        return;
    }
    PlcEepromRetHeader_t hdr = {0};
    eeprom_lock();
    Bl24c256aStatus_t hst = BL24C256A_READ_STRUCT(&g_plc_hal_eeprom, PLC_HAL_EEPROM_RET_HDR_ADDR, &hdr);
    if (hst == BL24C256A_OK && hdr.magic == PLC_HAL_EEPROM_RET_MAGIC) {
        g_plc_hal_retHeaderWritten = true;
        for (uint16_t i = 0U; i < PLC_HAL_RET_SLOTS; i++) {
            uint32_t addr = PLC_HAL_EEPROM_RET_ADDR + ((uint32_t)i * sizeof(uint64_t));
            if ((addr + sizeof(uint64_t)) <= PLC_HAL_EEPROM_RET_HDR_ADDR) {
                BL24C256A_Read(&g_plc_hal_eeprom, (uint16_t)addr, (uint8_t *)&g_plc_hal_retRam[i], sizeof(uint64_t));
            }
        }
    }
    eeprom_unlock();
}

static void ret_page_slots(uint16_t page, uint16_t *p_first, uint16_t *p_count)
{
    uint32_t pageAddr = (PLC_HAL_RET_PAGE_BASE + (uint32_t)page) * BL24C256A_PAGE_SIZE;
    uint32_t first    = (pageAddr > PLC_HAL_EEPROM_RET_ADDR) ? ((pageAddr - PLC_HAL_EEPROM_RET_ADDR) / 8U) : 0U;
    uint32_t end      = (pageAddr + BL24C256A_PAGE_SIZE - PLC_HAL_EEPROM_RET_ADDR) / 8U;
    if (end > PLC_HAL_RET_SLOTS) {
        end = PLC_HAL_RET_SLOTS;
    }
    *p_first = (uint16_t)first;
    *p_count = (uint16_t)(end - first);
}

static bool ret_page_dirty(uint16_t page)
{
    uint16_t first = 0U;
    uint16_t count = 0U;
    ret_page_slots(page, &first, &count);
    for (uint16_t j = 0U; j < count; j++) {
        if (g_plc_hal_retDirty[first + j]) {
            return true;
        }
    }
    return false;
}

/* Caller holds the EEPROM lock. The snapshot and the clearing of the dirty flags are one step, so a
 * VM write during the EEPROM write marks the slot dirty again; a failed write re-marks the slots. */
static bool retentive_write_page_locked(uint16_t page)
{
    uint16_t first = 0U;
    uint16_t count = 0U;
    ret_page_slots(page, &first, &count);
    uint64_t vals[PLC_HAL_RET_PAGE_SLOTS];
    bool     wasDirty[PLC_HAL_RET_PAGE_SLOTS];

    int32_t lock = task_lock();
    for (uint16_t j = 0U; j < count; j++) {
        vals[j]     = g_plc_hal_retRam[first + j];
        wasDirty[j] = g_plc_hal_retDirty[first + j];
        g_plc_hal_retDirty[first + j] = false;
    }
    task_unlock(lock);

    uint16_t addr = (uint16_t)(PLC_HAL_EEPROM_RET_ADDR + (uint32_t)first * 8U);
    size_t   len  = (size_t)count * 8U;
    Bl24c256aStatus_t st = BL24C256A_Update(&g_plc_hal_eeprom, addr, (const uint8_t *)vals, len);
    if (st != BL24C256A_OK) {
        recover_i2c1();
        st = BL24C256A_Update(&g_plc_hal_eeprom, addr, (const uint8_t *)vals, len);
    }
    if (st != BL24C256A_OK) {
        for (uint16_t j = 0U; j < count; j++) {
            if (wasDirty[j]) {
                g_plc_hal_retDirty[first + j] = true;
            }
        }
        return false;
    }
    return true;
}

/* Caller holds the EEPROM lock. Writes every dirty page, or every page and then the header the
 * first time (untouched slots must hold their RAM value, 0, before the header marks them valid). */
static bool retentive_write_all_locked(void)
{
    bool ok = true;
    for (uint16_t p = 0U; p < PLC_HAL_RET_PAGES; p++) {
        if (!g_plc_hal_retHeaderWritten || ret_page_dirty(p)) {
            ok = retentive_write_page_locked(p) && ok;
        }
    }
    if (!g_plc_hal_retHeaderWritten) {
        PlcEepromRetHeader_t hdr = { .magic = PLC_HAL_EEPROM_RET_MAGIC, .version = 1U };
        if (ok && BL24C256A_UPDATE_STRUCT(&g_plc_hal_eeprom, PLC_HAL_EEPROM_RET_HDR_ADDR, &hdr) == BL24C256A_OK) {
            g_plc_hal_retHeaderWritten = true;
        } else {
            ok = false;
            for (uint16_t i = 0U; i < PLC_HAL_RET_SLOTS; i++) {
                g_plc_hal_retDirty[i] = true;   /* retry the whole first write later */
            }
        }
    }
    return ok;
}

static void retentive_flush_one_dirty(void)
{
    uint32_t nowMs = HAL_GetTick();
    for (uint16_t p = 0U; p < PLC_HAL_RET_PAGES; p++) {
        if (!ret_page_dirty(p) ||
            (g_plc_hal_retLastFlushMs[p] != 0U && (nowMs - g_plc_hal_retLastFlushMs[p]) < PLC_HAL_RET_FLUSH_MIN_MS)) {
            continue;
        }
        eeprom_lock();
        if (eeprom_probe_locked()) {
            if (g_plc_hal_retHeaderWritten) {
                (void)retentive_write_page_locked(p);
            } else {
                (void)retentive_write_all_locked();
            }
        }
        eeprom_unlock();
        /* Also after a failure: retry after the interval, not on every 1 ms comm cycle. */
        g_plc_hal_retLastFlushMs[p] = (nowMs != 0U) ? nowMs : 1U;
        break;
    }
}

/* Writes every dirty slot now, ignoring the rate limit: before a reboot or DFU. */
static void retentive_flush_all(void)
{
    eeprom_lock();
    if (eeprom_probe_locked()) {
        (void)retentive_write_all_locked();
    }
    eeprom_unlock();
}

static void hal_retentive_write(uint16_t paramId, uint64_t rawBits)
{
    if (paramId >= PLC_HAL_RET_SLOTS) {
        return;
    }
    if (g_plc_hal_retRam[paramId] != rawBits) {
        g_plc_hal_retRam[paramId]   = rawBits;
        g_plc_hal_retDirty[paramId] = true;
    }
}

static uint64_t hal_retentive_read(uint16_t paramId)
{
    if (paramId >= PLC_HAL_RET_SLOTS) {
        return 0U;
    }
    return g_plc_hal_retRam[paramId];
}

// tcpip_thread: push received TCP bytes into the dedicated TCP RX ring.
static void tcp_rx_push(const uint8_t *p_data, uint32_t lenBytes)
{
    if (p_data == NULL) {
        return;
    }
    for (uint32_t i = 0U; i < lenBytes; i++) {
        uint16_t nextHead = (uint16_t)((g_plc_hal_tcpRxHead + 1U) % PLC_HAL_CDC_RX_BUF_SIZE);
        if (nextHead != g_plc_hal_tcpRxTail) {
            g_plc_hal_tcpRxBuf[g_plc_hal_tcpRxHead] = p_data[i];
            g_plc_hal_tcpRxHead = nextHead;
        }
    }
}

// tcpip_thread: the MaraProt session ends with the connection. PLC_HAL_PollProtocol applies it.
static void tcp_mark_session_reset(void)
{
    g_plc_hal_tcpResetHead    = g_plc_hal_tcpRxHead;
    g_plc_hal_tcpSessionReset = true;
}

static err_t tcp_on_recv(void *arg, struct tcp_pcb *tpcb, struct pbuf *p, err_t err)
{
    (void)arg;
    if (p == NULL) {
        if (g_plc_hal_clientPcb == tpcb) {
            g_plc_hal_clientPcb = NULL;
            tcp_mark_session_reset();
        }
        tcp_err(tpcb, NULL);
        tcp_close(tpcb);
        return ERR_OK;
    }
    if (err != ERR_OK) {
        pbuf_free(p);
        return err;
    }
    for (struct pbuf *q = p; q != NULL; q = q->next) {
        tcp_rx_push((const uint8_t *)q->payload, q->len);
    }
    tcp_recved(tpcb, p->tot_len);
    pbuf_free(p);
    return ERR_OK;
}

static void tcp_on_err(void *arg, err_t err)
{
    (void)err;
    // arg is the pcb this callback was registered for: an error on an old pcb must not
    // drop the current client.
    if (g_plc_hal_clientPcb == (struct tcp_pcb *)arg) {
        g_plc_hal_clientPcb = NULL;
        tcp_mark_session_reset();
    }
}

static err_t tcp_on_accept(void *arg, struct tcp_pcb *newpcb, err_t err)
{
    (void)arg;
    if (err != ERR_OK || newpcb == NULL) {
        return ERR_VAL;
    }
    if (g_plc_hal_clientPcb != NULL) {
        tcp_abort(g_plc_hal_clientPcb);
        g_plc_hal_clientPcb = NULL;
    }
    g_plc_hal_clientPcb = newpcb;
    tcp_mark_session_reset();   /* the new client starts logged out with a clean parser */
    tcp_arg(newpcb, newpcb);
    tcp_nagle_disable(newpcb);
    tcp_recv(newpcb, tcp_on_recv);
    tcp_err(newpcb, tcp_on_err);
    return ERR_OK;
}

static void tcp_server_init_cb(void *arg)
{
    (void)arg;
    uint16_t port = (g_plc_hal_unitConfig.tcpPort != 0U) ? g_plc_hal_unitConfig.tcpPort : PLC_ETH_TCP_PORT;
    if (g_plc_hal_listenPcb != NULL) {
        if (g_plc_hal_boundTcpPort == port) {
            return;
        }
        tcp_close(g_plc_hal_listenPcb);
        g_plc_hal_listenPcb = NULL;
    }
    struct tcp_pcb *pcb = tcp_new();
    if (pcb == NULL) {
        return;
    }
    if (tcp_bind(pcb, IP_ADDR_ANY, port) != ERR_OK) {
        tcp_close(pcb);
        return;
    }
    g_plc_hal_listenPcb = tcp_listen(pcb);
    if (g_plc_hal_listenPcb != NULL) {
        g_plc_hal_boundTcpPort = port;
        tcp_accept(g_plc_hal_listenPcb, tcp_on_accept);
    }
}

static void tcp_tx_cb(void *arg)
{
    (void)arg;
    g_plc_hal_tcpTxOk = false;
    if (g_plc_hal_clientPcb != NULL && g_plc_hal_tcpTxLen > 0U) {
        if (tcp_write(g_plc_hal_clientPcb, g_plc_hal_tcpTxBuf, g_plc_hal_tcpTxLen, TCP_WRITE_FLAG_COPY) == ERR_OK) {
            tcp_output(g_plc_hal_clientPcb);
            g_plc_hal_tcpTxOk = true;
        }
    }
    if (g_plc_hal_tcpTxSem != NULL) {
        osSemaphoreRelease(g_plc_hal_tcpTxSem);
    }
}

static bool tcp_tx_send(const uint8_t *p_data, uint16_t lenBytes)
{
    if (p_data == NULL || lenBytes == 0U || lenBytes > PROT_MAX_FRAME_BYTES || g_plc_hal_clientPcb == NULL) {
        return false;
    }
    // A callback that timed out still reads the buffer and releases the semaphore once:
    // wait for that before reusing the buffer, so the semaphore stays in step.
    if (g_plc_hal_tcpTxLate) {
        if (g_plc_hal_tcpTxSem == NULL || osSemaphoreAcquire(g_plc_hal_tcpTxSem, 200U) != osOK) {
            return false;
        }
        g_plc_hal_tcpTxLate = false;
    }
    memcpy(g_plc_hal_tcpTxBuf, p_data, lenBytes);
    g_plc_hal_tcpTxLen = lenBytes;
    g_plc_hal_tcpTxOk  = false;
    if (tcpip_callback(tcp_tx_cb, NULL) != ERR_OK) {
        return false;
    }
    if (g_plc_hal_tcpTxSem != NULL && osSemaphoreAcquire(g_plc_hal_tcpTxSem, 200U) != osOK) {
        g_plc_hal_tcpTxLate = true;
        return false;
    }
    return g_plc_hal_tcpTxOk;
}

static void delay_with_iwdg_ms(uint32_t totalMs)
{
    uint32_t elapsed = 0U;
    while (elapsed < totalMs) {
        HAL_IWDG_Refresh(&hiwdg);
        uint32_t step = (totalMs - elapsed > 50U) ? 50U : (totalMs - elapsed);
        osDelay(step);
        elapsed += step;
    }
}

static void poll_comm_mode_switch(void)
{
    // Do not hijack DI14/DI15 if user logic explicitly uses either as an output/peripheral
    if (g_plc_hal_dioMode[14] > DIO_MODE_INPUT || g_plc_hal_dioMode[15] > DIO_MODE_INPUT) {
        g_plc_hal_modeHolding = false;
        return;
    }

    uint8_t di14 = hal_di_read(14U);
    uint8_t di15 = hal_di_read(15U);
    // Buttons on DI14/DI15 are active-low (0 when pressed)
    if (di14 == 0U && di15 == 0U) {
        uint32_t nowMs = HAL_GetTick();
        if (!g_plc_hal_modeHolding) {
            g_plc_hal_modeHolding     = true;
            g_plc_hal_modeHoldStartMs = nowMs;
        } else if ((nowMs - g_plc_hal_modeHoldStartMs) >= PLC_MODE_HOLD_MS) {
            bool switchToEth = !PLC_HAL_IsEthMode();
            VM_SetState(&g_plc_hal_vm, VM_STATE_STOPPED);

            /* Persist commMode in EEPROM so USB/ETH mode survives power cycles */
            g_plc_hal_unitConfig.commMode = switchToEth ? 1U : 0U;
            if (g_plc_hal_eepromReady) {
                PlcEepromUnitConfig_t rec;
                memset(&rec, 0, sizeof(rec));
                rec.magic  = PLC_HAL_EEPROM_CFG_MAGIC;
                rec.config = g_plc_hal_unitConfig;
                memcpy(rec.password, g_plc_hal_password, sizeof(rec.password));
                rec.crc32  = unit_config_crc32(&rec);
                eeprom_lock();
                if (BL24C256A_UPDATE_STRUCT(&g_plc_hal_eeprom, PLC_HAL_EEPROM_CFG_ADDR, &rec) != BL24C256A_OK) {
                    recover_i2c1();
                    BL24C256A_UPDATE_STRUCT(&g_plc_hal_eeprom, PLC_HAL_EEPROM_CFG_ADDR, &rec);
                }
                eeprom_unlock();
            }

            HAL_PWR_EnableBkUpAccess();
            RTC->BKP2R = switchToEth ? PLC_ETH_BKP_MAGIC : 0U;
            __DSB();

            if (switchToEth) {
                // DO16 ON for 1s to indicate Ethernet (ETH) mode
                hal_do_write(16U, 1U);
                delay_with_iwdg_ms(1000U);
                hal_do_write(16U, 0U);
            } else {
                // DO18 2 pulses over 1s to indicate USB mode
                for (uint8_t p = 0U; p < 2U; p++) {
                    hal_do_write(18U, 1U);
                    delay_with_iwdg_ms(250U);
                    hal_do_write(18U, 0U);
                    delay_with_iwdg_ms(250U);
                }
            }
            NVIC_SystemReset();
        }
    } else {
        g_plc_hal_modeHolding = false;
    }
}

bool PLC_HAL_IsEthMode(void)
{
    __HAL_RCC_PWR_CLK_ENABLE();
    HAL_PWR_EnableBkUpAccess();
    return (RTC->BKP2R == PLC_ETH_BKP_MAGIC);
}

extern USBD_HandleTypeDef hUsbDeviceFS;

static bool cdc_tx_send(const uint8_t *p_data, uint16_t lenBytes)
{
    for (uint8_t attempt = 0U; attempt < PLC_CDC_TX_RETRIES; attempt++) {
        uint8_t res = CDC_Transmit_FS((uint8_t *)(uintptr_t)p_data, lenBytes);
        if (res == USBD_OK) {
            // The IN transfer reads p_data (the protocol TX buffer) in place: wait until it is
            // done so the next response cannot overwrite it mid-transfer.
            const volatile USBD_CDC_HandleTypeDef *p_cdc = (USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData;
            for (uint8_t w = 0U; p_cdc != NULL && p_cdc->TxState != 0U && w < PLC_CDC_TX_RETRIES; w++) {
                osDelay(1);
            }
            return true;
        }
        if (res != USBD_BUSY) {
            return false;
        }
        osDelay(1);
    }
    return false;
}

static uint8_t g_plc_hal_rs485TxBuf[PROT_MAX_FRAME_BYTES];

static bool rs485_tx_send(const uint8_t *p_data, uint16_t lenBytes)
{
    if (p_data == NULL || lenBytes == 0U || lenBytes > PROT_MAX_FRAME_BYTES) {
        return false;
    }
    if (huart3.hdmatx != NULL && osKernelGetState() == osKernelRunning) {
        if (HAL_UART_GetState(&huart3) == HAL_UART_STATE_BUSY_TX ||
            HAL_UART_GetState(&huart3) == HAL_UART_STATE_BUSY_TX_RX) {
            return false;
        }
        memcpy(g_plc_hal_rs485TxBuf, p_data, lenBytes);
        return (HAL_UART_Transmit_DMA(&huart3, g_plc_hal_rs485TxBuf, lenBytes) == HAL_OK);
    }
    return (HAL_UART_Transmit(&huart3, (uint8_t *)(uintptr_t)p_data, lenBytes, 500U) == HAL_OK);
}

static void start_rs485_rx_dma(void)
{
    __HAL_UART_CLEAR_OREFLAG(&huart3);
    __HAL_UART_CLEAR_NEFLAG(&huart3);
    __HAL_UART_CLEAR_FEFLAG(&huart3);
    __HAL_UART_CLEAR_PEFLAG(&huart3);
    g_plc_hal_rs485RxTail = 0U;
    HAL_UART_Receive_DMA(&huart3, g_plc_hal_rs485RxBuf, PLC_HAL_RS485_RX_BUF_SIZE);
}

static volatile bool g_plc_hal_rs485RxErr = false;   /* set by HAL_UART_ErrorCallback */

/* True when RS485 RX DMA has to be restarted: it stopped (HAL ends DMA reception on a line error),
 * or the error callback flagged the ring. Tasks only: the ISR never touches the RX tail. */
static bool rs485_rx_needs_restart(void)
{
    if (g_plc_hal_rs485RxErr) {
        g_plc_hal_rs485RxErr = false;
        if (huart3.RxState == HAL_UART_STATE_BUSY_RX) {
            HAL_UART_AbortReceive(&huart3);
        }
    }
    return huart3.RxState != HAL_UART_STATE_BUSY_RX;
}

static void rs485_apply_uart_config(void)
{
    uint8_t idx = (g_plc_hal_unitConfig.rs485BaudIndex <= 7U) ? g_plc_hal_unitConfig.rs485BaudIndex : 4U;
    uint32_t targetBaud = kRs485BaudRates[idx];
    if (huart3.Init.BaudRate != targetBaud) {
        HAL_UART_AbortReceive(&huart3);
        huart3.Init.BaudRate = targetBaud;
        HAL_UART_Init(&huart3);
        start_rs485_rx_dma();
    }
}

static uint16_t modbus_crc16(const uint8_t *p_data, uint16_t len)
{
    uint16_t crc = 0xFFFFU;
    for (uint16_t i = 0U; i < len; i++) {
        crc ^= p_data[i];
        for (uint8_t b = 0U; b < 8U; b++) {
            if ((crc & 0x0001U) != 0U) {
                crc = (uint16_t)((crc >> 1U) ^ 0xA001U);
            } else {
                crc = (uint16_t)(crc >> 1U);
            }
        }
    }
    return crc;
}

static uint16_t rs485_rx_head(void)
{
    if (huart3.hdmarx == NULL) {
        return g_plc_hal_rs485RxTail;
    }
    uint16_t dmaRemaining = (uint16_t)__HAL_DMA_GET_COUNTER(huart3.hdmarx);
    return (uint16_t)((PLC_HAL_RS485_RX_BUF_SIZE - dmaRemaining) % PLC_HAL_RS485_RX_BUF_SIZE);
}

typedef enum {
    MB_MASTER_IDLE = 0,
    MB_MASTER_WAIT_RX = 1
} MbMasterState_t;

typedef struct {
    bool     inUse;
    uint16_t descId;
    uint16_t regAddr;
    int32_t  wrVal;
    volatile bool pending;
    volatile int64_t rxVal;
    volatile int32_t err;
    volatile int32_t ret;
} MbMasterSlot_t;

static MbMasterSlot_t  g_mbMasterSlots[MODBUS_MASTER_MAX_SLOTS];
static MbMasterState_t g_mbMasterState = MB_MASTER_IDLE;
static uint8_t         g_mbMasterCurIdx = 0U;
static uint8_t         g_mbMasterRrIdx = 0U;
static uint32_t        g_mbMasterStartMs = 0U;
static uint8_t         g_mbMasterRxBuf[16];
static uint16_t        g_mbMasterRxCount = 0U;
static uint16_t        g_mbMasterExpectedLen = 8U;
static uint8_t         g_mbMasterCurSlave = 1U;
static uint8_t         g_mbMasterCurFc = 0x03U;
static bool            g_mbMasterCurIsWrite = false;
static uint32_t        g_mbMasterTimeoutMs = 120U;
static uint32_t        g_mbMasterIdleCyc = 0U;     /* DWT cycle count when the bus last went quiet */

/* Microseconds since a DWT cycle count; exact across the 32-bit counter wrap. */
static uint32_t dwt_elapsed_us(uint32_t startCyc)
{
    uint32_t mhz = SystemCoreClock / 1000000U;
    if (mhz == 0U) { mhz = 168U; }
    return (DWT->CYCCNT - startCyc) / mhz;
}

static void modbus_rtu_master_reset_all(void)
{
    memset(g_mbMasterSlots, 0, sizeof(g_mbMasterSlots));
    g_mbMasterState = MB_MASTER_IDLE;
    g_mbMasterCurIdx = 0U;
    g_mbMasterRrIdx = 0U;
    g_mbMasterRxCount = 0U;
}

static MbMasterSlot_t *find_or_alloc_mb_slot(uint16_t descId, uint16_t regAddr)
{
    for (uint8_t i = 0U; i < MODBUS_MASTER_MAX_SLOTS; i++) {
        if (g_mbMasterSlots[i].inUse &&
            g_mbMasterSlots[i].descId == descId &&
            g_mbMasterSlots[i].regAddr == regAddr) {
            return &g_mbMasterSlots[i];
        }
    }
    for (uint8_t i = 0U; i < MODBUS_MASTER_MAX_SLOTS; i++) {
        if (!g_mbMasterSlots[i].inUse) {
            memset(&g_mbMasterSlots[i], 0, sizeof(MbMasterSlot_t));
            g_mbMasterSlots[i].inUse   = true;
            g_mbMasterSlots[i].descId  = descId;
            g_mbMasterSlots[i].regAddr = regAddr;
            g_mbMasterSlots[i].err     = -1;
            g_mbMasterSlots[i].ret     = -1;
            return &g_mbMasterSlots[i];
        }
    }
    return NULL;
}

static void modbus_rtu_master_step(void)
{
    if (g_plc_hal_unitConfig.rs485Mode != (uint8_t)PROT_RS485_MODE_MODBUS_MASTER) {
        g_mbMasterState = MB_MASTER_IDLE;
        return;
    }
    if (rs485_rx_needs_restart()) {
        start_rs485_rx_dma();
    }

    if (g_mbMasterState == MB_MASTER_IDLE) {
        if (HAL_UART_GetState(&huart3) == HAL_UART_STATE_BUSY_TX ||
            HAL_UART_GetState(&huart3) == HAL_UART_STATE_BUSY_TX_RX) {
            return;
        }
        /* The bus must be silent for t3.5 before a request; a late reply restarts the gap. */
        uint16_t idleHead = rs485_rx_head();
        if (idleHead != g_plc_hal_rs485RxTail) {
            g_plc_hal_rs485RxTail = idleHead;
            g_mbMasterIdleCyc     = DWT->CYCCNT;
            return;
        }
        if (dwt_elapsed_us(g_mbMasterIdleCyc) < MbRtu_T35Us(huart3.Init.BaudRate)) {
            return;
        }
        int8_t found = -1;
        for (uint8_t n = 0U; n < MODBUS_MASTER_MAX_SLOTS; n++) {
            uint8_t idx = (uint8_t)((g_mbMasterRrIdx + n) % MODBUS_MASTER_MAX_SLOTS);
            if (g_mbMasterSlots[idx].inUse && g_mbMasterSlots[idx].pending) {
                found = (int8_t)idx;
                g_mbMasterRrIdx = (uint8_t)((idx + 1U) % MODBUS_MASTER_MAX_SLOTS);
                break;
            }
        }
        if (found < 0) {
            return;
        }

        MbMasterSlot_t *p_slot = &g_mbMasterSlots[found];
        uint8_t  slaveId = (uint8_t)(p_slot->descId & 0xFFU);
        uint8_t  regType = (uint8_t)((p_slot->descId >> 8U) & 0x03U);
        bool     isWrite = ((p_slot->descId >> 10U) & 0x01U) != 0U;
        bool     is32Bit = ((p_slot->descId >> 11U) & 0x01U) != 0U;
        uint16_t regAddr = p_slot->regAddr;
        int32_t  wrVal   = p_slot->wrVal;

        uint8_t  req[16];
        uint16_t reqLen = 8U;
        uint8_t  fc = 0x03U;
        uint16_t pduVal = 1U;
        if (isWrite && regType != 0U && is32Bit) {
            fc = 0x10U;
            req[0] = slaveId;
            req[1] = fc;
            req[2] = (uint8_t)(regAddr >> 8U);
            req[3] = (uint8_t)(regAddr & 0xFFU);
            req[4] = 0x00U;
            req[5] = 0x02U;
            req[6] = 0x04U;
            uint32_t u32 = (uint32_t)wrVal;
            req[7]  = (uint8_t)((u32 >> 24U) & 0xFFU);
            req[8]  = (uint8_t)((u32 >> 16U) & 0xFFU);
            req[9]  = (uint8_t)((u32 >> 8U) & 0xFFU);
            req[10] = (uint8_t)(u32 & 0xFFU);
            uint16_t crc = modbus_crc16(req, 11U);
            req[11] = (uint8_t)(crc & 0xFFU);
            req[12] = (uint8_t)(crc >> 8U);
            reqLen = 13U;
        } else {
            if (isWrite) {
                if (regType == 0U) {
                    fc = 0x05U;
                    pduVal = (wrVal != 0) ? 0xFF00U : 0x0000U;
                } else {
                    fc = 0x06U;
                    pduVal = (uint16_t)wrVal;
                }
            } else {
                switch (regType) {
                    case 0U: fc = 0x01U; pduVal = 1U; break;
                    case 1U: fc = 0x02U; pduVal = 1U; break;
                    case 2U: fc = 0x03U; pduVal = is32Bit ? 2U : 1U; break;
                    default: fc = 0x04U; pduVal = is32Bit ? 2U : 1U; break;
                }
            }
            req[0] = slaveId;
            req[1] = fc;
            req[2] = (uint8_t)(regAddr >> 8U);
            req[3] = (uint8_t)(regAddr & 0xFFU);
            req[4] = (uint8_t)(pduVal >> 8U);
            req[5] = (uint8_t)(pduVal & 0xFFU);
            uint16_t crc = modbus_crc16(req, 6U);
            req[6] = (uint8_t)(crc & 0xFFU);
            req[7] = (uint8_t)(crc >> 8U);
        }

        g_plc_hal_rs485RxTail = rs485_rx_head();
        if (!rs485_tx_send(req, reqLen)) {
            p_slot->err = -1;
            p_slot->ret = -1;
            p_slot->pending = false;
            g_mbMasterIdleCyc = DWT->CYCCNT;
            return;
        }

        g_mbMasterCurIdx      = (uint8_t)found;
        g_mbMasterCurSlave    = slaveId;
        g_mbMasterCurFc       = fc;
        g_mbMasterCurIsWrite  = isWrite;
        g_mbMasterExpectedLen = isWrite ? 8U : ((fc == 0x01U || fc == 0x02U) ? 6U : (is32Bit ? 9U : 7U));
        /* 120 ms of slave turnaround plus the time both frames take on the wire */
        g_mbMasterTimeoutMs   = 120U + MbRtu_WireMs((uint32_t)reqLen + g_mbMasterExpectedLen, huart3.Init.BaudRate);
        g_mbMasterRxCount     = 0U;
        g_mbMasterStartMs     = HAL_GetTick();
        g_mbMasterState       = MB_MASTER_WAIT_RX;
        return;
    }

    // MB_MASTER_WAIT_RX
    MbMasterSlot_t *p_slot = &g_mbMasterSlots[g_mbMasterCurIdx];
    uint16_t head = rs485_rx_head();
    while (g_plc_hal_rs485RxTail != head && g_mbMasterRxCount < sizeof(g_mbMasterRxBuf)) {
        g_mbMasterRxBuf[g_mbMasterRxCount++] = g_plc_hal_rs485RxBuf[g_plc_hal_rs485RxTail];
        g_plc_hal_rs485RxTail = (uint16_t)((g_plc_hal_rs485RxTail + 1U) % PLC_HAL_RS485_RX_BUF_SIZE);
    }

    if (g_mbMasterRxCount >= 5U &&
        g_mbMasterRxBuf[0] == g_mbMasterCurSlave &&
        g_mbMasterRxBuf[1] == (uint8_t)(g_mbMasterCurFc | 0x80U)) {
        uint16_t rxCrc = (uint16_t)(g_mbMasterRxBuf[3] | ((uint16_t)g_mbMasterRxBuf[4] << 8U));
        if (modbus_crc16(g_mbMasterRxBuf, 3U) == rxCrc) {
            p_slot->err = (int32_t)g_mbMasterRxBuf[2];
            p_slot->ret = -1;
            p_slot->pending = false;
            g_mbMasterState = MB_MASTER_IDLE;
            g_mbMasterIdleCyc = DWT->CYCCNT;
            return;
        }
    }

    if (g_mbMasterRxCount >= g_mbMasterExpectedLen) {
        uint16_t rxCrc = (uint16_t)(g_mbMasterRxBuf[g_mbMasterExpectedLen - 2U] |
                                    ((uint16_t)g_mbMasterRxBuf[g_mbMasterExpectedLen - 1U] << 8U));
        if (g_mbMasterRxBuf[0] != g_mbMasterCurSlave || g_mbMasterRxBuf[1] != g_mbMasterCurFc) {
            p_slot->err = -1;
            p_slot->ret = -1;
        } else if (modbus_crc16(g_mbMasterRxBuf, (uint16_t)(g_mbMasterExpectedLen - 2U)) != rxCrc) {
            p_slot->err = -3;
            p_slot->ret = -1;
        } else {
            if (!g_mbMasterCurIsWrite) {
                if (g_mbMasterCurFc == 0x01U || g_mbMasterCurFc == 0x02U) {
                    p_slot->rxVal = (int64_t)(g_mbMasterRxBuf[3] & 0x01U);
                } else if (g_mbMasterExpectedLen == 9U) {
                    uint32_t raw32 = ((uint32_t)g_mbMasterRxBuf[3] << 24U) |
                                     ((uint32_t)g_mbMasterRxBuf[4] << 16U) |
                                     ((uint32_t)g_mbMasterRxBuf[5] << 8U) |
                                     (uint32_t)g_mbMasterRxBuf[6];
                    p_slot->rxVal = (int64_t)(int32_t)raw32;
                } else {
                    int16_t regSigned = (int16_t)(((uint16_t)g_mbMasterRxBuf[3] << 8U) | g_mbMasterRxBuf[4]);
                    p_slot->rxVal = (int64_t)regSigned;
                }
            }
            p_slot->err = 0;
            p_slot->ret = 0;
        }
        p_slot->pending = false;
        g_mbMasterState = MB_MASTER_IDLE;
        g_mbMasterIdleCyc = DWT->CYCCNT;
        return;
    }

    if ((HAL_GetTick() - g_mbMasterStartMs) >= g_mbMasterTimeoutMs) {
        p_slot->err = -1;
        p_slot->ret = -1;
        p_slot->pending = false;
        g_mbMasterState = MB_MASTER_IDLE;
        g_mbMasterIdleCyc = DWT->CYCCNT;
    }
}

static int32_t modbus_rtu_master_exec(uint16_t descId, int64_t txVal, int64_t *p_rxVal, int32_t *p_err)
{
    if (g_plc_hal_unitConfig.rs485Mode != (uint8_t)PROT_RS485_MODE_MODBUS_MASTER) {
        if (p_err != NULL) { *p_err = -2; }
        return -1;
    }
    uint16_t regAddr = (uint16_t)((uint64_t)txVal >> 32U);
    int32_t  wrVal   = (int32_t)(uint32_t)(uint64_t)txVal;

    MbMasterSlot_t *p_slot = find_or_alloc_mb_slot(descId, regAddr);
    if (p_slot == NULL) {
        if (p_err != NULL) { *p_err = -1; }
        return -1;
    }
    p_slot->wrVal   = wrVal;
    p_slot->pending = true;

    if (p_rxVal != NULL) { *p_rxVal = p_slot->rxVal; }
    if (p_err != NULL)   { *p_err   = p_slot->err; }
    return p_slot->ret;
}

static uint16_t modbus_read_u16_be(const uint8_t *p)
{
    return (uint16_t)(((uint16_t)p[0] << 8U) | p[1]);
}

static void modbus_send_exception(uint8_t slaveId, uint8_t fc, uint8_t exCode)
{
    if (slaveId == 0U) {
        return;
    }
    uint8_t resp[5];
    resp[0] = slaveId;
    resp[1] = (uint8_t)(fc | 0x80U);
    resp[2] = exCode;
    uint16_t crc = modbus_crc16(resp, 3U);
    resp[3] = (uint8_t)(crc & 0xFFU);
    resp[4] = (uint8_t)(crc >> 8U);
    rs485_tx_send(resp, 5U);
}

static const ProtModbusMapEntry_t *find_modbus_map_entry(uint8_t table, uint16_t addr)
{
    for (uint8_t i = 0U; i < g_plc_hal_modbusMapCount; i++) {
        if (g_plc_hal_modbusMap[i].table == table && g_plc_hal_modbusMap[i].modbusAddr == addr) {
            return &g_plc_hal_modbusMap[i];
        }
    }
    return NULL;
}

/* Pin level as read by the input register, whatever the pin's mode. Unlike hal_di_read it never
 * reconfigures the pin, which would glitch an output or break PWM, encoder or stepper pins. */
static uint8_t dio_read_level(uint16_t idx)
{
    return ((kDioMap[idx].p_port->IDR & kDioMap[idx].pin) != 0U) ? 1U : 0U;
}

/* A Modbus write may drive a pin only if that keeps it a plain output: never a PWM, capture,
 * peripheral, encoder or stepper pin. */
static bool modbus_dio_writable(uint16_t idx)
{
    PlcDioMode_t m = g_plc_hal_dioMode[idx];
    if (m != DIO_MODE_UNCONFIGURED && m != DIO_MODE_INPUT && m != DIO_MODE_OUTPUT) {
        return false;
    }
    for (uint8_t i = 0U; i < VM_MAX_STEPPER_AXES; i++) {
        const PlcStepperAxis_t *ax = &g_plc_hal_steppers[i];
        uint8_t nPins = (ax->kind == 0U) ? 5U : 3U;
        for (uint8_t k = 0U; ax->configured != 0U && k < nPins; k++) {
            if (ax->pins[k] == idx) {
                return false;
            }
        }
    }
    for (uint8_t i = 0U; i < 4U; i++) {
        const PlcEncoderInst_t *e = &g_plc_hal_encoders[i];
        if (e->configured != 0U && (e->pinA == idx || e->pinB == idx)) {
            return false;
        }
    }
    return true;
}

static bool read_mapped_bit(const ProtModbusMapEntry_t *e, uint8_t *p_out)
{
    uint16_t idx = e->targetIdx;
    switch (e->targetKind) {
        case PROT_MB_TARGET_DI:
            if (idx >= PLC_DIO_MAX_INDEX || kDioMap[idx].p_port == NULL) { return false; }
            *p_out = dio_read_level(idx);
            return true;
        case PROT_MB_TARGET_DO:
            if (idx >= PLC_DIO_MAX_INDEX || kDioMap[idx].p_port == NULL) { return false; }
            *p_out = (HAL_GPIO_ReadPin(kDioMap[idx].p_port, kDioMap[idx].pin) == GPIO_PIN_SET) ? 1U : 0U;
            return true;
        case PROT_MB_TARGET_VM_BOOL:
            if (idx >= VM_MAX_BOOL_SLOTS) { return false; }
            *p_out = g_plc_hal_vm.boolRam[idx] ? 1U : 0U;
            return true;
        case PROT_MB_TARGET_VM_INT:
            if (idx >= VM_MAX_INT_SLOTS) { return false; }
            *p_out = (g_plc_hal_vm.intRam[idx] != 0) ? 1U : 0U;
            return true;
        default:
            return false;
    }
}

static bool write_mapped_bit(const ProtModbusMapEntry_t *e, uint8_t val)
{
    if ((e->flags & 0x01U) != 0U) {
        return false;
    }
    uint16_t idx = e->targetIdx;
    switch (e->targetKind) {
        case PROT_MB_TARGET_DO:
            if (idx >= PLC_DIO_MAX_INDEX || kDioMap[idx].p_port == NULL || !modbus_dio_writable(idx)) { return false; }
            hal_do_write(idx, val ? 1U : 0U);
            return true;
        case PROT_MB_TARGET_VM_BOOL:
            if (idx >= VM_MAX_BOOL_SLOTS) { return false; }
            g_plc_hal_vm.boolRam[idx] = val ? 1U : 0U;
            return true;
        case PROT_MB_TARGET_VM_INT:
            if (idx >= VM_MAX_INT_SLOTS) { return false; }
            g_plc_hal_vm.intRam[idx] = val ? 1 : 0;
            return true;
        default:
            return false;
    }
}

static bool read_mapped_reg(const ProtModbusMapEntry_t *e, int16_t *p_out)
{
    uint16_t idx = e->targetIdx;
    switch (e->targetKind) {
        case PROT_MB_TARGET_AI:
            if (idx >= PLC_ADC_COUNT) { return false; }
            *p_out = (int16_t)hal_ai_read(idx);
            return true;
        case PROT_MB_TARGET_AO:
            if (idx >= PLC_DAC_COUNT) { return false; }
            *p_out = (int16_t)HAL_DAC_GetValue(&hdac, (idx == 0U) ? DAC_CHANNEL_1 : DAC_CHANNEL_2);
            return true;
        case PROT_MB_TARGET_DI:
            if (idx >= PLC_DIO_MAX_INDEX || kDioMap[idx].p_port == NULL) { return false; }
            *p_out = (int16_t)dio_read_level(idx);
            return true;
        case PROT_MB_TARGET_DO:
            if (idx >= PLC_DIO_MAX_INDEX || kDioMap[idx].p_port == NULL) { return false; }
            *p_out = (HAL_GPIO_ReadPin(kDioMap[idx].p_port, kDioMap[idx].pin) == GPIO_PIN_SET) ? 1 : 0;
            return true;
        case PROT_MB_TARGET_VM_BOOL:
            if (idx >= VM_MAX_BOOL_SLOTS) { return false; }
            *p_out = g_plc_hal_vm.boolRam[idx] ? 1 : 0;
            return true;
        case PROT_MB_TARGET_VM_INT:
            if (idx >= VM_MAX_INT_SLOTS) { return false; }
            *p_out = (int16_t)g_plc_hal_vm.intRam[idx];
            return true;
        case PROT_MB_TARGET_VM_FLOAT:
            if (idx >= VM_MAX_FLOAT_SLOTS) { return false; }
            *p_out = (int16_t)g_plc_hal_vm.floatRam[idx];
            return true;
        default:
            return false;
    }
}

static bool write_mapped_reg(const ProtModbusMapEntry_t *e, int16_t val)
{
    if ((e->flags & 0x01U) != 0U) {
        return false;
    }
    uint16_t idx = e->targetIdx;
    switch (e->targetKind) {
        case PROT_MB_TARGET_AO:
            if (idx >= PLC_DAC_COUNT) { return false; }
            hal_ao_write(idx, (int32_t)val);
            return true;
        case PROT_MB_TARGET_DO:
            if (idx >= PLC_DIO_MAX_INDEX || kDioMap[idx].p_port == NULL || !modbus_dio_writable(idx)) { return false; }
            hal_do_write(idx, (val != 0) ? 1U : 0U);
            return true;
        case PROT_MB_TARGET_VM_BOOL:
            if (idx >= VM_MAX_BOOL_SLOTS) { return false; }
            g_plc_hal_vm.boolRam[idx] = (val != 0) ? 1U : 0U;
            return true;
        case PROT_MB_TARGET_VM_INT:
            if (idx >= VM_MAX_INT_SLOTS) { return false; }
            g_plc_hal_vm.intRam[idx] = (int32_t)val;
            return true;
        case PROT_MB_TARGET_VM_FLOAT:
            if (idx >= VM_MAX_FLOAT_SLOTS) { return false; }
            g_plc_hal_vm.floatRam[idx] = (float)val;
            return true;
        default:
            return false;
    }
}

static void poll_modbus_rtu_slave(void)
{
    static uint8_t  rxBuf[MB_RTU_MAX_ADU_BYTES];   /* FC16 of 64 registers is 137 bytes */
    static uint16_t rxLen = 0U;
    static uint32_t lastRxCyc = 0U;

    uint16_t head = rs485_rx_head();
    while (g_plc_hal_rs485RxTail != head) {
        uint8_t b = g_plc_hal_rs485RxBuf[g_plc_hal_rs485RxTail];
        g_plc_hal_rs485RxTail = (uint16_t)((g_plc_hal_rs485RxTail + 1U) % PLC_HAL_RS485_RX_BUF_SIZE);
        if (rxLen < sizeof(rxBuf)) {
            rxBuf[rxLen++] = b;
        }
        lastRxCyc = DWT->CYCCNT;
    }

    /* End of frame after one character plus t1.5 of silence, timed in microseconds: never inside
     * a frame, and well before the next one (t3.5, 1.75 ms above 19200 Bd) given the 1 ms poll. */
    if (rxLen == 0U || dwt_elapsed_us(lastRxCyc) < MbRtu_FrameEndUs(huart3.Init.BaudRate)) {
        return;
    }

    uint16_t frameLen = rxLen;
    rxLen = 0U;

    if (frameLen < 8U) {
        return;
    }
    uint16_t crcRx = (uint16_t)(rxBuf[frameLen - 2U] | ((uint16_t)rxBuf[frameLen - 1U] << 8U));
    if (modbus_crc16(rxBuf, (uint16_t)(frameLen - 2U)) != crcRx) {
        return;
    }

    uint8_t slaveId = rxBuf[0];
    if (slaveId != g_plc_hal_unitConfig.stationId && slaveId != 0U) {
        return;
    }

    uint8_t  fc   = rxBuf[1];
    uint16_t addr = modbus_read_u16_be(&rxBuf[2]);
    uint16_t val  = modbus_read_u16_be(&rxBuf[4]);
    uint8_t  tx[256];
    uint16_t txLen = 0U;

    switch (fc) {
        case 0x01U:
        case 0x02U: {
            if (val < 1U || val > 64U) {
                modbus_send_exception(slaveId, fc, 0x02U);
                return;
            }
            uint8_t table = (fc == 0x01U) ? (uint8_t)PROT_MB_TABLE_COIL : (uint8_t)PROT_MB_TABLE_DISCRETE;
            uint8_t byteCount = (uint8_t)((val + 7U) / 8U);
            tx[0] = slaveId;
            tx[1] = fc;
            tx[2] = byteCount;
            memset(&tx[3], 0, byteCount);
            for (uint16_t i = 0U; i < val; i++) {
                const ProtModbusMapEntry_t *e = find_modbus_map_entry(table, (uint16_t)(addr + i));
                uint8_t bit = 0U;
                if (e == NULL || !read_mapped_bit(e, &bit)) {
                    modbus_send_exception(slaveId, fc, 0x02U);
                    return;
                }
                if (bit != 0U) {
                    tx[3U + (i / 8U)] |= (uint8_t)(1U << (i % 8U));
                }
            }
            txLen = (uint16_t)(3U + byteCount);
            break;
        }
        case 0x03U:
        case 0x04U: {
            if (val < 1U || val > 64U) {
                modbus_send_exception(slaveId, fc, 0x02U);
                return;
            }
            uint8_t table = (fc == 0x03U) ? (uint8_t)PROT_MB_TABLE_HOLDING_REG : (uint8_t)PROT_MB_TABLE_INPUT_REG;
            uint8_t byteCount = (uint8_t)(val * 2U);
            tx[0] = slaveId;
            tx[1] = fc;
            tx[2] = byteCount;
            for (uint16_t i = 0U; i < val; i++) {
                const ProtModbusMapEntry_t *e = find_modbus_map_entry(table, (uint16_t)(addr + i));
                int16_t rVal = 0;
                if (e == NULL || !read_mapped_reg(e, &rVal)) {
                    modbus_send_exception(slaveId, fc, 0x02U);
                    return;
                }
                tx[3U + (i * 2U)] = (uint8_t)(((uint16_t)rVal) >> 8U);
                tx[4U + (i * 2U)] = (uint8_t)(((uint16_t)rVal) & 0xFFU);
            }
            txLen = (uint16_t)(3U + byteCount);
            break;
        }
        case 0x05U: {
            if (val != 0xFF00U && val != 0x0000U) {
                modbus_send_exception(slaveId, fc, 0x03U);
                return;
            }
            const ProtModbusMapEntry_t *e = find_modbus_map_entry((uint8_t)PROT_MB_TABLE_COIL, addr);
            if (e == NULL || !write_mapped_bit(e, (val == 0xFF00U) ? 1U : 0U)) {
                modbus_send_exception(slaveId, fc, 0x02U);
                return;
            }
            memcpy(tx, rxBuf, 6U);
            txLen = 6U;
            break;
        }
        case 0x06U: {
            const ProtModbusMapEntry_t *e = find_modbus_map_entry((uint8_t)PROT_MB_TABLE_HOLDING_REG, addr);
            if (e == NULL || !write_mapped_reg(e, (int16_t)val)) {
                modbus_send_exception(slaveId, fc, 0x02U);
                return;
            }
            memcpy(tx, rxBuf, 6U);
            txLen = 6U;
            break;
        }
        case 0x0FU: {
            uint8_t ex = MbRtu_CheckWriteMultiple(rxBuf, frameLen, 64U);
            if (ex != 0U) {
                modbus_send_exception(slaveId, fc, ex);
                return;
            }
            for (uint16_t i = 0U; i < val; i++) {
                const ProtModbusMapEntry_t *e = find_modbus_map_entry((uint8_t)PROT_MB_TABLE_COIL, (uint16_t)(addr + i));
                uint8_t bit = (uint8_t)((rxBuf[7U + (i / 8U)] >> (i % 8U)) & 0x01U);
                if (e == NULL || !write_mapped_bit(e, bit)) {
                    modbus_send_exception(slaveId, fc, 0x02U);
                    return;
                }
            }
            memcpy(tx, rxBuf, 6U);
            txLen = 6U;
            break;
        }
        case 0x10U: {
            uint8_t ex = MbRtu_CheckWriteMultiple(rxBuf, frameLen, 64U);
            if (ex != 0U) {
                modbus_send_exception(slaveId, fc, ex);
                return;
            }
            for (uint16_t i = 0U; i < val; i++) {
                const ProtModbusMapEntry_t *e = find_modbus_map_entry((uint8_t)PROT_MB_TABLE_HOLDING_REG, (uint16_t)(addr + i));
                int16_t sVal = (int16_t)modbus_read_u16_be(&rxBuf[7U + (i * 2U)]);
                if (e == NULL || !write_mapped_reg(e, sVal)) {
                    modbus_send_exception(slaveId, fc, 0x02U);
                    return;
                }
            }
            memcpy(tx, rxBuf, 6U);
            txLen = 6U;
            break;
        }
        default:
            modbus_send_exception(slaveId, fc, 0x01U);
            return;
    }

    if (slaveId != 0U && txLen > 0U) {
        uint16_t crc = modbus_crc16(tx, txLen);
        tx[txLen++] = (uint8_t)(crc & 0xFFU);
        tx[txLen++] = (uint8_t)(crc >> 8U);
        rs485_tx_send(tx, txLen);
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    /* Restarting RX here would reset the tail under a task that is advancing it (stale bytes
     * replayed); the task that owns RS485 RX restarts it (rs485_rx_needs_restart). */
    if (huart->Instance == USART3) {
        g_plc_hal_rs485RxErr = true;
    }
}

/* Upload chunk write. A failure is reported (the chunk gets ERR_STORAGE and MaraFlow retries or
 * shows the error) instead of silently switching to RAM-only; the EEPROM stays enabled. */
static bool eeprom_storage_write(uint32_t offset, const uint8_t *p_data, uint16_t lenBytes)
{
    uint32_t addr = PLC_HAL_EEPROM_IMG_ADDR + offset;
    if ((addr + lenBytes) > PLC_HAL_EEPROM_RET_ADDR) {
        return false;
    }

    eeprom_lock();
    bool ok = eeprom_probe_locked();
    if (ok && BL24C256A_Write(&g_plc_hal_eeprom, (uint16_t)addr, p_data, lenBytes) != BL24C256A_OK) {
        recover_i2c1();
        ok = (BL24C256A_Write(&g_plc_hal_eeprom, (uint16_t)addr, p_data, lenBytes) == BL24C256A_OK);
    }
    eeprom_unlock();
    return ok;
}

static bool eeprom_storage_read(uint32_t offset, uint8_t *p_buf, uint16_t lenBytes)
{
    if (!g_plc_hal_eepromReady) {
        return false;
    }
    uint32_t addr = PLC_HAL_EEPROM_IMG_ADDR + offset;
    if ((addr + lenBytes) > PLC_HAL_EEPROM_RET_ADDR) {
        return false;
    }

    eeprom_lock();
    bool ok = (BL24C256A_Read(&g_plc_hal_eeprom, (uint16_t)addr, p_buf, lenBytes) == BL24C256A_OK);
    eeprom_unlock();
    return ok;
}

static void reset_shield_peripherals(void)
{
    /* TIM7 stop and the NULLing of the bit-bang drivers' port pointers are one step for the VM
     * task: restarting TIM7 for a DS18B20 or CH455G transfer in between would let the TIM7 ISR
     * write through a NULL port. Motion state goes with them (a new program starts at 0). */
    int32_t lock = task_lock();
    HW_TIM7_DeInit();
    DS18B20_ResetAll();
    CH455G_ResetAll();
    reset_motion_state();
    task_unlock(lock);
    TMP75_ResetAll();
    BME280_ResetAll();
    SHT40_ResetAll();
    REST_ResetAll();
    modbus_rtu_master_reset_all();
}

static void format_ch455g_number(float val, uint8_t dec, uint8_t digitMask, uint8_t segOut[4])
{
    memset(segOut, 0, 4U);
    uint8_t activeSlots[4];
    uint8_t activeCount = 0U;
    for (uint8_t i = 0U; i < 4U; i++) {
        if ((digitMask & (1U << i)) != 0U) {
            activeSlots[activeCount++] = i;
        }
    }
    if (activeCount == 0U) {
        return;
    }

    if (dec >= activeCount) {
        dec = (uint8_t)(activeCount - 1U);
    }

    static const int32_t kPow10[4] = {1, 10, 100, 1000};
    float scaledF = val * (float)kPow10[dec];
    bool  neg     = (scaledF < -0.5f);
    int32_t mag   = (int32_t)llroundf(fabsf(scaledF));
    int32_t maxMag = kPow10[activeCount] - 1;
    if (neg && activeCount > 1U) {
        maxMag = kPow10[activeCount - 1U] - 1;
    } else if (neg && activeCount == 1U) {
        maxMag = 0;
    }

    if (mag > maxMag || isnan(val) || isinf(val)) {
        for (uint8_t i = 0U; i < activeCount; i++) {
            segOut[activeSlots[i]] = CH455G_EncodeDigit(-2, false); // "----"
        }
        return;
    }

    int32_t digits[4] = {-1, -1, -1, -1};
    uint8_t dpIdx = (dec > 0U) ? (uint8_t)(activeCount - 1U - dec) : 0xFFU;
    uint8_t pos = activeCount;
    int32_t tmp = mag;
    do {
        pos--;
        digits[pos] = tmp % 10;
        tmp /= 10;
    } while (pos > 0U && (tmp > 0 || (activeCount - pos) <= dec));

    if (neg && pos > 0U) {
        pos--;
        digits[pos] = -2;
    }

    for (uint8_t i = 0U; i < activeCount; i++) {
        bool hasDp = (dec > 0U) && (i == dpIdx);
        segOut[activeSlots[i]] = CH455G_EncodeDigit(digits[i], hasDp);
    }
}

static int32_t hal_comm_exec(uint8_t busType, uint16_t descId, int64_t txVal, int64_t *p_rxVal, int32_t *p_err)
{
    if (busType == VM_COMM_TMP75) {
        uint8_t addr7 = (uint8_t)(descId & 0x7FU);
        float tempC = 0.0f;
        bool ok = false;
        TMP75_GetCached(addr7, &tempC, &ok);
        uint32_t fBits = 0U;
        memcpy(&fBits, &tempC, sizeof(fBits));
        if (p_rxVal != NULL) { *p_rxVal = (int64_t)(uint64_t)fBits; }
        if (p_err != NULL)   { *p_err = ok ? 0 : 1; }
        return ok ? 0 : -1;
    }

    if (busType == VM_COMM_DS18B20) {
        uint8_t dioPin   = (uint8_t)(descId & 0xFFU);
        uint8_t busIndex = (uint8_t)((descId >> 8U) & 0xFFU);
        if (dioPin >= PLC_DIO_MAX_INDEX || kDioMap[dioPin].p_port == NULL) {
            if (p_err != NULL) { *p_err = 1; }
            return -1;
        }
        g_plc_hal_dioMode[dioPin] = DIO_MODE_PERIPH;
        g_plc_hal_dsPinMask |= (1UL << dioPin);

        float tempC = 0.0f;
        bool ok = false;
        DS18B20_PollAndRead(kDioMap[dioPin].p_port, kDioMap[dioPin].pin,
                            (uint64_t)txVal, busIndex, HAL_GetTick(), &tempC, &ok);
        uint32_t fBits = 0U;
        memcpy(&fBits, &tempC, sizeof(fBits));
        if (p_rxVal != NULL) { *p_rxVal = (int64_t)(uint64_t)fBits; }
        if (p_err != NULL)   { *p_err = ok ? 0 : 1; }
        return ok ? 0 : -1;
    }

    if (busType == VM_COMM_CH455G) {
        uint8_t sclDio = (uint8_t)(descId & 0xFFU);
        uint8_t sdaDio = (uint8_t)((descId >> 8U) & 0xFFU);
        if (sclDio >= PLC_DIO_MAX_INDEX || kDioMap[sclDio].p_port == NULL ||
            sdaDio >= PLC_DIO_MAX_INDEX || kDioMap[sdaDio].p_port == NULL) {
            if (p_err != NULL) { *p_err = 1; }
            return -1;
        }
        g_plc_hal_dioMode[sclDio] = DIO_MODE_PERIPH;
        g_plc_hal_dioMode[sdaDio] = DIO_MODE_PERIPH;
        CH455G_EnsureInit(kDioMap[sclDio].p_port, kDioMap[sclDio].pin,
                          kDioMap[sdaDio].p_port, kDioMap[sdaDio].pin);

        uint64_t packed = (uint64_t)txVal;
        uint8_t  brt       = (uint8_t)((packed >> 36U) & 0x0FU);
        uint8_t  digitMask = (uint8_t)((packed >> 40U) & 0x0FU);
        bool     enable    = ((packed >> 44U) & 0x01U) != 0U;
        uint8_t  mode      = (uint8_t)((packed >> 45U) & 0x01U);

        uint8_t segBytes[4] = {0U, 0U, 0U, 0U};
        if (enable) {
            if (mode == 0U) {
                uint32_t fBits = (uint32_t)(packed & 0xFFFFFFFFULL);
                float val = 0.0f;
                memcpy(&val, &fBits, sizeof(val));
                uint8_t dec = (uint8_t)((packed >> 32U) & 0x0FU);
                format_ch455g_number(val, dec, digitMask, segBytes);
            } else {
                for (uint8_t i = 0U; i < 4U; i++) {
                    segBytes[i] = ((digitMask & (1U << i)) != 0U)
                                ? (uint8_t)((packed >> (i * 8U)) & 0xFFU)
                                : 0x00U;
                }
            }
        }
        CH455G_Update(enable, brt, segBytes);
        if (p_err != NULL) { *p_err = 0; }
        return 0;
    }

    if (busType == VM_COMM_MODBUS_RTU) {
        return modbus_rtu_master_exec(descId, txVal, p_rxVal, p_err);
    }

    if (busType == VM_COMM_BME280) {
        uint8_t addr7 = (uint8_t)(descId & 0x7FU);
        float tempC = 0.0f, humPct = 0.0f, pressHpa = 0.0f;
        bool ok = false;
        BME280_GetCached(addr7, &tempC, &humPct, &pressHpa, &ok);
        int16_t  t_x100 = (int16_t)lroundf(tempC * 100.0f);
        uint16_t h_x100 = (uint16_t)lroundf((humPct < 0.0f) ? 0.0f : ((humPct > 100.0f) ? 10000.0f : humPct * 100.0f));
        uint32_t p_pa   = (uint32_t)lroundf((pressHpa < 0.0f) ? 0.0f : pressHpa * 100.0f);
        uint64_t packed = ((uint64_t)(uint16_t)t_x100) |
                          ((uint64_t)h_x100 << 16U) |
                          ((uint64_t)p_pa << 32U);
        if (p_rxVal != NULL) { *p_rxVal = (int64_t)packed; }
        if (p_err != NULL)   { *p_err = ok ? 0 : 1; }
        return ok ? 0 : -1;
    }

    if (busType == VM_COMM_SHT40) {
        uint8_t addr7 = (uint8_t)(descId & 0x7FU);
        float tempC = 0.0f, humPct = 0.0f;
        bool ok = false;
        SHT40_GetCached(addr7, &tempC, &humPct, &ok);
        int16_t  t_x100 = (int16_t)lroundf(tempC * 100.0f);
        uint16_t h_x100 = (uint16_t)lroundf((humPct < 0.0f) ? 0.0f : ((humPct > 100.0f) ? 10000.0f : humPct * 100.0f));
        uint64_t packed = ((uint64_t)(uint16_t)t_x100) | ((uint64_t)h_x100 << 16U);
        if (p_rxVal != NULL) { *p_rxVal = (int64_t)packed; }
        if (p_err != NULL)   { *p_err = ok ? 0 : 1; }
        return ok ? 0 : -1;
    }

    if (busType == VM_COMM_REST_GET || busType == VM_COMM_REST_POST) {
        const VmRestReq_t *p_vmReq = (const VmRestReq_t *)(uintptr_t)txVal;
        RestReqParams_t req = {
            .p_url      = p_vmReq->p_url,
            .urlLen     = p_vmReq->urlLen,
            .p_jsonKey  = p_vmReq->p_jsonKey,
            .keyLen     = p_vmReq->keyLen,
            .timeoutMs  = p_vmReq->timeoutMs,
            .txFloatVal = p_vmReq->txFloatVal
        };
        float outVal = 0.0f;
        int32_t httpSt = -1;
        bool ready = false;
        bool ethReady = PLC_HAL_IsEthMode() && netif_default != NULL && netif_is_up(netif_default);
        REST_Exec(descId, (busType == VM_COMM_REST_POST), &req, ethReady, &outVal, &httpSt, &ready);
        uint32_t fBits = 0U;
        memcpy(&fBits, &outVal, sizeof(fBits));
        uint64_t packed = ((uint64_t)fBits) |
                          ((uint64_t)(uint16_t)(int16_t)httpSt << 32U) |
                          ((uint64_t)(ready ? 1U : 0U) << 48U);
        if (p_rxVal != NULL) { *p_rxVal = (int64_t)packed; }
        if (p_err != NULL)   { *p_err = (httpSt >= 200 && httpSt < 300) ? 0 : 1; }
        return 0;
    }

    if (p_err != NULL) { *p_err = 1; }
    return -1;
}

static uint8_t hal_onewire_scan(uint8_t dioPin, uint8_t *p_outRoms8, uint8_t maxSensors)
{
    if (dioPin >= PLC_DIO_MAX_INDEX || kDioMap[dioPin].p_port == NULL || p_outRoms8 == NULL) {
        return 0U;
    }
    // The scan pulses the pin low and leaves it open-drain: only a free pin or one of the
    // program's own DS18B20 buses may be scanned.
    PlcDioMode_t mode  = g_plc_hal_dioMode[dioPin];
    bool         dsBus = (mode == DIO_MODE_PERIPH) && ((g_plc_hal_dsPinMask & (1UL << dioPin)) != 0U);
    if (mode != DIO_MODE_UNCONFIGURED && !dsBus) {
        return PROT_ONEWIRE_PIN_BUSY;
    }
    GPIO_TypeDef *p_port = kDioMap[dioPin].p_port;
    uint16_t      pin    = kDioMap[dioPin].pin;
    uint32_t      pos    = (uint32_t)__builtin_ctz(pin);
    uint32_t      m2     = 3UL << (pos * 2U);
    uint32_t      moder  = p_port->MODER & m2;
    uint32_t      otyper = p_port->OTYPER & pin;
    uint32_t      ospeed = p_port->OSPEEDR & m2;
    uint32_t      pupdr  = p_port->PUPDR & m2;
    bool          high   = (p_port->ODR & pin) != 0U;

    uint8_t limit = (maxSensors < DS18B20_MAX_SENSORS) ? maxSensors : DS18B20_MAX_SENSORS;
    uint8_t found = DS18B20_ScanBus(p_port, pin, p_outRoms8, limit);

    if (!dsBus) {
        if (g_plc_hal_dioMode[dioPin] != DIO_MODE_UNCONFIGURED) {
            // The program claimed the pin during the scan: make its next access set it up again.
            g_plc_hal_dioMode[dioPin] = DIO_MODE_UNCONFIGURED;
        } else {
            // Put the free pin back the way it was found.
            p_port->BSRR = high ? (uint32_t)pin : ((uint32_t)pin << 16U);
            uint32_t primask = __get_PRIMASK();
            __disable_irq();
            p_port->PUPDR   = (p_port->PUPDR & ~m2) | pupdr;
            p_port->OSPEEDR = (p_port->OSPEEDR & ~m2) | ospeed;
            p_port->OTYPER  = (p_port->OTYPER & ~(uint32_t)pin) | otyper;
            p_port->MODER   = (p_port->MODER & ~m2) | moder;
            __set_PRIMASK(primask);
        }
    }
    return found;
}

static void enter_rom_dfu(void)
{
    HAL_PWR_EnableBkUpAccess();
    HAL_RTCEx_BKUPWrite(&hrtc, RTC_BKP_DR0, PLC_DFU_BKP_MAGIC);
    osDelay(20);
    NVIC_SystemReset();
}

/* Set in main() from RCC_CSR before the reset flags are cleared. */
extern volatile uint8_t plc_boot_iwdg_reset;

static void boot_set_program_fault(VmStatus_t err)
{
    g_plc_hal_vm.hasValidImage = false;
    g_plc_hal_vm.lastFaultCode = err;
    g_plc_hal_vm.lastFaultPc   = 0U;
    g_plc_hal_vm.runState      = VM_STATE_FAULT;
}

static void load_saved_program_from_eeprom(void)
{
    if (!g_plc_hal_eepromReady) {
        return;
    }

    PlcEepromHeader_t hdr;
    if (BL24C256A_READ_STRUCT(&g_plc_hal_eeprom, PLC_HAL_EEPROM_HDR_ADDR, &hdr) != BL24C256A_OK) {
        return;
    }

    PlcImgHdrStatus_t meta = plc_img_hdr_check_meta(&hdr);
    if (meta == PLC_IMG_HDR_EMPTY) {
        return;
    }
    if (meta != PLC_IMG_HDR_OK_NEW && meta != PLC_IMG_HDR_OK_LEGACY) {
        boot_set_program_fault(VM_ERR_BAD_CRC);
        return;
    }

    if (BL24C256A_Read(&g_plc_hal_eeprom,
                       PLC_HAL_EEPROM_IMG_ADDR,
                       g_plc_hal_vm.imageBuf,
                       hdr.imageSizeBytes) != BL24C256A_OK) {
        boot_set_program_fault(VM_ERR_BAD_CRC);
        return;
    }

    if (plc_img_hdr_verify_image(&hdr, g_plc_hal_vm.imageBuf, hdr.imageSizeBytes) != meta) {
        boot_set_program_fault(VM_ERR_BAD_CRC);
        return;
    }

    VmStatus_t loadSt = VM_LoadImage(&g_plc_hal_vm, g_plc_hal_vm.imageBuf, hdr.imageSizeBytes);
    if (loadSt != VM_OK) {
        boot_set_program_fault(loadSt);
        return;
    }

    if (plc_boot_iwdg_reset != 0U) {
        /* The watchdog fired (a hung task or a scan that starved the others): stay
         * STOPPED so the IDE can connect instead of looping through resets. */
        g_plc_hal_vm.lastFaultCode = VM_ERR_WATCHDOG;
    } else {
        VM_SetState(&g_plc_hal_vm,
                    (g_plc_hal_unitConfig.bootMode != 0U) ? VM_STATE_STOPPED : VM_STATE_RUNNING);
    }
}

static void ensure_eeprom_ready(void)
{
    if (g_plc_hal_eepromMutex == NULL) {
        g_plc_hal_eepromMutex = osMutexNew(NULL);
    }
    if (g_plc_hal_eepromReady) {
        return;
    }
    g_plc_hal_eepromReady = (BL24C256A_Init(&g_plc_hal_eeprom, &hi2c1, 0U) == BL24C256A_OK);
    if (!g_plc_hal_eepromReady) {
        recover_i2c1();
        for (uint8_t addrPins = 0U; addrPins <= BL24C256A_ADDR_PINS_MAX; addrPins++) {
            if (BL24C256A_Init(&g_plc_hal_eeprom, &hi2c1, addrPins) == BL24C256A_OK) {
                g_plc_hal_eepromReady = true;
                break;
            }
        }
    }
}

static uint32_t modbus_map_crc32(const PlcEepromModbusMap_t *p_rec)
{
    return VM_CalcCrc32((const uint8_t *)&p_rec->count,
                        (uint32_t)(sizeof(PlcEepromModbusMap_t) - offsetof(PlcEepromModbusMap_t, count)));
}

static void load_modbus_map_from_eeprom(void)
{
    g_plc_hal_modbusMapCount = 0U;
    if (!g_plc_hal_eepromReady) {
        return;
    }
    PlcEepromModbusMap_t rec;
    eeprom_lock();
    Bl24c256aStatus_t st = BL24C256A_READ_STRUCT(&g_plc_hal_eeprom, PLC_HAL_EEPROM_MBMAP_ADDR, &rec);
    eeprom_unlock();
    if (st == BL24C256A_OK &&
        rec.magic == PLC_HAL_EEPROM_MBMAP_MAGIC &&
        rec.count <= PROT_MAX_MODBUS_MAP_ENTRIES &&
        rec.crc32 == modbus_map_crc32(&rec)) {
        g_plc_hal_modbusMapCount = rec.count;
        if (rec.count > 0U) {
            memcpy(g_plc_hal_modbusMap, rec.entries, (size_t)rec.count * sizeof(ProtModbusMapEntry_t));
        }
    }
}

static uint8_t hal_modbus_map_get(ProtModbusMapEntry_t *p_outEntries, uint8_t maxEntries)
{
    uint8_t n = (g_plc_hal_modbusMapCount < maxEntries) ? g_plc_hal_modbusMapCount : maxEntries;
    if (p_outEntries != NULL && n > 0U) {
        memcpy(p_outEntries, g_plc_hal_modbusMap, (size_t)n * sizeof(ProtModbusMapEntry_t));
    }
    return n;
}

static bool hal_modbus_map_set(const ProtModbusMapEntry_t *p_entries, uint8_t count)
{
    if (count > PROT_MAX_MODBUS_MAP_ENTRIES || (count > 0U && p_entries == NULL)) {
        return false;
    }
    g_plc_hal_modbusMapCount = count;
    if (count > 0U) {
        memcpy(g_plc_hal_modbusMap, p_entries, (size_t)count * sizeof(ProtModbusMapEntry_t));
    }
    PlcEepromModbusMap_t rec;
    memset(&rec, 0, sizeof(rec));
    rec.magic = PLC_HAL_EEPROM_MBMAP_MAGIC;
    rec.count = count;
    if (count > 0U) {
        memcpy(rec.entries, p_entries, (size_t)count * sizeof(ProtModbusMapEntry_t));
    }
    rec.crc32 = modbus_map_crc32(&rec);
    return eeprom_update_record(PLC_HAL_EEPROM_MBMAP_ADDR, &rec, sizeof(rec));
}

/* ------------------------------------------------------------------ MQTT publisher config */

static uint32_t crc32_bytes(const void *p_data, size_t lenBytes)
{
    return VM_CalcCrc32((const uint8_t *)p_data, (uint32_t)lenBytes);
}

// Terminate a fixed text field and zero everything after the terminator, so records compare equal.
// When topicSafe, MQTT wildcards and control characters become '_'.
static void norm_text_field(char *p_field, size_t fieldBytes, bool topicSafe)
{
    p_field[fieldBytes - 1U] = '\0';
    size_t n = strlen(p_field);
    if (topicSafe) {
        for (size_t i = 0U; i < n; i++) {
            char c = p_field[i];
            if (c == '+' || c == '#' || (uint8_t)c < 0x20U || (uint8_t)c >= 0x7FU) {
                p_field[i] = '_';
            }
        }
    }
    memset(&p_field[n], 0, fieldBytes - n);
}

static void normalize_mqtt_config(ProtMqttConfig_t *p_cfg)
{
    norm_text_field(p_cfg->brokerHost, sizeof(p_cfg->brokerHost), false);
    norm_text_field(p_cfg->clientId,   sizeof(p_cfg->clientId),   true);
    norm_text_field(p_cfg->username,   sizeof(p_cfg->username),   false);
    norm_text_field(p_cfg->password,   sizeof(p_cfg->password),   false);
    norm_text_field(p_cfg->baseTopic,  sizeof(p_cfg->baseTopic),  true);
    p_cfg->enabled = (p_cfg->enabled != 0U) ? 1U : 0U;
    if (p_cfg->trigger > (uint8_t)PROT_MQTT_TRIGGER_BOTH) {
        p_cfg->trigger = (uint8_t)PROT_MQTT_TRIGGER_BOTH;
    }
    if (p_cfg->brokerPort == 0U) {
        p_cfg->brokerPort = 1883U;
    }
    if (p_cfg->intervalMs < 100U) {
        p_cfg->intervalMs = 100U;
    } else if (p_cfg->intervalMs > 86400000U) {
        p_cfg->intervalMs = 86400000U;
    }
}

static void set_default_mqtt_config(void)
{
    memset(&g_plc_hal_mqttCfg, 0, sizeof(g_plc_hal_mqttCfg));
    g_plc_hal_mqttCfg.enabled      = 0U;
    g_plc_hal_mqttCfg.trigger      = (uint8_t)PROT_MQTT_TRIGGER_BOTH;
    g_plc_hal_mqttCfg.brokerPort   = 1883U;
    g_plc_hal_mqttCfg.intervalMs   = 5000U;
    g_plc_hal_mqttCfg.keepAliveSec = 60U;
    g_plc_hal_mqttCfg.minGapMs     = 200U;
    strncpy(g_plc_hal_mqttCfg.baseTopic, "plc", sizeof(g_plc_hal_mqttCfg.baseTopic) - 1U);
}

static bool mqtt_target_valid(uint8_t kind, uint16_t idx)
{
    switch (kind) {
        case PROT_MB_TARGET_DI:
        case PROT_MB_TARGET_DO:       return idx < PLC_DIO_MAX_INDEX && kDioMap[idx].p_port != NULL;
        case PROT_MB_TARGET_AI:       return idx < PLC_ADC_COUNT;
        case PROT_MB_TARGET_AO:       return idx < PLC_DAC_COUNT;
        case PROT_MB_TARGET_VM_BOOL:  return idx < VM_MAX_BOOL_SLOTS;
        case PROT_MB_TARGET_VM_INT:   return idx < VM_MAX_INT_SLOTS;
        case PROT_MB_TARGET_VM_FLOAT: return idx < VM_MAX_FLOAT_SLOTS;
        default:                      return false;
    }
}

// Runs on the lwIP tcpip thread: plain reads only (never ensure_dio_mode, which would flip a pin).
static bool hal_mqtt_read_value(uint8_t kind, uint16_t idx, MqttPubValue_t *p_out)
{
    if (p_out == NULL || !mqtt_target_valid(kind, idx)) {
        return false;
    }
    p_out->isFloat = false;
    p_out->i       = 0;
    p_out->f       = 0.0f;
    switch (kind) {
        case PROT_MB_TARGET_DI:
        case PROT_MB_TARGET_DO:
            p_out->i = ((kDioMap[idx].p_port->IDR & kDioMap[idx].pin) != 0U) ? 1 : 0;
            return true;
        case PROT_MB_TARGET_AI:
            p_out->i = (int32_t)plc_adc_raw[idx];
            return true;
        case PROT_MB_TARGET_AO:
            p_out->i = (int32_t)HAL_DAC_GetValue(&hdac, (idx == 0U) ? DAC_CHANNEL_1 : DAC_CHANNEL_2);
            return true;
        case PROT_MB_TARGET_VM_BOOL:
            p_out->i = (g_plc_hal_vm.boolRam[idx] != 0U) ? 1 : 0;
            return true;
        case PROT_MB_TARGET_VM_INT:
            p_out->i = g_plc_hal_vm.intRam[idx];
            return true;
        case PROT_MB_TARGET_VM_FLOAT:
            p_out->isFloat = true;
            p_out->f       = g_plc_hal_vm.floatRam[idx];
            return true;
        default:
            return false;
    }
}

static void load_mqtt_from_eeprom(void)
{
    if (!g_plc_hal_eepromReady) {
        return;
    }
    PlcEepromMqttConfig_t cfgRec;
    eeprom_lock();
    Bl24c256aStatus_t st = BL24C256A_READ_STRUCT(&g_plc_hal_eeprom, PLC_HAL_EEPROM_MQTT_CFG_ADDR, &cfgRec);
    eeprom_unlock();
    if (st == BL24C256A_OK && cfgRec.magic == PLC_HAL_EEPROM_MQTT_CFG_MAGIC &&
        cfgRec.crc32 == crc32_bytes(&cfgRec.config, sizeof(cfgRec.config))) {
        g_plc_hal_mqttCfg = cfgRec.config;
        normalize_mqtt_config(&g_plc_hal_mqttCfg);
    }
    memset(&cfgRec, 0, sizeof(cfgRec));

    PlcEepromMqttMap_t *p_rec = &g_plc_hal_mqttMapStage;
    eeprom_lock();
    st = BL24C256A_READ_STRUCT(&g_plc_hal_eeprom, PLC_HAL_EEPROM_MQTT_MAP_ADDR, p_rec);
    eeprom_unlock();
    if (st == BL24C256A_OK && p_rec->magic == PLC_HAL_EEPROM_MQTT_MAP_MAGIC &&
        p_rec->count <= PROT_MAX_MQTT_MAP_ENTRIES &&
        p_rec->crc32 == crc32_bytes(&p_rec->count, sizeof(*p_rec) - offsetof(PlcEepromMqttMap_t, count))) {
        MQTT_Pub_SetMap(p_rec->entries, p_rec->count);
    }
}

static bool hal_mqtt_config_get(ProtMqttConfig_t *p_outCfg, ProtMqttStatus_t *p_outStatus)
{
    if (p_outCfg != NULL) {
        *p_outCfg = g_plc_hal_mqttCfg;
    }
    if (p_outStatus != NULL) {
        MQTT_Pub_GetStatus(p_outStatus);
        if (!PLC_HAL_IsEthMode() && g_plc_hal_mqttCfg.enabled != 0U) {
            p_outStatus->state = (uint8_t)PROT_MQTT_STATE_NO_NETWORK;   /* USB mode: no Ethernet */
        }
    }
    return true;
}

static bool hal_mqtt_config_set(const ProtMqttConfig_t *p_cfg, bool keepPassword)
{
    if (p_cfg == NULL) {
        return false;
    }
    ProtMqttConfig_t cfg = *p_cfg;
    if (keepPassword) {
        memcpy(cfg.password, g_plc_hal_mqttCfg.password, sizeof(cfg.password));
    }
    normalize_mqtt_config(&cfg);
    g_plc_hal_mqttCfg = cfg;
    MQTT_Pub_Configure(&g_plc_hal_mqttCfg, g_plc_hal_unitConfig.unitName);

    PlcEepromMqttConfig_t rec;
    memset(&rec, 0, sizeof(rec));
    rec.magic  = PLC_HAL_EEPROM_MQTT_CFG_MAGIC;
    rec.config = cfg;
    rec.crc32  = crc32_bytes(&rec.config, sizeof(rec.config));
    bool ok = eeprom_update_record(PLC_HAL_EEPROM_MQTT_CFG_ADDR, &rec, sizeof(rec));
    memset(&rec, 0, sizeof(rec));
    memset(&cfg, 0, sizeof(cfg));
    return ok;
}

static const ProtMqttMapEntry_t *hal_mqtt_map_get(uint8_t *p_outCount)
{
    return MQTT_Pub_GetMap(p_outCount);
}

static bool hal_mqtt_map_set_page(uint8_t total, uint8_t offset, const ProtMqttMapEntry_t *p_entries,
                                  uint8_t count, bool *p_committed)
{
    *p_committed = false;
    if (total > PROT_MAX_MQTT_MAP_ENTRIES || ((uint16_t)offset + count) > total ||
        (count > 0U && p_entries == NULL)) {
        return false;
    }
    if (offset == 0U) {
        g_plc_hal_mqttMapStaging = true;
        g_plc_hal_mqttMapTotal   = total;
        g_plc_hal_mqttMapNext    = 0U;
    } else if (!g_plc_hal_mqttMapStaging || total != g_plc_hal_mqttMapTotal ||
               offset != g_plc_hal_mqttMapNext) {
        g_plc_hal_mqttMapStaging = false;
        return false;
    }

    PlcEepromMqttMap_t *p_rec = &g_plc_hal_mqttMapStage;
    for (uint8_t i = 0U; i < count; i++) {
        ProtMqttMapEntry_t e = p_entries[i];
        if (!mqtt_target_valid(e.targetKind, e.targetIdx)) {
            g_plc_hal_mqttMapStaging = false;
            return false;
        }
        bool isBool = (e.targetKind == PROT_MB_TARGET_DI || e.targetKind == PROT_MB_TARGET_DO ||
                       e.targetKind == PROT_MB_TARGET_VM_BOOL);
        e.flags &= PROT_MQTT_ROW_RETAIN;
        if (e.decimals > 6U) {
            e.decimals = 6U;
        }
        if (isBool || !(e.deadband > 0.0f) || isinf(e.deadband)) {
            e.deadband = 0.0f;      /* also clears negative and NaN */
        }
        norm_text_field(e.name, sizeof(e.name), true);
        p_rec->entries[offset + i] = e;
    }
    g_plc_hal_mqttMapNext = (uint8_t)(offset + count);
    if (g_plc_hal_mqttMapNext < total) {
        return true;
    }

    /* Last page: apply and persist. */
    g_plc_hal_mqttMapStaging = false;
    *p_committed = true;
    p_rec->magic = PLC_HAL_EEPROM_MQTT_MAP_MAGIC;
    p_rec->count = total;
    memset(p_rec->reserved, 0, sizeof(p_rec->reserved));
    memset(&p_rec->entries[total], 0, (size_t)(PROT_MAX_MQTT_MAP_ENTRIES - total) * sizeof(ProtMqttMapEntry_t));
    p_rec->crc32 = crc32_bytes(&p_rec->count, sizeof(*p_rec) - offsetof(PlcEepromMqttMap_t, count));
    MQTT_Pub_SetMap(p_rec->entries, total);
    return eeprom_update_record(PLC_HAL_EEPROM_MQTT_MAP_ADDR, p_rec, sizeof(*p_rec));
}

static uint32_t unit_config_crc32(const PlcEepromUnitConfig_t *p_rec)
{
    return VM_CalcCrc32((const uint8_t *)&p_rec->config,
                        (uint32_t)(sizeof(p_rec->config) + sizeof(p_rec->password)));
}

static void set_default_unit_config(void)
{
    memset(&g_plc_hal_unitConfig, 0, sizeof(g_plc_hal_unitConfig));
    strncpy(g_plc_hal_unitConfig.unitName, "duinos", sizeof(g_plc_hal_unitConfig.unitName) - 1U);
    g_plc_hal_unitConfig.stationId         = 1U;
    g_plc_hal_unitConfig.ipMode            = 1U; /* STATIC by default; configurable from MaraFlow */
    g_plc_hal_unitConfig.staticIp[0]       = 192U; g_plc_hal_unitConfig.staticIp[1] = 168U;
    g_plc_hal_unitConfig.staticIp[2]       = 1U;   g_plc_hal_unitConfig.staticIp[3] = 77U;
    g_plc_hal_unitConfig.subnetMask[0]     = 255U; g_plc_hal_unitConfig.subnetMask[1] = 255U;
    g_plc_hal_unitConfig.subnetMask[2]     = 255U; g_plc_hal_unitConfig.subnetMask[3] = 0U;
    g_plc_hal_unitConfig.gateway[0]        = 192U; g_plc_hal_unitConfig.gateway[1] = 168U;
    g_plc_hal_unitConfig.gateway[2]        = 1U;   g_plc_hal_unitConfig.gateway[3] = 1U;
    g_plc_hal_unitConfig.tcpPort           = PLC_ETH_TCP_PORT;
    g_plc_hal_unitConfig.runOutputPin      = 0xFFU;
    g_plc_hal_unitConfig.faultOutputPin    = 0xFFU;
    g_plc_hal_unitConfig.estopOutputPin    = 0xFFU;
    g_plc_hal_unitConfig.bootMode          = 0U;
    g_plc_hal_unitConfig.safeOutputsOnStop = 1U;
    g_plc_hal_unitConfig.watchdogEnabled   = 1U;
    g_plc_hal_unitConfig.rs485Mode         = (uint8_t)PROT_RS485_MODE_MARAPROT;
    g_plc_hal_unitConfig.rs485BaudIndex    = 4U;
    g_plc_hal_unitConfig.commMode          = PLC_HAL_IsEthMode() ? 1U : 0U;
    g_plc_hal_unitConfig.ntpEnabled        = 0U; /* Opt-in, OFF by default */
    strncpy(g_plc_hal_unitConfig.ntpServer, "pool.ntp.org", sizeof(g_plc_hal_unitConfig.ntpServer) - 1U);
    strncpy(g_plc_hal_password, "admin", PROT_MAX_PASSWORD_BYTES);
    g_plc_hal_password[PROT_MAX_PASSWORD_BYTES] = '\0';
}

static uint32_t unit_config_ext_crc32(const PlcEepromUnitConfigExt_t *p_rec)
{
    return VM_CalcCrc32((const uint8_t *)&p_rec->layoutVersion,
                        (uint32_t)(sizeof(*p_rec) - offsetof(PlcEepromUnitConfigExt_t, layoutVersion)));
}

static void set_default_unit_config_ext(void)
{
    memset(&g_plc_hal_unitConfigExt, 0, sizeof(g_plc_hal_unitConfigExt));
    g_plc_hal_unitConfigExt.layoutVersion = PROT_UNIT_CONFIG_EXT_VER;
    g_plc_hal_unitConfigExt.dstRule       = PROT_DST_NONE;
    g_plc_hal_unitConfigExt.utcOffsetMin  = 0;
    memset(g_plc_hal_operatorPin, 0, sizeof(g_plc_hal_operatorPin));
}

void PLC_HAL_SyncCommModeFromEeprom(void)
{
    /* Called early in main() right after MX_I2C1_Init(), before FreeRTOS/ETH/USB init.
     * On cold power-on RTC->BKP2R is 0; if EEPROM says ETH mode (1), set BKP2R and reboot
     * cleanly into the 150 MHz ETH clock tree. */
    Bl24c256aDev_t dev;
    bool ready = (BL24C256A_Init(&dev, &hi2c1, 0U) == BL24C256A_OK);
    if (!ready) {
        for (uint8_t addrPins = 0U; addrPins <= BL24C256A_ADDR_PINS_MAX; addrPins++) {
            if (BL24C256A_Init(&dev, &hi2c1, addrPins) == BL24C256A_OK) {
                ready = true;
                break;
            }
        }
    }
    if (!ready) {
        return;
    }

    PlcEepromUnitConfig_t rec;
    if (BL24C256A_READ_STRUCT(&dev, PLC_HAL_EEPROM_CFG_ADDR, &rec) == BL24C256A_OK &&
        rec.magic == PLC_HAL_EEPROM_CFG_MAGIC &&
        rec.crc32 == unit_config_crc32(&rec)) {
        bool wantEth = (rec.config.commMode != 0U);
        bool curEth  = PLC_HAL_IsEthMode();
        if (wantEth != curEth) {
            HAL_PWR_EnableBkUpAccess();
            RTC->BKP2R = wantEth ? PLC_ETH_BKP_MAGIC : 0U;
            __DSB();
            NVIC_SystemReset();
        }
    }
}

void PLC_HAL_LoadUnitConfig(void)
{
    if (g_plc_hal_unitConfigLoaded) {
        return;
    }
    set_default_unit_config();
    set_default_unit_config_ext();
    ensure_eeprom_ready();
    if (g_plc_hal_eepromReady) {
        PlcEepromUnitConfig_t rec;
        eeprom_lock();
        Bl24c256aStatus_t st = BL24C256A_READ_STRUCT(&g_plc_hal_eeprom, PLC_HAL_EEPROM_CFG_ADDR, &rec);
        eeprom_unlock();
        if (st == BL24C256A_OK &&
            rec.magic == PLC_HAL_EEPROM_CFG_MAGIC &&
            rec.crc32 == unit_config_crc32(&rec)) {
            g_plc_hal_unitConfig = rec.config;
            g_plc_hal_unitConfig.unitName[sizeof(g_plc_hal_unitConfig.unitName) - 1U] = '\0';
            if (g_plc_hal_unitConfig.tcpPort == 0U) {
                g_plc_hal_unitConfig.tcpPort = PLC_ETH_TCP_PORT;
            }
            if (g_plc_hal_unitConfig.rs485Mode > (uint8_t)PROT_RS485_MODE_MODBUS_SLAVE) {
                g_plc_hal_unitConfig.rs485Mode = (uint8_t)PROT_RS485_MODE_MARAPROT;
            }
            if (g_plc_hal_unitConfig.rs485BaudIndex > 7U) {
                g_plc_hal_unitConfig.rs485BaudIndex = 4U;
            }
            if (g_plc_hal_unitConfig.stationId < 1U || g_plc_hal_unitConfig.stationId > 247U) {
                g_plc_hal_unitConfig.stationId = 1U;   /* 0 is the Modbus broadcast address */
            }
            memcpy(g_plc_hal_password, rec.password, sizeof(g_plc_hal_password));
            g_plc_hal_password[PROT_MAX_PASSWORD_BYTES] = '\0';
        }

        PlcEepromUnitConfigExt_t recExt;
        eeprom_lock();
        Bl24c256aStatus_t stExt = BL24C256A_READ_STRUCT(&g_plc_hal_eeprom, PLC_HAL_EEPROM_CFGX_ADDR, &recExt);
        eeprom_unlock();
        if (stExt == BL24C256A_OK &&
            recExt.magic == PLC_HAL_EEPROM_CFGX_MAGIC &&
            recExt.layoutVersion == PROT_UNIT_CONFIG_EXT_VER &&
            recExt.crc32 == unit_config_ext_crc32(&recExt)) {
            g_plc_hal_unitConfigExt.layoutVersion = PROT_UNIT_CONFIG_EXT_VER;
            g_plc_hal_unitConfigExt.dstRule       = (recExt.dstRule <= PROT_DST_EU) ? recExt.dstRule : PROT_DST_NONE;
            g_plc_hal_unitConfigExt.utcOffsetMin  = TZ_OffsetMinValid(recExt.utcOffsetMin) ? recExt.utcOffsetMin : 0;
            memcpy(g_plc_hal_unitConfigExt.dnsServer, recExt.dnsServer, 4U);
            memcpy(g_plc_hal_operatorPin, recExt.operatorPin, sizeof(g_plc_hal_operatorPin));
            g_plc_hal_operatorPin[PROT_MAX_PIN_BYTES] = '\0';
        }
        memset(&recExt, 0, sizeof(recExt));
    }
    g_plc_hal_unitConfigLoaded = true;
}

const ProtUnitConfig_t *PLC_HAL_GetUnitConfig(void)
{
    if (!g_plc_hal_unitConfigLoaded) {
        set_default_unit_config();
        set_default_unit_config_ext();
    }
    return &g_plc_hal_unitConfig;
}

const ProtUnitConfigExt_t *PLC_HAL_GetUnitConfigExt(void)
{
    if (!g_plc_hal_unitConfigLoaded) {
        set_default_unit_config();
        set_default_unit_config_ext();
    }
    return &g_plc_hal_unitConfigExt;
}

static void sync_prot_unit_config(ProtInstance_t *p_prot)
{
    p_prot->unitConfig          = g_plc_hal_unitConfig;
    p_prot->unitConfigExt       = g_plc_hal_unitConfigExt;
    p_prot->transport.stationId = g_plc_hal_unitConfig.stationId;
    strncpy(p_prot->password, g_plc_hal_password, PROT_MAX_PASSWORD_BYTES);
    p_prot->password[PROT_MAX_PASSWORD_BYTES] = '\0';
    strncpy(p_prot->operatorPin, g_plc_hal_operatorPin, PROT_MAX_PIN_BYTES);
    p_prot->operatorPin[PROT_MAX_PIN_BYTES] = '\0';
    p_prot->authRequired = (p_prot->password[0] != '\0');
}

static bool hal_unit_config_saved(const ProtUnitConfig_t *p_cfg, const char *p_password)
{
    if (p_cfg == NULL) {
        return false;
    }
    const ProtUnitConfig_t oldCfg = g_plc_hal_unitConfig;
    uint8_t preservedCommMode = g_plc_hal_unitConfig.commMode;
    g_plc_hal_unitConfig = *p_cfg;
    g_plc_hal_unitConfig.commMode = preservedCommMode;
    g_plc_hal_unitConfig.unitName[sizeof(g_plc_hal_unitConfig.unitName) - 1U] = '\0';
    g_plc_hal_unitConfig.ntpServer[sizeof(g_plc_hal_unitConfig.ntpServer) - 1U] = '\0';
    if (g_plc_hal_unitConfig.tcpPort == 0U) {
        g_plc_hal_unitConfig.tcpPort = PLC_ETH_TCP_PORT;
    }
    bool pwChanged = false;
    if (p_password != NULL && p_password != g_plc_hal_password) {
        pwChanged = (strncmp(g_plc_hal_password, p_password, PROT_MAX_PASSWORD_BYTES) != 0);
        strncpy(g_plc_hal_password, p_password, PROT_MAX_PASSWORD_BYTES);
        g_plc_hal_password[PROT_MAX_PASSWORD_BYTES] = '\0';
    }

    sync_prot_unit_config(&g_plc_hal_prot);
    sync_prot_unit_config(&g_plc_hal_rs485Prot);
    if (pwChanged) {
        // A new, changed or cleared password ends every session (the caller keeps its own,
        // see handle_unit_config_set). The HTTP instance has no session to end.
        PROT_Logout(&g_plc_hal_prot);
        PROT_Logout(&g_plc_hal_rs485Prot);
    }
    // Over RS485 the reply to this request may still be on the wire: re-init after it.
    g_plc_hal_rs485CfgPending = true;
    SNTP_Client_Configure(g_plc_hal_unitConfig.ntpEnabled != 0U,
                          g_plc_hal_unitConfig.ntpServer,
                          hal_rtc_set_unix_sec);
    MQTT_Pub_Configure(&g_plc_hal_mqttCfg, g_plc_hal_unitConfig.unitName);   /* unit name is in topics */

    PlcEepromUnitConfig_t rec;
    memset(&rec, 0, sizeof(rec));
    rec.magic  = PLC_HAL_EEPROM_CFG_MAGIC;
    rec.config = g_plc_hal_unitConfig;
    memcpy(rec.password, g_plc_hal_password, sizeof(rec.password));
    rec.crc32  = unit_config_crc32(&rec);
    bool saved = eeprom_update_record(PLC_HAL_EEPROM_CFG_ADDR, &rec, sizeof(rec));

    /* Re-applying restarts DHCP or rebinds, which drops every TCP connection (including the
     * MaraProt session that sent this save): only do it when a network field changed. */
    const ProtUnitConfig_t *p_new = &g_plc_hal_unitConfig;
    bool netChanged = (oldCfg.ipMode != p_new->ipMode) ||
                      (memcmp(oldCfg.staticIp, p_new->staticIp, sizeof(oldCfg.staticIp)) != 0) ||
                      (memcmp(oldCfg.subnetMask, p_new->subnetMask, sizeof(oldCfg.subnetMask)) != 0) ||
                      (memcmp(oldCfg.gateway, p_new->gateway, sizeof(oldCfg.gateway)) != 0) ||
                      (oldCfg.tcpPort != p_new->tcpPort) ||
                      (strncmp(oldCfg.unitName, p_new->unitName, sizeof(oldCfg.unitName)) != 0);
    if (netChanged && PLC_HAL_IsEthMode()) {
        g_plc_hal_netCfgPending     = true;
        g_plc_hal_netCfgApplyTickMs = HAL_GetTick() + 150U;
    }
    return saved;
}

static bool hal_unit_config_ext_saved(const ProtUnitConfigExt_t *p_ext,
                                      const char *p_password, bool changePw,
                                      const char *p_pin, bool changePin)
{
    if (p_ext == NULL) {
        return false;
    }
    const ProtUnitConfigExt_t oldExt = g_plc_hal_unitConfigExt;
    g_plc_hal_unitConfigExt               = *p_ext;
    g_plc_hal_unitConfigExt.layoutVersion = PROT_UNIT_CONFIG_EXT_VER;
    if (g_plc_hal_unitConfigExt.dstRule > PROT_DST_EU) {
        g_plc_hal_unitConfigExt.dstRule = PROT_DST_NONE;
    }
    if (!TZ_OffsetMinValid(g_plc_hal_unitConfigExt.utcOffsetMin)) {
        g_plc_hal_unitConfigExt.utcOffsetMin = 0;
    }

    bool pwChanged = false;
    if (changePw && p_password != NULL) {
        pwChanged = (strncmp(g_plc_hal_password, p_password, PROT_MAX_PASSWORD_BYTES) != 0);
        strncpy(g_plc_hal_password, p_password, PROT_MAX_PASSWORD_BYTES);
        g_plc_hal_password[PROT_MAX_PASSWORD_BYTES] = '\0';
    }
    if (changePin && p_pin != NULL) {
        strncpy(g_plc_hal_operatorPin, p_pin, PROT_MAX_PIN_BYTES);
        g_plc_hal_operatorPin[PROT_MAX_PIN_BYTES] = '\0';
    }

    sync_prot_unit_config(&g_plc_hal_prot);
    sync_prot_unit_config(&g_plc_hal_rs485Prot);
    if (pwChanged) {
        PROT_Logout(&g_plc_hal_prot);
        PROT_Logout(&g_plc_hal_rs485Prot);
    }

    bool saved = true;
    if (changePw) {
        PlcEepromUnitConfig_t cfgRec;
        memset(&cfgRec, 0, sizeof(cfgRec));
        cfgRec.magic  = PLC_HAL_EEPROM_CFG_MAGIC;
        cfgRec.config = g_plc_hal_unitConfig;
        memcpy(cfgRec.password, g_plc_hal_password, sizeof(cfgRec.password));
        cfgRec.crc32  = unit_config_crc32(&cfgRec);
        saved = eeprom_update_record(PLC_HAL_EEPROM_CFG_ADDR, &cfgRec, sizeof(cfgRec));
        memset(&cfgRec, 0, sizeof(cfgRec));
    }

    PlcEepromUnitConfigExt_t extRec;
    memset(&extRec, 0, sizeof(extRec));
    extRec.magic         = PLC_HAL_EEPROM_CFGX_MAGIC;
    extRec.layoutVersion = g_plc_hal_unitConfigExt.layoutVersion;
    extRec.dstRule       = g_plc_hal_unitConfigExt.dstRule;
    extRec.utcOffsetMin  = g_plc_hal_unitConfigExt.utcOffsetMin;
    memcpy(extRec.dnsServer, g_plc_hal_unitConfigExt.dnsServer, 4U);
    memcpy(extRec.operatorPin, g_plc_hal_operatorPin, sizeof(extRec.operatorPin));
    norm_text_field(extRec.operatorPin, sizeof(extRec.operatorPin), false);
    extRec.crc32         = unit_config_ext_crc32(&extRec);
    bool extSaved = eeprom_update_record(PLC_HAL_EEPROM_CFGX_ADDR, &extRec, sizeof(extRec));
    memset(&extRec, 0, sizeof(extRec));

    if (PLC_HAL_IsEthMode() &&
        memcmp(oldExt.dnsServer, g_plc_hal_unitConfigExt.dnsServer, 4U) != 0) {
        /* Only dnsServer changed: update lwIP DNS without restarting DHCP or dropping TCP. */
        LWIP_ApplyDnsConfig();
    }
    return saved && extSaved;
}

static bool hal_get_sys_info(uint8_t *p_ethUp, uint8_t *p_stationId, uint32_t *p_uptimeMs)
{
    if (p_ethUp != NULL)     { *p_ethUp     = PLC_HAL_IsEthMode() ? 1U : 0U; }
    if (p_stationId != NULL) { *p_stationId = g_plc_hal_unitConfig.stationId; }
    if (p_uptimeMs != NULL)  { *p_uptimeMs  = HAL_GetTick(); }
    return true;
}

static bool hal_set_station_id(uint8_t stationId)
{
    if (stationId < 1U || stationId > 247U) {
        return false;
    }
    if (stationId == g_plc_hal_unitConfig.stationId) {
        return true;   /* SET_INFO fires on every rising edge: nothing to save */
    }
    g_plc_hal_unitConfig.stationId      = stationId;
    g_plc_hal_prot.unitConfig.stationId = stationId;
    g_plc_hal_rs485Prot.unitConfig.stationId = stationId;
    /* Called from the VM task: the EEPROM write runs later in the protocol task. */
    g_plc_hal_stationIdSavePending = true;
    return true;
}

static void force_safe_outputs(void);

static bool hal_system_cmd(uint8_t cmd, int32_t arg)
{
    (void)arg;
    switch (cmd) {
        case 4U: // CLEAR_RETENTIVE
            memset(g_plc_hal_retRam, 0, sizeof(g_plc_hal_retRam));
            for (uint16_t i = 0U; i < PLC_HAL_RET_SLOTS; i++) {
                g_plc_hal_retDirty[i] = true;
            }
            return true;
        case 5U: // FLUSH_RETENTIVE
            for (uint16_t p = 0U; p < PLC_HAL_RET_PAGES; p++) {
                if (ret_page_dirty(p)) {
                    g_plc_hal_retLastFlushMs[p] = 0U;
                }
            }
            return true;
        case 6U: // REBOOT
            force_safe_outputs();
            retentive_flush_all();
            NVIC_SystemReset();
            return true;
        case 7U: // ENTER_DFU
            force_safe_outputs();
            retentive_flush_all();
            enter_rom_dfu();
            return true;
        default:
            return false;
    }
}

static bool http_tx_send(const uint8_t *p_data, uint16_t lenBytes)
{
    if (g_plc_hal_httpResp == NULL || p_data == NULL || lenBytes > PROT_MAX_FRAME_BYTES) {
        return false;
    }
    memcpy(g_plc_hal_httpResp, p_data, lenBytes);
    g_plc_hal_httpRespLen = lenBytes;
    return true;
}

uint16_t PLC_HAL_HttpMara(const uint8_t *p_req, uint16_t reqLen, uint8_t *p_resp)
{
    if (!g_plc_hal_ready || p_req == NULL || p_resp == NULL) {
        return 0U;
    }
    // The HTTP server has already authorised this opcode (per request), so the
    // instance-wide MaraProt login is disabled and never shared between browsers.
    sync_prot_unit_config(&g_plc_hal_httpProt);
    g_plc_hal_httpProt.authRequired = false;
    g_plc_hal_httpProt.authValid    = false;
    g_plc_hal_httpProt.rxState      = PROT_RX_SOF0;
    g_plc_hal_httpResp              = p_resp;
    g_plc_hal_httpRespLen           = 0U;
    PROT_FeedBuffer(&g_plc_hal_httpProt, p_req, reqLen);   /* p_resp may alias p_req */
    g_plc_hal_httpResp = NULL;
    return g_plc_hal_httpRespLen;
}

bool PLC_HAL_CheckPassword(const char *p_candidate)
{
    if (p_candidate == NULL) {
        return false;
    }
    size_t expLen  = strlen(g_plc_hal_password);
    size_t candLen = strlen(p_candidate);
    uint8_t diff   = (expLen == candLen) ? 0U : 1U;
    for (size_t i = 0U; i < candLen; i++) {
        diff |= (uint8_t)(p_candidate[i] ^ g_plc_hal_password[(i < expLen) ? i : 0U]);
    }
    return diff == 0U;
}

bool PLC_HAL_CheckOperatorPin(const char *p_candidate)
{
    return HTTP_AuthCheckPin(p_candidate, g_plc_hal_operatorPin, g_plc_hal_password);
}

bool PLC_HAL_VerifyAdminAuth(const uint8_t nonce[16], const char *p_method,
                             const char *p_path, const uint8_t bodySha256[32],
                             const uint8_t candMac[32])
{
    return HTTP_AuthVerifyMac(g_plc_hal_password, nonce, p_method, p_path, bodySha256, candMac);
}

uint32_t PLC_HAL_RngNext(void)
{
    return hal_rng_next();
}

void PLC_HAL_FlashGuard(bool active)
{
    if (!active) {
        g_plc_hal_flashBusy = false;
        return;
    }
    g_plc_hal_flashBusy = true;
    osDelay(10U);   /* let a VM scan in progress finish */
    /* A pause, not a STOP: positions and counts survive (stop_all_motion_axes keeps them), and a
     * move cut short resumes from where it stopped on the next scan after the flash write. */
    uint8_t busy[VM_MAX_STEPPER_AXES];
    for (uint8_t i = 0U; i < VM_MAX_STEPPER_AXES; i++) {
        busy[i] = g_plc_hal_steppers[i].busy;
    }
    if (g_plc_hal_unitConfig.safeOutputsOnStop != 0U) {
        force_safe_outputs();
    } else {
        stop_all_motion_axes();
    }
    for (uint8_t i = 0U; i < VM_MAX_STEPPER_AXES; i++) {
        g_plc_hal_steppers[i].busy = busy[i];   /* TIM5 stays off until hal_stepper_update runs */
    }
}

bool PLC_HAL_Init(void)
{
    memset(g_plc_hal_dioMode, 0, sizeof(g_plc_hal_dioMode));
    HW_DWT_EnsureInit();
    reset_shield_peripherals();
    PLC_HAL_LoadUnitConfig();

    VmHalVtable_t vtable = {
        .di_read         = hal_di_read,
        .do_write        = hal_do_write,
        .ai_read         = hal_ai_read,
        .ao_write        = hal_ao_write,
        .pwm_set         = hal_pwm_set,
        .time_micros     = hal_time_micros,
        .rtc_unix_sec    = hal_rtc_unix_sec,
        .rng_next        = hal_rng_next,
        .retentive_write  = hal_retentive_write,
        .retentive_read   = hal_retentive_read,
        .comm_exec        = hal_comm_exec,
        .int_capture_poll = hal_int_capture_poll,
        .stepper_update   = hal_stepper_update,
        .encoder_poll     = hal_encoder_poll,
        .get_sys_info     = hal_get_sys_info,
        .rtc_set_unix_sec = hal_rtc_set_unix_sec,
        .set_station_id   = hal_set_station_id,
        .system_cmd       = hal_system_cmd,
        .tz_utc_to_local  = hal_tz_utc_to_local
    };

    if (VM_Init(&g_plc_hal_vm, &vtable) != VM_OK) {
        return false;
    }

    MQTT_Pub_Init(hal_mqtt_read_value);
    set_default_mqtt_config();

    ensure_eeprom_ready();
    if (g_plc_hal_eepromReady) {
        load_saved_program_from_eeprom();
        load_modbus_map_from_eeprom();
        load_mqtt_from_eeprom();
        retentive_load_from_eeprom();
    }
    MQTT_Pub_Configure(&g_plc_hal_mqttCfg, g_plc_hal_unitConfig.unitName);

    bool ethMode = PLC_HAL_IsEthMode();
    g_plc_hal_ethMode = ethMode;
    if (ethMode) {
        g_plc_hal_tcpTxSem = osSemaphoreNew(1U, 0U, NULL);
        tcpip_callback(tcp_server_init_cb, NULL);
        SNTP_Client_Configure(g_plc_hal_unitConfig.ntpEnabled != 0U,
                              g_plc_hal_unitConfig.ntpServer,
                              hal_rtc_set_unix_sec);
    }

    ProtTransport_t transport = {
        .kind              = ethMode ? PROT_TRANSPORT_TCP_IP : PROT_TRANSPORT_USB_CDC,
        .maxMtuBytes       = 512U,
        .modelId           = PLC_HAL_MODEL_ID,
        .fwVersion         = PLC_HAL_FW_VERSION,
        .stationId         = g_plc_hal_unitConfig.stationId,
        .tx_send           = ethMode ? tcp_tx_send : cdc_tx_send,
        .get_uptime_ms     = HAL_GetTick,
        .storage_write     = eeprom_storage_write,
        .storage_read      = eeprom_storage_read,
        .rtc_get           = hal_rtc_unix_sec,
        .rtc_set           = hal_rtc_set_unix_sec,
        .onewire_scan      = hal_onewire_scan,
        .enter_dfu         = ethMode ? NULL : enter_rom_dfu,   /* ROM DFU is USB only */
        .rng_next          = hal_rng_next,
        .p_password        = g_plc_hal_password,
        .unit_config_saved = hal_unit_config_saved,
        .modbus_map_get    = hal_modbus_map_get,
        .modbus_map_set    = hal_modbus_map_set,
        .mqtt_config_get   = hal_mqtt_config_get,
        .mqtt_config_set   = hal_mqtt_config_set,
        .mqtt_map_get      = hal_mqtt_map_get,
        .mqtt_map_set_page = hal_mqtt_map_set_page,
        .unit_config_ext_saved = hal_unit_config_ext_saved
    };

    bool ok = PROT_Init(&g_plc_hal_prot, &g_plc_hal_vm, &transport);
    if (ok) {
        sync_prot_unit_config(&g_plc_hal_prot);
    }

    bool usbOk = true;
    if (ethMode) {
        ProtTransport_t httpTransport = transport;
        httpTransport.kind    = PROT_TRANSPORT_TCP_IP;
        httpTransport.tx_send = http_tx_send;
        if (PROT_Init(&g_plc_hal_httpProt, &g_plc_hal_vm, &httpTransport)) {
            HTTP_Server_Init();
        }

        /* Keep a separate MaraProt session for USB CDC in Ethernet mode so USB replies
         * always go to USB CDC without colliding with TCP framing or auth state. */
        ProtTransport_t usbTransport = transport;
        usbTransport.kind      = PROT_TRANSPORT_USB_CDC;
        usbTransport.tx_send   = cdc_tx_send;
        usbTransport.enter_dfu = enter_rom_dfu;
        usbOk = PROT_Init(&g_plc_hal_usbProt, &g_plc_hal_vm, &usbTransport);
        if (usbOk) {
            g_plc_hal_usbProt.unitConfig = g_plc_hal_unitConfig;
        }
        memcpy(g_plc_hal_usbSyncedPw, g_plc_hal_password, sizeof(g_plc_hal_usbSyncedPw));
    }

    ProtTransport_t rs485Transport = transport;
    rs485Transport.kind            = PROT_TRANSPORT_RS485;
    rs485Transport.tx_send         = rs485_tx_send;
    rs485Transport.enter_dfu       = NULL;
    bool rs485Ok = PROT_Init(&g_plc_hal_rs485Prot, &g_plc_hal_vm, &rs485Transport);
    if (rs485Ok) {
        sync_prot_unit_config(&g_plc_hal_rs485Prot);
        rs485_apply_uart_config();
        start_rs485_rx_dma();
    }

    g_plc_hal_ready = ok && usbOk && rs485Ok;
    return g_plc_hal_ready;
}

void PLC_HAL_CdcRxPush(const uint8_t *p_data, uint32_t lenBytes)
{
    if (p_data == NULL) {
        return;
    }
    for (uint32_t i = 0U; i < lenBytes; i++) {
        uint16_t nextHead = (uint16_t)((g_plc_hal_rxHead + 1U) % PLC_HAL_CDC_RX_BUF_SIZE);
        if (nextHead != g_plc_hal_rxTail) {
            g_plc_hal_cdcRxBuf[g_plc_hal_rxHead] = p_data[i];
            g_plc_hal_rxHead = nextHead;
        }
    }
}

// Protocol task: start a new TCP session, skipping what the old client left in the ring.
static void tcp_apply_session_reset(void)
{
    if (!g_plc_hal_tcpSessionReset) {
        return;
    }
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    bool pending = g_plc_hal_tcpSessionReset;
    if (pending) {
        g_plc_hal_tcpRxTail       = g_plc_hal_tcpResetHead;
        g_plc_hal_tcpSessionReset = false;
    }
    __set_PRIMASK(primask);
    if (pending) {
        PROT_ResetSession(&g_plc_hal_prot);
    }
}

/* DIO pins that are an active-low stepper EN: safe means high, not low (see force_safe_outputs). */
static uint32_t g_plc_hal_enHoldMask = 0U;

void PLC_HAL_PollProtocol(void)
{
    poll_comm_mode_switch();
    HTTP_Server_Poll();

    if (g_plc_hal_stationIdSavePending) {
        g_plc_hal_stationIdSavePending = false;
        hal_unit_config_saved(&g_plc_hal_unitConfig, NULL);   /* password unchanged */
    }

    if (g_plc_hal_netCfgPending && ((int32_t)(HAL_GetTick() - g_plc_hal_netCfgApplyTickMs) >= 0)) {
        g_plc_hal_netCfgPending = false;
        LWIP_ApplyUnitConfig();
        tcpip_callback(tcp_server_init_cb, NULL);
    }

    if (g_plc_hal_rs485CfgPending &&
        HAL_UART_GetState(&huart3) != HAL_UART_STATE_BUSY_TX &&
        HAL_UART_GetState(&huart3) != HAL_UART_STATE_BUSY_TX_RX) {
        g_plc_hal_rs485CfgPending = false;
        rs485_apply_uart_config();
    }

    if (g_plc_hal_ethMode) {
        tcp_apply_session_reset();
        PROT_Poll(&g_plc_hal_usbProt);
    }
    PROT_Poll(&g_plc_hal_prot);
    PROT_Poll(&g_plc_hal_rs485Prot);

    bool prevUpload = g_plc_hal_prot.uploadActive || g_plc_hal_rs485Prot.uploadActive ||
                      (g_plc_hal_ethMode && g_plc_hal_usbProt.uploadActive);

    ProtInstance_t *p_cdcProt = g_plc_hal_ethMode ? &g_plc_hal_usbProt : &g_plc_hal_prot;
    if (g_plc_hal_ethMode) {
        if (strncmp(g_plc_hal_usbSyncedPw, g_plc_hal_password, PROT_MAX_PASSWORD_BYTES) != 0) {
            sync_prot_unit_config(&g_plc_hal_usbProt);
            PROT_Logout(&g_plc_hal_usbProt);
            memcpy(g_plc_hal_usbSyncedPw, g_plc_hal_password, sizeof(g_plc_hal_usbSyncedPw));
        } else {
            g_plc_hal_usbProt.unitConfig          = g_plc_hal_unitConfig;
            g_plc_hal_usbProt.transport.stationId = g_plc_hal_unitConfig.stationId;
        }
    }
    while (g_plc_hal_rxTail != g_plc_hal_rxHead) {
        uint8_t byte = g_plc_hal_cdcRxBuf[g_plc_hal_rxTail];
        g_plc_hal_rxTail = (uint16_t)((g_plc_hal_rxTail + 1U) % PLC_HAL_CDC_RX_BUF_SIZE);
        PROT_FeedByte(p_cdcProt, byte);
    }
    if (g_plc_hal_ethMode) {
        /* If USB CDC itself saved a new password, keep it logged in without triggering logout above. */
        memcpy(g_plc_hal_usbSyncedPw, g_plc_hal_password, sizeof(g_plc_hal_usbSyncedPw));

        while (g_plc_hal_tcpRxTail != g_plc_hal_tcpRxHead) {
            // Checked after the head was read: a byte pushed after an accept is never fed
            // to the old session.
            if (g_plc_hal_tcpSessionReset) {
                tcp_apply_session_reset();
                continue;
            }
            uint8_t byte = g_plc_hal_tcpRxBuf[g_plc_hal_tcpRxTail];
            g_plc_hal_tcpRxTail = (uint16_t)((g_plc_hal_tcpRxTail + 1U) % PLC_HAL_CDC_RX_BUF_SIZE);
            PROT_FeedByte(&g_plc_hal_prot, byte);
        }
    }

    if (huart3.hdmarx != NULL) {
        /* In Modbus master mode commIo owns RS485 RX (modbus_rtu_master_step). */
        if (g_plc_hal_unitConfig.rs485Mode != (uint8_t)PROT_RS485_MODE_MODBUS_MASTER && rs485_rx_needs_restart()) {
            start_rs485_rx_dma();
        } else if (g_plc_hal_unitConfig.rs485Mode == (uint8_t)PROT_RS485_MODE_MARAPROT) {
            uint16_t rxHead = rs485_rx_head();
            while (g_plc_hal_rs485RxTail != rxHead) {
                uint8_t byte = g_plc_hal_rs485RxBuf[g_plc_hal_rs485RxTail];
                g_plc_hal_rs485RxTail = (uint16_t)((g_plc_hal_rs485RxTail + 1U) % PLC_HAL_RS485_RX_BUF_SIZE);
                PROT_FeedByte(&g_plc_hal_rs485Prot, byte);
            }
        } else if (g_plc_hal_unitConfig.rs485Mode == (uint8_t)PROT_RS485_MODE_MODBUS_SLAVE) {
            poll_modbus_rtu_slave();
        }
    }

    bool currUpload = g_plc_hal_prot.uploadActive || g_plc_hal_rs485Prot.uploadActive ||
                      (g_plc_hal_ethMode && g_plc_hal_usbProt.uploadActive);

    // If an upload just committed successfully, release the old program's pins
    if (prevUpload && !currUpload && g_plc_hal_vm.hasValidImage) {
        /* Drive the old outputs low (and stop motion) while their modes are still known:
         * a pin the new program does not use would otherwise keep its level for ever. */
        force_safe_outputs();
        memset(g_plc_hal_dioMode, 0, sizeof(g_plc_hal_dioMode));
        g_plc_hal_dsPinMask = 0U;
        g_plc_hal_enHoldMask = 0U;
        g_plc_hal_safeOutputsApplied = false;
        reset_shield_peripherals();
    }
    // ...and persist the EEPROM header (headerCrc32 + full-image CRC32 covering the 72B header)
    if (prevUpload && !currUpload && g_plc_hal_vm.hasValidImage && g_plc_hal_eepromReady) {
        PlcEepromHeader_t hdr;
        plc_img_hdr_build(&hdr, g_plc_hal_vm.imageBuf, g_plc_hal_vm.imageSizeBytes);
        eeprom_lock();
        if (BL24C256A_UPDATE_STRUCT(&g_plc_hal_eeprom, PLC_HAL_EEPROM_HDR_ADDR, &hdr) != BL24C256A_OK) {
            recover_i2c1();
            if (BL24C256A_UPDATE_STRUCT(&g_plc_hal_eeprom, PLC_HAL_EEPROM_HDR_ADDR, &hdr) != BL24C256A_OK) {
                g_plc_hal_eepromReady = false;
            }
        }
        eeprom_unlock();
    }
}

static void update_status_indicator_leds(void)
{
    VmRunState_t st     = VM_GetState(&g_plc_hal_vm);
    uint8_t      runOn  = (st == VM_STATE_RUNNING && g_plc_hal_vm.estopActive == 0U) ? 1U : 0U;
    uint8_t      fltOn  = (st == VM_STATE_FAULT || g_plc_hal_vm.lastFaultCode != VM_OK) ? 1U : 0U;
    uint8_t      estOn  = (g_plc_hal_vm.estopActive != 0U || st == VM_STATE_ESTOP) ? 1U : 0U;

    uint8_t runPin = g_plc_hal_unitConfig.runOutputPin;
    uint8_t fltPin = g_plc_hal_unitConfig.faultOutputPin;
    uint8_t estPin = g_plc_hal_unitConfig.estopOutputPin;

    if (runPin < PLC_DIO_MAX_INDEX && kDioMap[runPin].p_port != NULL) {
        hal_do_write(runPin, runOn);
    }
    if (fltPin < PLC_DIO_MAX_INDEX && kDioMap[fltPin].p_port != NULL) {
        hal_do_write(fltPin, fltOn);
    }
    if (estPin < PLC_DIO_MAX_INDEX && kDioMap[estPin].p_port != NULL) {
        hal_do_write(estPin, estOn);
    }
}

static void force_safe_outputs(void)
{
    /* EN pins of active-low step/dir drivers: stop_all_motion_axes drives them high (off);
     * remember them so the loop below does not write 0, which would enable the driver. */
    for (uint8_t i = 0U; i < VM_MAX_STEPPER_AXES; i++) {
        const PlcStepperAxis_t *ax = &g_plc_hal_steppers[i];
        if (ax->configured != 0U && ax->kind == 1U && (ax->subMode & 0x01U) != 0U &&
            ax->pins[2] < PLC_DIO_MAX_INDEX) {
            g_plc_hal_enHoldMask |= (1UL << ax->pins[2]);
        }
    }
    stop_all_pwm_outputs();
    stop_all_motion_axes();
    uint8_t fltPin = g_plc_hal_unitConfig.faultOutputPin;
    uint8_t estPin = g_plc_hal_unitConfig.estopOutputPin;
    for (uint16_t ch = 0U; ch < PLC_DIO_MAX_INDEX; ch++) {
        if (ch == fltPin || ch == estPin || (g_plc_hal_enHoldMask & (1UL << ch)) != 0U) {
            continue;
        }
        if (g_plc_hal_dioMode[ch] == DIO_MODE_OUTPUT ||
            g_plc_hal_dioMode[ch] == DIO_MODE_PWM ||
            g_plc_hal_dioMode[ch] == DIO_MODE_PWM_ALT ||
            g_plc_hal_dioMode[ch] == DIO_MODE_SOFTPWM) {
            hal_do_write(ch, 0U);
        }
    }
    hal_ao_write(0U, 0);
    hal_ao_write(1U, 0);
}

void PLC_HAL_EmergencyOutputsOff(void)
{
    /* Fault path (HardFault, Error_Handler, configASSERT, RTOS hooks): registers only, no
     * HAL or RTOS calls, so it works with a broken stack or scheduler. The IWDG resets later. */
    __disable_irq();
    TIM5->DIER = 0U;   /* stepper ISR */
    TIM5->CR1  = 0U;
    TIM1->CCR3 = 0U; TIM1->CCR4 = 0U;
    TIM3->CCR1 = 0U; TIM3->CCR2 = 0U; TIM3->CCR3 = 0U; TIM3->CCR4 = 0U;
    TIM4->CCR1 = 0U; TIM4->CCR2 = 0U; TIM4->CCR3 = 0U; TIM4->CCR4 = 0U;
    TIM8->CCR1 = 0U; TIM8->CCR2 = 0U; TIM8->CCR3 = 0U; TIM8->CCR4 = 0U;
    DAC->DHR12R1 = 0U;
    DAC->DHR12R2 = 0U;
    for (uint32_t ch = 0U; ch < PLC_DIO_MAX_INDEX; ch++) {
        GPIO_TypeDef *p_port = kDioMap[ch].p_port;
        if (p_port == NULL) {
            continue;
        }
        uint32_t pin   = kDioMap[ch].pin;
        uint32_t shift = 2U * (uint32_t)__builtin_ctz(pin);
        uint32_t mode  = (p_port->MODER >> shift) & 0x3U;
        if ((g_plc_hal_enHoldMask & (1UL << ch)) != 0U) {
            p_port->BSRR = pin;   /* active-low driver enable: high = off */
        } else if (mode == 0x1U || mode == 0x2U) {
            /* output or timer PWM (alternate function): make it a GPIO output, low */
            p_port->BSRR  = pin << 16U;
            p_port->MODER = (p_port->MODER & ~(0x3UL << shift)) | (0x1UL << shift);
        }
    }
    for (uint8_t i = 0U; i < VM_MAX_STEPPER_AXES; i++) {
        const PlcStepperAxis_t *ax = &g_plc_hal_steppers[i];
        if (ax->configured != 0U && ax->kind == 1U && (ax->subMode & 0x01U) != 0U &&
            ax->pins[2] < PLC_DIO_MAX_INDEX && kDioMap[ax->pins[2]].p_port != NULL) {
            kDioMap[ax->pins[2]].p_port->BSRR = kDioMap[ax->pins[2]].pin;
        }
    }
}

void PLC_HAL_StepVmTick(uint32_t tick5msCount)
{
    if (!g_plc_hal_ready || g_plc_hal_flashBusy) {
        return;
    }

    VmRunState_t st = VM_GetState(&g_plc_hal_vm);
    bool uploadActive = g_plc_hal_prot.uploadActive || g_plc_hal_rs485Prot.uploadActive ||
                        (g_plc_hal_ethMode && g_plc_hal_usbProt.uploadActive);
    if (uploadActive) {
        /* The VM is stopped for an upload that may be abandoned: hold every output off
         * whatever safeOutputsOnStop says, and keep the status LEDs current. */
        force_safe_outputs();
        g_plc_hal_safeOutputsApplied = true;
        update_status_indicator_leds();
        return;
    }
    if (st != VM_STATE_RUNNING && st != VM_STATE_ESTOP) {
        /* Track E-stop inputs while stopped too, so START sees a current estopActive. */
        VM_CheckEStop(&g_plc_hal_vm);
        if (!g_plc_hal_safeOutputsApplied) {
            if (g_plc_hal_unitConfig.safeOutputsOnStop != 0U) {
                force_safe_outputs();
                g_plc_hal_safeOutputsApplied = true;
            } else if (st == VM_STATE_FAULT) {
                /* A faulted program cannot steer motion or PWM: stop them even when the
                 * user keeps plain outputs on stop. */
                stop_all_pwm_outputs();
                stop_all_motion_axes();
                g_plc_hal_safeOutputsApplied = true;
            }
        }
        update_status_indicator_leds();
        return;
    }
    g_plc_hal_safeOutputsApplied = false;

    VM_CheckEStop(&g_plc_hal_vm);
    update_status_indicator_leds();
    st = VM_GetState(&g_plc_hal_vm);
    if (st == VM_STATE_ESTOP) {
        if ((g_plc_hal_vm.header.estopConfig & 0x02U) != 0U) {
            VM_StepThread(&g_plc_hal_vm, 0U, 5000U);
        } else {
            force_safe_outputs();
        }
        return;
    }

    // Thread 4: 5 ms
    VM_StepThread(&g_plc_hal_vm, 4U, 5000U);

    // Thread 3: 20 ms
    if ((tick5msCount % 4U) == 0U) {
        VM_StepThread(&g_plc_hal_vm, 3U, 20000U);
    }

    // Thread 2: 100 ms
    if ((tick5msCount % 20U) == 0U) {
        VM_StepThread(&g_plc_hal_vm, 2U, 100000U);
    }

    // Thread 1: 1000 ms
    if ((tick5msCount % 200U) == 0U) {
        VM_StepThread(&g_plc_hal_vm, 1U, 1000000U);
    }

    // Thread 5: Idle
    VM_StepThread(&g_plc_hal_vm, 5U, 5000U);
}

void PLC_HAL_StepCommIo(void)
{
    bool uploadActive = g_plc_hal_prot.uploadActive || g_plc_hal_rs485Prot.uploadActive ||
                        (g_plc_hal_ethMode && g_plc_hal_usbProt.uploadActive);
    if (!g_plc_hal_ready || uploadActive) {
        return;
    }

    modbus_rtu_master_step();

    uint32_t nowMs = HAL_GetTick();
    if (g_plc_hal_eepromMutex == NULL || osKernelGetState() != osKernelRunning ||
        osMutexAcquire(g_plc_hal_eepromMutex, 0U) == osOK) {
        TMP75_PollAll(&hi2c1, nowMs);
        BME280_PollAll(&hi2c1, nowMs);
        SHT40_PollAll(&hi2c1, nowMs);
        // A slave holding SDA or a wedged peripheral fails every sensor until the bus is cleared.
        if (I2C_Lite_BusFaults() >= PLC_HAL_I2C_RECOVER_FAULTS) {
            recover_i2c1();
            I2C_Lite_ClearBusFaults();
        }
        if (g_plc_hal_eepromMutex != NULL && osKernelGetState() == osKernelRunning) {
            osMutexRelease(g_plc_hal_eepromMutex);
        }
    }

    if (PLC_HAL_IsEthMode()) {
        SNTP_Client_Poll(nowMs);
        MQTT_Pub_Poll(nowMs);
    }

    retentive_flush_one_dirty();
}

void PLC_HAL_ConfigClockUsb168MHz(void)
{
    RCC_OscInitTypeDef rccOsc = {0};
    RCC_ClkInitTypeDef rccClk = {0};

    // Switch SYSCLK temporarily to HSE before reconfiguring main PLL
    rccClk.ClockType      = RCC_CLOCKTYPE_SYSCLK;
    rccClk.SYSCLKSource   = RCC_SYSCLKSOURCE_HSE;
    HAL_RCC_ClockConfig(&rccClk, FLASH_LATENCY_0);

    rccOsc.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    rccOsc.HSEState       = RCC_HSE_ON;
    rccOsc.PLL.PLLState   = RCC_PLL_ON;
    rccOsc.PLL.PLLSource  = RCC_PLLSOURCE_HSE;
    rccOsc.PLL.PLLM       = 25U;
    rccOsc.PLL.PLLN       = 336U;
    rccOsc.PLL.PLLP       = RCC_PLLP_DIV2;
    rccOsc.PLL.PLLQ       = 7U;
    if (HAL_RCC_OscConfig(&rccOsc) != HAL_OK) {
        Error_Handler();
    }

    rccClk.ClockType      = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                            RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    rccClk.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    rccClk.AHBCLKDivider  = RCC_SYSCLK_DIV1;
    rccClk.APB1CLKDivider = RCC_HCLK_DIV4;
    rccClk.APB2CLKDivider = RCC_HCLK_DIV2;
    if (HAL_RCC_ClockConfig(&rccClk, FLASH_LATENCY_5) != HAL_OK) {
        Error_Handler();
    }
}
