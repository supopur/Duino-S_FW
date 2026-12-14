// Portable, transport-agnostic MaraProt v1 protocol parser and dispatcher.
// Works identically over USB CDC, TCP/IP, and RS-485 via ProtTransport_t.

#ifndef MARA_PROT_H
#define MARA_PROT_H

#ifdef __cplusplus
extern "C" {
#endif

#include "mara_vm.h"
#include <stdbool.h>
#include <stdint.h>

#define PROT_MAGIC_0               0x4DU
#define PROT_MAGIC_1               0x50U
#define PROT_VERSION_1             0x10U
#define PROT_FLAG_RESPONSE         0x01U
#define PROT_FLAG_ERROR            0x02U
#define PROT_FLAG_ENCRYPTED        0x04U
#define PROT_FLAG_MAC              0x08U
#define PROT_HEADER_BYTES          10U
#define PROT_CRC_BYTES             2U
#define PROT_OVERHEAD_BYTES        (PROT_HEADER_BYTES + PROT_CRC_BYTES)
#define PROT_MAX_PAYLOAD_BYTES     520U
#define PROT_MAX_FRAME_BYTES       (PROT_OVERHEAD_BYTES + PROT_MAX_PAYLOAD_BYTES)
#define PROT_V2_CTR_BYTES          4U
#define PROT_V2_TAG_BYTES          16U
#define PROT_V2_OVERHEAD_BYTES     (PROT_V2_CTR_BYTES + PROT_V2_TAG_BYTES)
#define PROT_V2_MAX_PLAINTEXT_BYTES (PROT_MAX_PAYLOAD_BYTES - PROT_V2_OVERHEAD_BYTES)
#define PROT_V2_FRAMING_LEGACY     0U
#define PROT_V2_FRAMING_V2         1U
#define PROT_CAP_MAC_FRAMING       0x00000001U
#define PROT_CAP_UNIT_CFG_EXT      0x00000002U
#define PROT_CAP_HTTP_ADMIN        0x00000004U
#define PROT_MAX_WATCH_SLOTS       256U
#define PROT_STATION_P2P           0x00U
#define PROT_STATION_BROADCAST     0xFFU
#define PROT_DFU_MAGIC             0xDF00B007U
#define PROT_AUTH_CHALLENGE_BYTES  16U
#define PROT_AUTH_KEY_BYTES        32U
#define PROT_MAX_PASSWORD_BYTES    32U
#define PROT_UNIT_CONFIG_BYTES     84U
#define PROT_MAX_MODBUS_MAP_ENTRIES 64U
#define PROT_UNIT_PASSWORD_BYTES   10U    /* UNIT_CONFIG_SET password field, bytes 38..47 */
#define PROT_UNIT_CONFIG_EXT_BYTES 64U
#define PROT_UNIT_CONFIG_EXT_VER   1U
#define PROT_MAX_PIN_BYTES         16U
#define PROT_DST_NONE              0U
#define PROT_DST_EU                1U
#define PROT_CFGX_GET_HAS_PW       0x01U
#define PROT_CFGX_GET_HAS_PIN      0x02U
#define PROT_CFGX_SET_PW           0x01U
#define PROT_CFGX_SET_PIN          0x02U
#define PROT_CFGX_SET_TZ           0x04U
#define PROT_CFGX_SET_DNS          0x08U
#define PROT_RX_GAP_TIMEOUT_MS     500U   /* a partial frame idle this long is dropped */
#define PROT_UPLOAD_IDLE_MS        10000U /* an upload with no chunk this long is aborted */
#define PROT_AUTH_MAX_FAILS        5U     /* failed AUTH_VERIFYs before the lockout */
#define PROT_AUTH_LOCKOUT_MS       1000U
#define PROT_ONEWIRE_PIN_BUSY      0xFFU  /* onewire_scan result: pin in use, refused */

#define PROT_MQTT_HOST_BYTES        48U
#define PROT_MQTT_CLIENT_ID_BYTES   24U
#define PROT_MQTT_USER_BYTES        32U
#define PROT_MQTT_PASS_BYTES        32U
#define PROT_MQTT_TOPIC_BYTES       48U
#define PROT_MQTT_NAME_BYTES        23U
#define PROT_MAX_MQTT_MAP_ENTRIES   32U
#define PROT_MQTT_MAP_ENTRY_BYTES   32U   /* wire size of one ProtMqttMapEntry_t */
#define PROT_MQTT_MAP_PAGE_ENTRIES  15U   /* entries per MQTT_MAP_GET/SET frame (fits 520 B) */
#define PROT_MQTT_CONFIG_GET_BYTES  172U
#define PROT_MQTT_CONFIG_SET_BYTES  204U
#define PROT_MQTT_FLAG_HAS_PASSWORD 0x01U /* GET: a broker password is stored */
#define PROT_MQTT_FLAG_KEEP_PASSWORD 0x02U /* SET: ignore password field, keep stored one */
#define PROT_MQTT_ROW_RETAIN        0x01U

typedef enum {
    PROT_MB_TABLE_COIL          = 0,
    PROT_MB_TABLE_DISCRETE      = 1,
    PROT_MB_TABLE_HOLDING_REG   = 2,
    PROT_MB_TABLE_INPUT_REG     = 3
} ProtModbusTable_t;

typedef enum {
    PROT_MB_TARGET_DI       = 0,
    PROT_MB_TARGET_DO       = 1,
    PROT_MB_TARGET_AI       = 2,
    PROT_MB_TARGET_AO       = 3,
    PROT_MB_TARGET_VM_BOOL  = 4,
    PROT_MB_TARGET_VM_INT   = 5,
    PROT_MB_TARGET_VM_FLOAT = 6
} ProtModbusTargetKind_t;

typedef struct {
    uint8_t  table;
    uint8_t  targetKind;
    uint16_t modbusAddr;
    uint16_t targetIdx;
    uint8_t  flags;
    uint8_t  reserved;
} ProtModbusMapEntry_t;

typedef enum {
    PROT_MQTT_TRIGGER_INTERVAL  = 0,   /* every mapped value each intervalMs */
    PROT_MQTT_TRIGGER_ON_CHANGE = 1,   /* only when a value moves past its deadband */
    PROT_MQTT_TRIGGER_BOTH      = 2
} ProtMqttTrigger_t;

typedef enum {
    PROT_MQTT_STATE_DISABLED   = 0,
    PROT_MQTT_STATE_NO_NETWORK = 1,
    PROT_MQTT_STATE_RESOLVING  = 2,
    PROT_MQTT_STATE_CONNECTING = 3,
    PROT_MQTT_STATE_CONNECTED  = 4,
    PROT_MQTT_STATE_BACKOFF    = 5    /* last attempt failed, waiting to retry */
} ProtMqttState_t;

typedef struct {
    uint8_t  enabled;
    uint8_t  trigger;                 /* ProtMqttTrigger_t */
    uint16_t brokerPort;
    uint32_t intervalMs;
    uint16_t keepAliveSec;
    uint16_t minGapMs;                /* per-row rate limit for on-change publishes */
    char     brokerHost[PROT_MQTT_HOST_BYTES];
    char     clientId[PROT_MQTT_CLIENT_ID_BYTES];   /* empty = <unitName>-<MAC tail> */
    char     username[PROT_MQTT_USER_BYTES];
    char     password[PROT_MQTT_PASS_BYTES];
    char     baseTopic[PROT_MQTT_TOPIC_BYTES];       /* topic = <base>/<unitName>/<name> */
} ProtMqttConfig_t;

typedef struct {
    uint8_t  state;                   /* ProtMqttState_t */
    int8_t   lastError;               /* 0 or lwIP err_t / MQTT CONNACK code */
    uint32_t publishCount;
} ProtMqttStatus_t;

typedef struct {
    uint8_t  targetKind;              /* ProtModbusTargetKind_t */
    uint8_t  flags;                   /* PROT_MQTT_ROW_RETAIN */
    uint16_t targetIdx;
    float    deadband;                /* on-change threshold, 0 = any change */
    uint8_t  decimals;                /* VM_FLOAT only, 0..6 */
    char     name[PROT_MQTT_NAME_BYTES];
} ProtMqttMapEntry_t;

typedef enum {
    PROT_RS485_MODE_MARAPROT      = 0,
    PROT_RS485_MODE_MODBUS_MASTER = 1,
    PROT_RS485_MODE_MODBUS_SLAVE  = 2
} ProtRs485Mode_t;

typedef struct {
    char     unitName[16];
    uint8_t  stationId;
    uint8_t  ipMode;
    uint8_t  staticIp[4];
    uint8_t  subnetMask[4];
    uint8_t  gateway[4];
    uint16_t tcpPort;
    uint8_t  runOutputPin;
    uint8_t  faultOutputPin;
    uint8_t  estopOutputPin;
    uint8_t  bootMode;
    uint8_t  safeOutputsOnStop;
    uint8_t  watchdogEnabled;
    uint8_t  rs485Mode;
    uint8_t  rs485BaudIndex;
    uint8_t  commMode;       /* 0 = USB CDC, 1 = Ethernet LwIP (persisted in EEPROM) */
    uint8_t  ntpEnabled;     /* 0 = OFF (default), 1 = ON */
    char     ntpServer[32];  /* Null-terminated hostname/IPv4, default "pool.ntp.org" */
} ProtUnitConfig_t;

typedef struct {
    uint8_t layoutVersion;   /* 1 */
    uint8_t dstRule;         /* PROT_DST_NONE (0) or PROT_DST_EU (1) */
    int16_t utcOffsetMin;    /* -720..+840 (standard time offset from UTC) */
    uint8_t dnsServer[4];    /* 0.0.0.0 = automatic */
} ProtUnitConfigExt_t;

typedef enum {
    PROT_STATUS_OK = 0,
    PROT_STATUS_ERR_CRC,
    PROT_STATUS_ERR_OPCODE,
    PROT_STATUS_ERR_PARAM,
    PROT_STATUS_ERR_BUSY,
    PROT_STATUS_ERR_STATE,
    PROT_STATUS_ERR_STORAGE,
    PROT_STATUS_ERR_AUTH
} ProtStatus_t;

typedef enum {
    PROT_OP_PING             = 0x01,
    PROT_OP_GET_INFO         = 0x02,
    PROT_OP_AUTH_CHALLENGE   = 0x03,
    PROT_OP_AUTH_VERIFY      = 0x04,
    PROT_OP_VM_STATUS        = 0x10,
    PROT_OP_VM_CONTROL       = 0x11,
    PROT_OP_VM_UPLOAD_BEGIN  = 0x20,
    PROT_OP_VM_UPLOAD_CHUNK  = 0x21,
    PROT_OP_VM_UPLOAD_COMMIT = 0x22,
    PROT_OP_WATCH_SUBSCRIBE  = 0x30,
    PROT_OP_WATCH_POLL       = 0x31,
    PROT_OP_SLOT_READ_BATCH  = 0x32,
    PROT_OP_SLOT_WRITE_BATCH = 0x33,
    PROT_OP_RTC_GET          = 0x40,
    PROT_OP_RTC_SET          = 0x41,
    PROT_OP_ONEWIRE_SCAN     = 0x50,
    PROT_OP_UNIT_CONFIG_GET  = 0x51,
    PROT_OP_UNIT_CONFIG_SET  = 0x52,
    PROT_OP_MODBUS_MAP_GET   = 0x53,
    PROT_OP_MODBUS_MAP_SET   = 0x54,
    PROT_OP_MQTT_CONFIG_GET  = 0x55,
    PROT_OP_MQTT_CONFIG_SET  = 0x56,
    PROT_OP_MQTT_MAP_GET     = 0x57,
    PROT_OP_MQTT_MAP_SET     = 0x58,
    PROT_OP_UNIT_CONFIG_EXT_GET = 0x59,
    PROT_OP_UNIT_CONFIG_EXT_SET = 0x5A,
    PROT_OP_FW_ENTER_ROM_DFU = 0xF3
} ProtOpcode_t;

typedef enum {
    PROT_TRANSPORT_USB_CDC = 0,
    PROT_TRANSPORT_TCP_IP  = 1,
    PROT_TRANSPORT_RS485   = 2
} ProtTransportKind_t;

typedef enum {
    PROT_RX_SOF0 = 0,
    PROT_RX_SOF1,
    PROT_RX_HEADER,
    PROT_RX_PAYLOAD,
    PROT_RX_CRC0,
    PROT_RX_CRC1
} ProtRxState_t;

typedef struct {
    ProtTransportKind_t kind;
    uint16_t            maxMtuBytes;
    uint16_t            modelId;
    uint32_t            fwVersion;
    uint8_t             stationId;
    bool                (*tx_send)(const uint8_t *p_data, uint16_t lenBytes);
    uint32_t            (*get_uptime_ms)(void);
    bool                (*storage_write)(uint32_t offset, const uint8_t *p_data, uint16_t lenBytes);
    bool                (*storage_read)(uint32_t offset, uint8_t *p_buf, uint16_t lenBytes);
    int64_t             (*rtc_get)(void);
    bool                (*rtc_set)(int64_t unixSec);
    // Returns the sensor count, or PROT_ONEWIRE_PIN_BUSY if the program uses the pin otherwise.
    uint8_t             (*onewire_scan)(uint8_t dioPin, uint8_t *p_outRoms8, uint8_t maxSensors);
    void                (*enter_dfu)(void);   /* NULL: DFU refused on this transport */
    uint32_t            (*rng_next)(void);
    const char         *p_password;
    bool                (*unit_config_saved)(const ProtUnitConfig_t *p_cfg, const char *p_password);   /* false: EEPROM write failed */
    uint8_t             (*modbus_map_get)(ProtModbusMapEntry_t *p_outEntries, uint8_t maxEntries);
    bool                (*modbus_map_set)(const ProtModbusMapEntry_t *p_entries, uint8_t count);
    bool                (*mqtt_config_get)(ProtMqttConfig_t *p_outCfg, ProtMqttStatus_t *p_outStatus);
    bool                (*mqtt_config_set)(const ProtMqttConfig_t *p_cfg, bool keepPassword);
    const ProtMqttMapEntry_t *(*mqtt_map_get)(uint8_t *p_outCount);
    // Pages arrive in order from offset 0; returns false on a bad page or storage error.
    // *p_committed is set once offset + count == total and the map was applied and saved.
    bool                (*mqtt_map_set_page)(uint8_t total, uint8_t offset,
                                             const ProtMqttMapEntry_t *p_entries, uint8_t count,
                                             bool *p_committed);
    bool                (*unit_config_ext_saved)(const ProtUnitConfigExt_t *p_ext,
                                                 const char *p_password, bool changePw,
                                                 const char *p_pin, bool changePin);
} ProtTransport_t;

typedef struct {
    VmInstance_t   *p_vm;
    ProtTransport_t transport;
    ProtRxState_t   rxState;
    uint16_t        rxPos;
    uint16_t        rxExpectedPayload;
    uint32_t        rxLastByteMs;
    uint8_t         rxBuf[PROT_MAX_FRAME_BYTES];
    uint8_t         txBuf[PROT_MAX_FRAME_BYTES];
    uint32_t        uploadTotalBytes;
    uint32_t        uploadExpectedCrc32;
    uint32_t        uploadNextOffset;
    bool            uploadActive;
    uint32_t        uploadLastMs;
    uint16_t        watchCount;
    uint16_t        watchEpoch;
    uint16_t        watchCursor;
    uint16_t        watchSlots[PROT_MAX_WATCH_SLOTS];
    uint8_t         watchLastRaw[PROT_MAX_WATCH_SLOTS][VM_MAX_SLOT_BYTES];
    uint8_t         watchOwed[PROT_MAX_WATCH_SLOTS / 8U];   /* resend even if unchanged */
    bool            authRequired;
    bool            authValid;
    bool            authChallengeValid;
    bool            replyEncrypted;
    bool            replySuppressed;
    bool            framingV2;
    bool            replyV2;
    bool            legacyEncSeen;
    uint8_t         authFailCount;
    uint16_t        legacyLastSeq;
    uint32_t        authLockUntilMs;
    uint32_t        v2LastCtr;
    uint32_t        replyV2Ctr;
    uint8_t         authChallenge[PROT_AUTH_CHALLENGE_BYTES];
    uint8_t         sessionKey[PROT_AUTH_KEY_BYTES];
    uint8_t         v2MacKey[PROT_AUTH_KEY_BYTES];
    uint8_t         v2EncKey[PROT_AUTH_KEY_BYTES];
    char            password[PROT_MAX_PASSWORD_BYTES + 1U];
    ProtUnitConfig_t unitConfig;
    ProtUnitConfigExt_t unitConfigExt;
    char            operatorPin[PROT_MAX_PIN_BYTES + 1U];
} ProtInstance_t;

// Initialize MaraProt server instance bound to a MaraVM and transport callbacks.
bool PROT_Init(ProtInstance_t *p_prot, VmInstance_t *p_vm, const ProtTransport_t *p_transport);

// Start a new session on a stream transport (new TCP client, client gone): drops a partial
// frame, logs out, clears the watch list and aborts an upload in progress.
void PROT_ResetSession(ProtInstance_t *p_prot);

// Log out (the password changed on another transport). The next protected request needs
// AUTH_CHALLENGE + AUTH_VERIFY again.
void PROT_Logout(ProtInstance_t *p_prot);

// Periodic housekeeping: aborts an upload that has had no chunk for PROT_UPLOAD_IDLE_MS.
void PROT_Poll(ProtInstance_t *p_prot);

// Feed a single received byte into the framing state machine.
// Automatically dispatches complete, CRC-verified frames.
void PROT_FeedByte(ProtInstance_t *p_prot, uint8_t byte);

// Feed a buffer of received bytes into the framing state machine.
void PROT_FeedBuffer(ProtInstance_t *p_prot, const uint8_t *p_data, uint16_t lenBytes);

// Compute CRC-16-CCITT (poly 0x1021, init 0xFFFF).
uint16_t PROT_CalcCrc16(const uint8_t *p_data, uint16_t lenBytes);

#ifdef __cplusplus
}
#endif

#endif // MARA_PROT_H
