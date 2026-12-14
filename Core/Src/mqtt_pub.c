// MQTT 3.1.1 telemetry publisher on lwIP apps/mqtt (plain TCP, QoS 0).
//
// Threading: config/map setters run in the protocol task and copy under g_mqtt_lock.
// Everything that touches lwIP (connect, DNS, publish) runs in the tcpip thread via
// mqtt_tick_cb, posted from MQTT_Pub_Poll() every MQTT_PUB_TICK_MS.

#include "mqtt_pub.h"
#include "net_parse.h"
#include "num_fmt.h"
#include "cmsis_os.h"
#include "lwip.h"
#include "lwip/apps/mqtt.h"
#include "lwip/apps/mqtt_priv.h"
#include "lwip/dns.h"
#include "lwip/ip_addr.h"
#include "lwip/netif.h"
#include "lwip/sys.h"
#include "lwip/tcpip.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

extern struct netif gnetif;

#define MQTT_PUB_TICK_MS             20U
#define MQTT_PUB_ATTEMPT_TIMEOUT_MS  20000U
#define MQTT_PUB_BACKOFF_MIN_MS      2000U
#define MQTT_PUB_BACKOFF_MAX_MS      60000U
#define MQTT_PUB_MIN_INTERVAL_MS     100U
#define MQTT_PUB_UNIT_BYTES          16U
#define MQTT_PUB_PREFIX_BYTES        (PROT_MQTT_TOPIC_BYTES + 1U + MQTT_PUB_UNIT_BYTES)
#define MQTT_PUB_TOPIC_BYTES         (MQTT_PUB_PREFIX_BYTES + 1U + PROT_MQTT_NAME_BYTES)
#define MQTT_PUB_PAYLOAD_BYTES       NUM_FMT_FLOAT_MAX_CHARS

typedef struct {
    MqttPubValue_t last;       /* last published value */
    uint32_t       lastPubMs;
    uint8_t        valid;
    uint8_t        pending;
} MqttPubRow_t;

/* Shared with the protocol task, guarded by g_mqtt_lock. */
static osMutexId_t        g_mqtt_lock = NULL;
static ProtMqttConfig_t   g_mqtt_sharedCfg;
static char               g_mqtt_sharedUnit[MQTT_PUB_UNIT_BYTES];
static volatile bool      g_mqtt_cfgDirty = false;
static ProtMqttMapEntry_t g_mqtt_map[PROT_MAX_MQTT_MAP_ENTRIES];
static uint8_t            g_mqtt_mapCount = 0U;
static volatile bool      g_mqtt_mapDirty = false;
static MqttPubReadFn_t    g_mqtt_readFn   = NULL;

/* tcpip thread only. */
static ProtMqttConfig_t   g_mqtt_act;
static char               g_mqtt_prefix[MQTT_PUB_PREFIX_BYTES];
static char               g_mqtt_statusTopic[MQTT_PUB_PREFIX_BYTES + 8U];
static char               g_mqtt_clientId[PROT_MQTT_CLIENT_ID_BYTES + 8U];
static mqtt_client_t      g_mqtt_client;
static MqttPubRow_t       g_mqtt_rows[PROT_MAX_MQTT_MAP_ENTRIES];
static uint32_t           g_mqtt_attemptId      = 0U;
static uint32_t           g_mqtt_attemptStartMs = 0U;
static uint32_t           g_mqtt_nextAttemptMs  = 0U;
static uint32_t           g_mqtt_backoffMs      = MQTT_PUB_BACKOFF_MIN_MS;
static uint32_t           g_mqtt_lastCycleMs    = 0U;
static bool               g_mqtt_onlinePending  = false;
static uint8_t            g_mqtt_cursor         = 0U;

/* Status, read from any task. */
static volatile uint8_t   g_mqtt_state        = (uint8_t)PROT_MQTT_STATE_DISABLED;
static volatile int8_t    g_mqtt_lastError    = 0;
static volatile uint32_t  g_mqtt_publishCount = 0U;
static volatile bool      g_mqtt_tickPosted   = false;
static uint32_t           g_mqtt_lastPostMs   = 0U;

/* ---------------------------------------------------------------- topics */

static const char *kind_prefix(uint8_t kind)
{
    switch (kind) {
        case PROT_MB_TARGET_DI:       return "di";
        case PROT_MB_TARGET_DO:       return "do";
        case PROT_MB_TARGET_AI:       return "ai";
        case PROT_MB_TARGET_AO:       return "ao";
        case PROT_MB_TARGET_VM_BOOL:  return "b";
        case PROT_MB_TARGET_VM_INT:   return "i";
        case PROT_MB_TARGET_VM_FLOAT: return "f";
        default:                      return "x";
    }
}

static void build_row_topic(char *p_out, size_t cap, const ProtMqttMapEntry_t *e)
{
    if (e->name[0] != '\0') {
        (void)NUM_Snprintf(p_out, cap, "%s/%s", g_mqtt_prefix, e->name);
    } else {
        (void)NUM_Snprintf(p_out, cap, "%s/%s%u", g_mqtt_prefix, kind_prefix(e->targetKind),
                           (unsigned)e->targetIdx);
    }
}

// tcpip thread. Builds "<base>/<unit>", the status topic and the client id from g_mqtt_act.
static void build_topics(const char *p_unit)
{
    char base[PROT_MQTT_TOPIC_BYTES];
    memcpy(base, g_mqtt_act.baseTopic, sizeof(base));
    base[sizeof(base) - 1U] = '\0';
    size_t n = strlen(base);
    while (n > 0U && base[n - 1U] == '/') {
        base[--n] = '\0';
    }
    if (n > 0U) {
        (void)NUM_Snprintf(g_mqtt_prefix, sizeof(g_mqtt_prefix), "%s/%s", base, p_unit);
    } else {
        (void)NUM_Snprintf(g_mqtt_prefix, sizeof(g_mqtt_prefix), "%s", p_unit);
    }
    (void)NUM_Snprintf(g_mqtt_statusTopic, sizeof(g_mqtt_statusTopic), "%s/status", g_mqtt_prefix);

    if (g_mqtt_act.clientId[0] != '\0') {
        (void)NUM_Snprintf(g_mqtt_clientId, sizeof(g_mqtt_clientId), "%s", g_mqtt_act.clientId);
    } else {
        /* Unit names default to "duinos": append the MAC tail so two PLCs don't evict each other. */
        (void)NUM_Snprintf(g_mqtt_clientId, sizeof(g_mqtt_clientId), "%s-%02x%02x%02x", p_unit,
                           gnetif.hwaddr[3], gnetif.hwaddr[4], gnetif.hwaddr[5]);
    }
}

/* ---------------------------------------------------------------- connection */

static void reset_rows(uint32_t nowMs)
{
    memset(g_mqtt_rows, 0, sizeof(g_mqtt_rows));
    g_mqtt_cursor      = 0U;
    g_mqtt_lastCycleMs = nowMs;
}

static void mark_all_pending(void)
{
    for (uint8_t i = 0U; i < PROT_MAX_MQTT_MAP_ENTRIES; i++) {
        g_mqtt_rows[i].pending = 1U;
    }
}

static void drop_connection(bool sayOffline)
{
    if (sayOffline && mqtt_client_is_connected(&g_mqtt_client)) {
        (void)mqtt_publish(&g_mqtt_client, g_mqtt_statusTopic, "offline", 7U, 0U, 1U, NULL, NULL);
    }
    mqtt_disconnect(&g_mqtt_client);   /* no-op when already disconnected; never calls back */
    g_mqtt_attemptId++;                /* ignore late DNS/connection callbacks */
    g_mqtt_onlinePending = false;
}

static void schedule_retry(uint32_t nowMs, int8_t err)
{
    g_mqtt_state        = (uint8_t)PROT_MQTT_STATE_BACKOFF;
    g_mqtt_lastError    = err;
    g_mqtt_nextAttemptMs = nowMs + g_mqtt_backoffMs;
    g_mqtt_backoffMs    = (g_mqtt_backoffMs >= (MQTT_PUB_BACKOFF_MAX_MS / 2U))
                            ? MQTT_PUB_BACKOFF_MAX_MS : (g_mqtt_backoffMs * 2U);
}

static void mqtt_conn_cb(mqtt_client_t *p_client, void *p_arg, mqtt_connection_status_t status)
{
    (void)p_client;
    if ((uint32_t)(uintptr_t)p_arg != g_mqtt_attemptId) {
        return;
    }
    uint32_t nowMs = sys_now();
    if (status == MQTT_CONNECT_ACCEPTED) {
        g_mqtt_state         = (uint8_t)PROT_MQTT_STATE_CONNECTED;
        g_mqtt_lastError     = 0;
        g_mqtt_backoffMs     = MQTT_PUB_BACKOFF_MIN_MS;
        g_mqtt_onlinePending = true;
        g_mqtt_lastCycleMs   = nowMs;
        mark_all_pending();
        return;
    }
    int8_t code;
    if ((uint32_t)status <= (uint32_t)MQTT_CONNECT_REFUSED_NOT_AUTHORIZED_) {
        code = (int8_t)status;              /* CONNACK refusal 1..5 */
    } else if (status == MQTT_CONNECT_TIMEOUT) {
        code = (int8_t)ERR_TIMEOUT;
    } else {
        code = (int8_t)ERR_CLSD;
    }
    schedule_retry(nowMs, code);
}

static void do_connect(const ip_addr_t *p_ip)
{
    struct mqtt_connect_client_info_t ci;
    memset(&ci, 0, sizeof(ci));
    bool hasUser    = (g_mqtt_act.username[0] != '\0');
    ci.client_id    = g_mqtt_clientId;
    ci.client_user  = hasUser ? g_mqtt_act.username : NULL;
    ci.client_pass  = (hasUser && g_mqtt_act.password[0] != '\0') ? g_mqtt_act.password : NULL;
    ci.keep_alive   = g_mqtt_act.keepAliveSec;
    ci.will_topic   = g_mqtt_statusTopic;
    ci.will_msg     = "offline";
    ci.will_qos     = 1U;
    ci.will_retain  = 1U;

    uint16_t port = (g_mqtt_act.brokerPort != 0U) ? g_mqtt_act.brokerPort : (uint16_t)MQTT_PORT;
    err_t err = mqtt_client_connect(&g_mqtt_client, p_ip, port, mqtt_conn_cb,
                                    (void *)(uintptr_t)g_mqtt_attemptId, &ci);
    if (err == ERR_OK) {
        g_mqtt_state = (uint8_t)PROT_MQTT_STATE_CONNECTING;
    } else {
        schedule_retry(sys_now(), (int8_t)err);
    }
}

static void mqtt_dns_cb(const char *p_name, const ip_addr_t *p_ip, void *p_arg)
{
    (void)p_name;
    if ((uint32_t)(uintptr_t)p_arg != g_mqtt_attemptId ||
        g_mqtt_state != (uint8_t)PROT_MQTT_STATE_RESOLVING) {
        return;
    }
    if (p_ip == NULL) {
        schedule_retry(sys_now(), (int8_t)ERR_VAL);
        return;
    }
    do_connect(p_ip);
}

static void start_attempt(uint32_t nowMs)
{
    g_mqtt_attemptId++;
    g_mqtt_attemptStartMs = nowMs;
    g_mqtt_state          = (uint8_t)PROT_MQTT_STATE_RESOLVING;

    ip_addr_t ip;
    err_t err = dns_gethostbyname(g_mqtt_act.brokerHost, &ip, mqtt_dns_cb,
                                  (void *)(uintptr_t)g_mqtt_attemptId);
    if (err == ERR_OK) {
        do_connect(&ip);
    } else if (err != ERR_INPROGRESS) {
        schedule_retry(nowMs, (int8_t)err);
    }
}

static void step_connection(uint32_t nowMs)
{
    if (g_mqtt_act.enabled == 0U || g_mqtt_act.brokerHost[0] == '\0') {
        if (g_mqtt_state != (uint8_t)PROT_MQTT_STATE_DISABLED) {
            drop_connection(true);
            g_mqtt_state = (uint8_t)PROT_MQTT_STATE_DISABLED;
        }
        return;
    }

    bool netUp = netif_is_up(&gnetif) && netif_is_link_up(&gnetif) &&
                 !ip4_addr_isany_val(*netif_ip4_addr(&gnetif));
    if (!netUp) {
        if (g_mqtt_state != (uint8_t)PROT_MQTT_STATE_NO_NETWORK) {
            drop_connection(false);
            g_mqtt_state = (uint8_t)PROT_MQTT_STATE_NO_NETWORK;
        }
        return;
    }

    switch ((ProtMqttState_t)g_mqtt_state) {
        case PROT_MQTT_STATE_DISABLED:
        case PROT_MQTT_STATE_NO_NETWORK:
            start_attempt(nowMs);
            break;
        case PROT_MQTT_STATE_BACKOFF:
            if ((int32_t)(nowMs - g_mqtt_nextAttemptMs) >= 0) {
                start_attempt(nowMs);
            }
            break;
        case PROT_MQTT_STATE_RESOLVING:
        case PROT_MQTT_STATE_CONNECTING:
            if ((uint32_t)(nowMs - g_mqtt_attemptStartMs) > MQTT_PUB_ATTEMPT_TIMEOUT_MS) {
                drop_connection(false);
                schedule_retry(nowMs, (int8_t)ERR_TIMEOUT);
            }
            break;
        case PROT_MQTT_STATE_CONNECTED:
            if (!mqtt_client_is_connected(&g_mqtt_client)) {
                drop_connection(false);
                schedule_retry(nowMs, (int8_t)ERR_CLSD);
            }
            break;
        default:
            g_mqtt_state = (uint8_t)PROT_MQTT_STATE_NO_NETWORK;
            break;
    }
}

/* ---------------------------------------------------------------- publishing */

static bool value_changed(const MqttPubRow_t *r, const ProtMqttMapEntry_t *e, const MqttPubValue_t *v)
{
    if (r->valid == 0U || v->isFloat != r->last.isFloat) {
        return true;
    }
    if (v->isFloat) {
        bool nowNan  = isnan(v->f);
        bool lastNan = isnan(r->last.f);
        if (nowNan || lastNan) {
            return nowNan != lastNan;
        }
        if (e->deadband > 0.0f) {
            return fabsf(v->f - r->last.f) >= e->deadband;
        }
        return v->f != r->last.f;
    }
    if (e->deadband > 0.0f) {
        float diff = (float)((int64_t)v->i - (int64_t)r->last.i);
        return fabsf(diff) >= e->deadband;
    }
    return v->i != r->last.i;
}

static void publish_step(uint32_t nowMs)
{
    if (g_mqtt_onlinePending) {
        if (mqtt_publish(&g_mqtt_client, g_mqtt_statusTopic, "online", 6U, 0U, 1U, NULL, NULL) != ERR_OK) {
            return;
        }
        g_mqtt_onlinePending = false;
    }

    uint8_t count = g_mqtt_mapCount;
    if (count == 0U || g_mqtt_readFn == NULL) {
        return;
    }
    uint8_t trigger = g_mqtt_act.trigger;
    if (trigger != (uint8_t)PROT_MQTT_TRIGGER_ON_CHANGE) {
        uint32_t interval = (g_mqtt_act.intervalMs < MQTT_PUB_MIN_INTERVAL_MS)
                              ? MQTT_PUB_MIN_INTERVAL_MS : g_mqtt_act.intervalMs;
        if ((uint32_t)(nowMs - g_mqtt_lastCycleMs) >= interval) {
            g_mqtt_lastCycleMs = nowMs;
            mark_all_pending();
        }
    }
    if (g_mqtt_cursor >= count) {
        g_mqtt_cursor = 0U;
    }

    for (uint8_t k = 0U; k < count; k++) {
        uint8_t i = (uint8_t)((g_mqtt_cursor + k) % count);
        const ProtMqttMapEntry_t *e = &g_mqtt_map[i];
        MqttPubRow_t *r = &g_mqtt_rows[i];

        MqttPubValue_t v;
        if (!g_mqtt_readFn(e->targetKind, e->targetIdx, &v)) {
            r->pending = 0U;
            continue;
        }
        if (r->pending == 0U && trigger != (uint8_t)PROT_MQTT_TRIGGER_INTERVAL &&
            value_changed(r, e, &v) &&
            (r->valid == 0U || (uint32_t)(nowMs - r->lastPubMs) >= g_mqtt_act.minGapMs)) {
            r->pending = 1U;
        }
        if (r->pending == 0U) {
            continue;
        }

        char topic[MQTT_PUB_TOPIC_BYTES];
        char payload[MQTT_PUB_PAYLOAD_BYTES];
        build_row_topic(topic, sizeof(topic), e);
        size_t len = v.isFloat ? NUM_FormatFloat(payload, v.f, e->decimals) : NUM_FormatI32(payload, v.i);

        err_t err = mqtt_publish(&g_mqtt_client, topic, payload, (u16_t)len, 0U,
                                 ((e->flags & PROT_MQTT_ROW_RETAIN) != 0U) ? 1U : 0U, NULL, NULL);
        if (err == ERR_MEM) {
            g_mqtt_cursor = i;     /* output queue full: resume here on the next tick */
            return;
        }
        r->pending = 0U;
        if (err == ERR_OK) {
            r->last      = v;
            r->valid     = 1U;
            r->lastPubMs = nowMs;
            g_mqtt_publishCount++;
        }
    }
    g_mqtt_cursor = 0U;
}

static void mqtt_tick_cb(void *p_arg)
{
    (void)p_arg;
    g_mqtt_tickPosted = false;
    if (g_mqtt_lock == NULL || osMutexAcquire(g_mqtt_lock, 0U) != osOK) {
        return;
    }
    uint32_t nowMs = sys_now();

    if (g_mqtt_cfgDirty) {
        g_mqtt_cfgDirty = false;
        drop_connection(true);
        g_mqtt_act = g_mqtt_sharedCfg;
        build_topics(g_mqtt_sharedUnit);
        g_mqtt_backoffMs = MQTT_PUB_BACKOFF_MIN_MS;
        g_mqtt_lastError = 0;
        g_mqtt_state     = (uint8_t)PROT_MQTT_STATE_DISABLED;
        reset_rows(nowMs);
    }
    if (g_mqtt_mapDirty) {
        g_mqtt_mapDirty = false;
        reset_rows(nowMs);
        if (g_mqtt_state == (uint8_t)PROT_MQTT_STATE_CONNECTED) {
            mark_all_pending();
        }
    }

    step_connection(nowMs);
    if (g_mqtt_state == (uint8_t)PROT_MQTT_STATE_CONNECTED) {
        publish_step(nowMs);
    }
    osMutexRelease(g_mqtt_lock);
}

/* ---------------------------------------------------------------- public API */

void MQTT_Pub_Init(MqttPubReadFn_t readFn)
{
    g_mqtt_readFn = readFn;
    if (g_mqtt_lock == NULL) {
        g_mqtt_lock = osMutexNew(NULL);
    }
}

void MQTT_Pub_Configure(const ProtMqttConfig_t *p_cfg, const char *p_unitName)
{
    if (g_mqtt_lock == NULL || p_cfg == NULL) {
        return;
    }
    char unit[MQTT_PUB_UNIT_BYTES];
    memset(unit, 0, sizeof(unit));
    if (p_unitName != NULL) {
        strncpy(unit, p_unitName, sizeof(unit) - 1U);
    }
    /* The unit name is a topic level: a wildcard in it makes the broker refuse CONNECT. */
    NETP_MqttTopicSegment(unit);
    if (unit[0] == '\0') {
        strncpy(unit, "plc", sizeof(unit) - 1U);
    }

    (void)osMutexAcquire(g_mqtt_lock, osWaitForever);
    if (memcmp(&g_mqtt_sharedCfg, p_cfg, sizeof(g_mqtt_sharedCfg)) != 0 ||
        memcmp(g_mqtt_sharedUnit, unit, sizeof(unit)) != 0) {
        g_mqtt_sharedCfg = *p_cfg;
        memcpy(g_mqtt_sharedUnit, unit, sizeof(unit));
        g_mqtt_cfgDirty = true;
    }
    osMutexRelease(g_mqtt_lock);
}

void MQTT_Pub_SetMap(const ProtMqttMapEntry_t *p_entries, uint8_t count)
{
    if (g_mqtt_lock == NULL) {
        return;
    }
    if (count > PROT_MAX_MQTT_MAP_ENTRIES) {
        count = PROT_MAX_MQTT_MAP_ENTRIES;
    }
    (void)osMutexAcquire(g_mqtt_lock, osWaitForever);
    if (count > 0U && p_entries != NULL) {
        memcpy(g_mqtt_map, p_entries, (size_t)count * sizeof(ProtMqttMapEntry_t));
    } else {
        count = 0U;
    }
    g_mqtt_mapCount = count;
    g_mqtt_mapDirty = true;
    osMutexRelease(g_mqtt_lock);
}

const ProtMqttMapEntry_t *MQTT_Pub_GetMap(uint8_t *p_outCount)
{
    if (p_outCount != NULL) {
        *p_outCount = g_mqtt_mapCount;
    }
    return g_mqtt_map;
}

void MQTT_Pub_GetStatus(ProtMqttStatus_t *p_out)
{
    if (p_out == NULL) {
        return;
    }
    p_out->state        = g_mqtt_state;
    p_out->lastError    = g_mqtt_lastError;
    p_out->publishCount = g_mqtt_publishCount;
}

void MQTT_Pub_Poll(uint32_t nowMs)
{
    if (g_mqtt_lock == NULL || g_mqtt_tickPosted) {
        return;
    }
    if ((uint32_t)(nowMs - g_mqtt_lastPostMs) < MQTT_PUB_TICK_MS) {
        return;
    }
    /* Nothing to do while disabled and idle: keep the tcpip mailbox quiet. */
    if (!g_mqtt_cfgDirty && g_mqtt_sharedCfg.enabled == 0U &&
        g_mqtt_state == (uint8_t)PROT_MQTT_STATE_DISABLED) {
        return;
    }
    g_mqtt_lastPostMs = nowMs;
    g_mqtt_tickPosted = true;
    if (tcpip_try_callback(mqtt_tick_cb, NULL) != ERR_OK) {
        g_mqtt_tickPosted = false;
    }
}
