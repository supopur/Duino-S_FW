// MQTT 3.1.1 telemetry publisher (lwIP apps/mqtt, plain TCP, QoS 0).
// Publishes the values listed in the MQTT publish map to <base>/<unitName>/<name>
// and keeps a retained <base>/<unitName>/status topic ("online", Last Will "offline").

#ifndef MQTT_PUB_H
#define MQTT_PUB_H

#ifdef __cplusplus
extern "C" {
#endif

#include "mara_prot.h"
#include <stdbool.h>
#include <stdint.h>

typedef struct {
    bool    isFloat;
    int32_t i;      /* used when !isFloat (bools are 0/1) */
    float   f;      /* used when isFloat */
} MqttPubValue_t;

// Reads one mapped value. Called from the lwIP tcpip thread: must not block or reconfigure pins.
typedef bool (*MqttPubReadFn_t)(uint8_t targetKind, uint16_t targetIdx, MqttPubValue_t *p_out);

// Call once after the RTOS kernel runs (any comm mode). Config and map can be set before Poll runs.
void MQTT_Pub_Init(MqttPubReadFn_t readFn);

// Apply broker settings and the unit name used in topics. Reconnects only if something changed.
void MQTT_Pub_Configure(const ProtMqttConfig_t *p_cfg, const char *p_unitName);

// Replace the publish map (copied). Values are re-published from scratch.
void MQTT_Pub_SetMap(const ProtMqttMapEntry_t *p_entries, uint8_t count);

// Currently applied publish map (owned by this module; valid until the next MQTT_Pub_SetMap).
const ProtMqttMapEntry_t *MQTT_Pub_GetMap(uint8_t *p_outCount);

void MQTT_Pub_GetStatus(ProtMqttStatus_t *p_out);

// Call often from a task in Ethernet mode; schedules the publisher tick on the tcpip thread.
void MQTT_Pub_Poll(uint32_t nowMs);

#ifdef __cplusplus
}
#endif

#endif // MQTT_PUB_H
