// Lightweight opt-in LwIP UDP SNTP client for STM32F407 RTC synchronization.

#ifndef SNTP_CLIENT_H
#define SNTP_CLIENT_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>

typedef bool (*SntpSetRtcFn_t)(int64_t unixSec);

// Configure opt-in SNTP client (disabled by default). Safe to call when UnitConfig updates.
void SNTP_Client_Configure(bool enabled, const char *p_serverHost, SntpSetRtcFn_t setRtcFn);

// Trigger an immediate sync attempt on next poll (e.g., when Ethernet link comes up).
void SNTP_Client_RequestSyncNow(void);

// Poll from comm/default task in Ethernet mode; performs periodic sync every 1 hour when enabled.
void SNTP_Client_Poll(uint32_t nowMs);

#ifdef __cplusplus
}
#endif

#endif // SNTP_CLIENT_H
