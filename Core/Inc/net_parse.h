// Pure parsing helpers for the network services (no lwIP, host-testable).

#ifndef NET_PARSE_H
#define NET_PARSE_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* ---------------------------------------------------------------- HTTP response (REST client) */

/* Streaming HTTP/1.1 response parser. Header lines pass through p_buf one at a time, then the
 * body (de-chunked when needed) is kept from the start of p_buf, so long headers cannot push
 * the body out. A body longer than the buffer is cut, which is not an error. */
typedef struct {
    char     *p_buf;
    uint16_t  cap;
    uint16_t  lineLen;
    uint16_t  bodyLen;
    uint8_t   phase;
    uint8_t   chunked;
    uint8_t   chunkDigits;
    int32_t   status;
    uint32_t  contentLen;    /* UINT32_MAX: not given */
    uint32_t  bodySeen;
    uint32_t  chunkLeft;
} NetpHttpRsp_t;

void NETP_RspInit(NetpHttpRsp_t *p_r, char *p_buf, uint16_t cap);
void NETP_RspFeed(NetpHttpRsp_t *p_r, const uint8_t *p_data, uint32_t lenBytes);
/* True once the whole body has arrived (Content-Length reached or last chunk read). */
bool NETP_RspComplete(const NetpHttpRsp_t *p_r);
/* Call at connection close. Returns the HTTP status, or -1 when there was no status line or,
 * with needBody, when the headers or the body were cut short. p_buf then holds the body,
 * NUL-terminated. */
int32_t NETP_RspFinish(NetpHttpRsp_t *p_r, bool needBody);

/* ---------------------------------------------------------------- MQTT */

/* Makes a unit name safe as one MQTT topic level, in place: '+', '#', '/' and control
 * characters become '_', and a UTF-8 sequence cut at the end is dropped. */
void NETP_MqttTopicSegment(char *p_s);

/* ---------------------------------------------------------------- SNTP */

#define NETP_SNTP_PACKET_BYTES  48U

/* Unix seconds for an NTP seconds value, taking values before 2026 as NTP era 1 (after 2036). */
int64_t NETP_NtpToUnix(uint32_t ntpSec);
/* Checks a server reply against the request whose transmit timestamp was p_nonce. */
bool NETP_SntpCheckReply(const uint8_t *p_pkt, const uint8_t *p_nonce, int64_t *p_unixSec);

/* ---------------------------------------------------------------- HTTP server */

/* True when a Host header value names this device: its IPv4 address, its hostname,
 * hostname.local or its NetBIOS name (the hostname, any case), each with an optional port. */
bool NETP_HostAllowed(const char *p_host, const char *p_ip, const char *p_name);

#ifdef __cplusplus
}
#endif

#endif // NET_PARSE_H
