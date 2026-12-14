// Pure parsing helpers for the network services (no lwIP, host-testable).

#include "net_parse.h"
#include <string.h>

static char lower_ascii(char c)
{
    return (c >= 'A' && c <= 'Z') ? (char)(c + ('a' - 'A')) : c;
}

/* Case-insensitive compare of p_a[0..n) with the whole NUL-terminated p_b. */
static bool equals_nocase(const char *p_a, size_t n, const char *p_b)
{
    size_t i = 0U;
    for (; i < n; i++) {
        if (p_b[i] == '\0' || lower_ascii(p_a[i]) != lower_ascii(p_b[i])) {
            return false;
        }
    }
    return p_b[i] == '\0';
}

static bool starts_nocase(const char *p_s, const char *p_prefix)
{
    for (; *p_prefix != '\0'; p_s++, p_prefix++) {
        if (lower_ascii(*p_s) != lower_ascii(*p_prefix)) {
            return false;
        }
    }
    return true;
}

static uint32_t parse_dec_u32(const char *p_s)
{
    uint32_t v = 0U;
    bool any = false;
    while (*p_s == ' ' || *p_s == '\t') {
        p_s++;
    }
    while (*p_s >= '0' && *p_s <= '9') {
        uint32_t d = (uint32_t)(*p_s - '0');
        if (v > (UINT32_MAX - d) / 10U) {
            return UINT32_MAX;
        }
        v = v * 10U + d;
        any = true;
        p_s++;
    }
    return any ? v : UINT32_MAX;
}

/* ---------------------------------------------------------------- HTTP response */

enum {
    RSP_STATUS = 0,
    RSP_HEADERS,
    RSP_BODY,
    RSP_CHUNK_SIZE,
    RSP_CHUNK_EXT,
    RSP_CHUNK_DATA,
    RSP_CHUNK_CRLF,
    RSP_TRAILER,
    RSP_DONE,
    RSP_ERROR
};

void NETP_RspInit(NetpHttpRsp_t *p_r, char *p_buf, uint16_t cap)
{
    memset(p_r, 0, sizeof(*p_r));
    p_r->p_buf      = p_buf;
    p_r->cap        = cap;
    p_r->status     = -1;
    p_r->contentLen = UINT32_MAX;
    p_r->phase      = RSP_STATUS;
}

static void body_byte(NetpHttpRsp_t *p_r, char c)
{
    if ((uint32_t)p_r->bodyLen + 1U < p_r->cap) {
        p_r->p_buf[p_r->bodyLen++] = c;
    }
    p_r->bodySeen++;
}

static void header_line_done(NetpHttpRsp_t *p_r)
{
    char *p_line = p_r->p_buf;
    uint16_t n = p_r->lineLen;
    if (n > 0U && p_line[n - 1U] == '\r') {
        n--;
    }
    p_line[n] = '\0';
    p_r->lineLen = 0U;

    if (p_r->phase == RSP_STATUS) {
        const char *p_sp = strchr(p_line, ' ');
        if (strncmp(p_line, "HTTP/", 5U) != 0 || p_sp == NULL) {
            p_r->phase = RSP_ERROR;
            return;
        }
        uint32_t st = parse_dec_u32(p_sp + 1);
        if (st < 100U || st > 999U) {
            p_r->phase = RSP_ERROR;
            return;
        }
        p_r->status = (int32_t)st;
        p_r->phase  = RSP_HEADERS;
        return;
    }

    if (n == 0U) {
        if (p_r->status < 200) {
            /* 1xx interim answer: the real status line follows */
            p_r->status     = -1;
            p_r->chunked    = 0U;
            p_r->contentLen = UINT32_MAX;
            p_r->phase      = RSP_STATUS;
        } else if (p_r->chunked != 0U) {
            p_r->phase = RSP_CHUNK_SIZE;
        } else if (p_r->contentLen == 0U || p_r->status == 204 || p_r->status == 304) {
            p_r->phase = RSP_DONE;
        } else {
            p_r->phase = RSP_BODY;
        }
        return;
    }

    if (starts_nocase(p_line, "content-length:")) {
        p_r->contentLen = parse_dec_u32(p_line + 15);
    } else if (starts_nocase(p_line, "transfer-encoding:")) {
        for (const char *p = p_line + 18; *p != '\0'; p++) {
            if (starts_nocase(p, "chunked")) {
                p_r->chunked = 1U;
                break;
            }
        }
    }
}

static void chunk_size_line_done(NetpHttpRsp_t *p_r)
{
    if (p_r->chunkDigits == 0U) {
        p_r->phase = RSP_ERROR;
    } else if (p_r->chunkLeft == 0U) {
        p_r->phase   = RSP_TRAILER;
        p_r->lineLen = 0U;
    } else {
        p_r->phase = RSP_CHUNK_DATA;
    }
}

static void feed_byte(NetpHttpRsp_t *p_r, char c)
{
    switch (p_r->phase) {
        case RSP_STATUS:
        case RSP_HEADERS:
            if (c == '\n') {
                header_line_done(p_r);
            } else if ((uint32_t)p_r->lineLen + 1U < p_r->cap) {
                p_r->p_buf[p_r->lineLen++] = c;   /* longer lines are cut: only prefixes matter */
            }
            break;

        case RSP_BODY:
            body_byte(p_r, c);
            if (p_r->contentLen != UINT32_MAX && p_r->bodySeen >= p_r->contentLen) {
                p_r->phase = RSP_DONE;
            }
            break;

        case RSP_CHUNK_SIZE: {
            uint32_t d;
            if (c >= '0' && c <= '9')      { d = (uint32_t)(c - '0'); }
            else if (c >= 'a' && c <= 'f') { d = (uint32_t)(c - 'a' + 10); }
            else if (c >= 'A' && c <= 'F') { d = (uint32_t)(c - 'A' + 10); }
            else if (c == '\r')            { break; }
            else if (c == '\n')            { chunk_size_line_done(p_r); break; }
            else                           { p_r->phase = RSP_CHUNK_EXT; break; }
            if (p_r->chunkLeft > (UINT32_MAX >> 4U)) {
                p_r->phase = RSP_ERROR;
                break;
            }
            p_r->chunkLeft = (p_r->chunkLeft << 4U) | d;
            p_r->chunkDigits++;
            break;
        }

        case RSP_CHUNK_EXT:
            if (c == '\n') {
                chunk_size_line_done(p_r);
            }
            break;

        case RSP_CHUNK_DATA:
            body_byte(p_r, c);
            if (--p_r->chunkLeft == 0U) {
                p_r->phase = RSP_CHUNK_CRLF;
            }
            break;

        case RSP_CHUNK_CRLF:
            if (c == '\n') {
                p_r->phase       = RSP_CHUNK_SIZE;
                p_r->chunkDigits = 0U;
            } else if (c != '\r') {
                p_r->phase = RSP_ERROR;
            }
            break;

        case RSP_TRAILER:
            if (c == '\n') {
                if (p_r->lineLen == 0U) {
                    p_r->phase = RSP_DONE;
                }
                p_r->lineLen = 0U;
            } else if (c != '\r') {
                p_r->lineLen = 1U;   /* a trailer field: skip it */
            }
            break;

        default:
            break;
    }
}

void NETP_RspFeed(NetpHttpRsp_t *p_r, const uint8_t *p_data, uint32_t lenBytes)
{
    for (uint32_t i = 0U; i < lenBytes && p_r->phase != RSP_DONE && p_r->phase != RSP_ERROR; i++) {
        feed_byte(p_r, (char)p_data[i]);
    }
}

bool NETP_RspComplete(const NetpHttpRsp_t *p_r)
{
    return p_r->phase == RSP_DONE;
}

int32_t NETP_RspFinish(NetpHttpRsp_t *p_r, bool needBody)
{
    bool headersDone = (p_r->phase >= RSP_BODY && p_r->phase <= RSP_DONE);
    bool bodyDone = (p_r->phase == RSP_DONE) ||
                    (p_r->phase == RSP_BODY && p_r->contentLen == UINT32_MAX);   /* ends at close */
    p_r->p_buf[headersDone ? p_r->bodyLen : 0U] = '\0';
    if (!headersDone) {
        p_r->bodyLen = 0U;
    }
    if (p_r->status < 0 || p_r->phase == RSP_ERROR) {
        return -1;
    }
    if (needBody && !bodyDone) {
        return -1;
    }
    return p_r->status;
}

/* ---------------------------------------------------------------- MQTT */

void NETP_MqttTopicSegment(char *p_s)
{
    size_t n = 0U;
    for (; p_s[n] != '\0'; n++) {
        unsigned char c = (unsigned char)p_s[n];
        if (c < 0x20U || c == 0x7FU || c == '+' || c == '#' || c == '/') {
            p_s[n] = '_';
        }
    }
    /* Walk back over continuation bytes to the last lead byte and drop the sequence when the
     * name was cut inside it. */
    size_t i = n;
    size_t cont = 0U;
    while (i > 0U && cont < 4U && (((unsigned char)p_s[i - 1U]) & 0xC0U) == 0x80U) {
        i--;
        cont++;
    }
    if (i > 0U) {
        unsigned char lead = (unsigned char)p_s[i - 1U];
        size_t need = 0U;
        if ((lead & 0xE0U) == 0xC0U)      { need = 1U; }
        else if ((lead & 0xF0U) == 0xE0U) { need = 2U; }
        else if ((lead & 0xF8U) == 0xF0U) { need = 3U; }
        if (need > cont) {
            p_s[i - 1U] = '\0';
        }
    }
}

/* ---------------------------------------------------------------- SNTP */

#define NTP_UNIX_DELTA      2208988800U   /* 1900-01-01 to 1970-01-01 */
#define NTP_PIVOT_2026      3976214400U   /* 2026-01-01 in NTP era 0 */

int64_t NETP_NtpToUnix(uint32_t ntpSec)
{
    int64_t sec = (int64_t)ntpSec - (int64_t)NTP_UNIX_DELTA;
    if (ntpSec < NTP_PIVOT_2026) {
        sec += (int64_t)1 << 32;   /* era 1: 2036-02-07 onwards */
    }
    return sec;
}

bool NETP_SntpCheckReply(const uint8_t *p_pkt, const uint8_t *p_nonce, int64_t *p_unixSec)
{
    uint8_t li      = (uint8_t)(p_pkt[0] >> 6U);
    uint8_t mode    = (uint8_t)(p_pkt[0] & 0x07U);
    uint8_t stratum = p_pkt[1];
    if (mode != 4U || li == 3U || stratum == 0U || stratum >= 16U) {
        return false;
    }
    /* The server copies our transmit timestamp into the originate field. */
    if (memcmp(&p_pkt[24], p_nonce, 8U) != 0) {
        return false;
    }
    uint32_t ntpSec = ((uint32_t)p_pkt[40] << 24) | ((uint32_t)p_pkt[41] << 16) |
                      ((uint32_t)p_pkt[42] << 8)  |  (uint32_t)p_pkt[43];
    if (ntpSec == 0U) {
        return false;
    }
    if (p_unixSec != NULL) {
        *p_unixSec = NETP_NtpToUnix(ntpSec);
    }
    return true;
}

/* ---------------------------------------------------------------- HTTP server */

bool NETP_HostAllowed(const char *p_host, const char *p_ip, const char *p_name)
{
    if (p_host == NULL) {
        return false;
    }
    size_t end = strlen(p_host);
    while (end > 0U && (p_host[end - 1U] == ' ' || p_host[end - 1U] == '\t')) {
        end--;
    }
    size_t hostLen = 0U;
    while (hostLen < end && p_host[hostLen] != ':') {
        hostLen++;
    }
    if (hostLen < end) {
        size_t digits = end - hostLen - 1U;
        if (digits == 0U || digits > 5U) {
            return false;
        }
        for (size_t i = hostLen + 1U; i < end; i++) {
            if (p_host[i] < '0' || p_host[i] > '9') {
                return false;
            }
        }
    }
    if (hostLen > 0U && p_host[hostLen - 1U] == '.') {
        hostLen--;   /* fully qualified form "name.local." */
    }
    if (hostLen == 0U) {
        return false;
    }
    if (p_ip != NULL && p_ip[0] != '\0' && equals_nocase(p_host, hostLen, p_ip)) {
        return true;
    }
    if (p_name == NULL || p_name[0] == '\0') {
        return false;
    }
    if (equals_nocase(p_host, hostLen, p_name)) {
        return true;
    }
    size_t nameLen = strlen(p_name);
    return hostLen == nameLen + 6U && equals_nocase(p_host, nameLen, p_name) &&
           equals_nocase(&p_host[nameLen], 6U, ".local");
}
