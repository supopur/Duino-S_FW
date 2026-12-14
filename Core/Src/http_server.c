// Lightweight raw-LwIP HTTP/1.1 server.
//
//   GET  /          Web HMI from flash sector 7 (or a built-in placeholder page)
//   GET  /api/nonce Issue a single-use 16-byte nonce for X-Admin-Auth (valid 30 s)
//   POST /api/mara  One binary MaraProt frame in, one frame out
//   POST /api/hmi   Replace the Web HMI stored in sector 7 (requires X-Admin-Auth and X-Body-Sha256)
//
// Sockets are parsed and written in tcpip_thread. Anything touching the VM or flash is queued
// as a per-connection job and executed by HTTP_Server_Poll() in the protocol task, the same
// context that already serves MaraProt over USB/TCP.
//
// Access control: read-only MaraProt opcodes are open. SLOT_WRITE_BATCH needs the operator
// PIN (or admin password when no PIN is set) in X-Hmi-Pin (or X-Admin-Auth). The header is
// mandatory even with an empty password so that a foreign web page cannot post to the PLC
// without a CORS preflight (which is never granted). Admin operations (VM_CONTROL, RTC_SET,
// UNIT_CONFIG_SET, MODBUS_MAP_SET, POST /api/hmi) require X-Admin-Auth with a fresh nonce
// from GET /api/nonce; clear-text admin passwords in X-Hmi-Pin never grant admin rights.
// POSTs must also carry a Host header naming this unit (IP, hostname, hostname.local or the
// NetBIOS name), so a DNS-rebinding page, which is same-origin, still cannot reach the API.

#include "http_server.h"
#include "http_auth.h"
#include "mara_crypto.h"
#include "net_parse.h"
#include "num_fmt.h"
#include "iwdg.h"
#include "lwip/tcp.h"
#include "lwip/tcpip.h"
#include "mara_prot.h"
#include "mara_vm.h"
#include "plc_hal.h"
#include "stm32f4xx_hal.h"
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

#define HTTP_LINE_BYTES          160U
#define HTTP_HDR_BYTES           208U
#define HTTP_MAX_HEADER_TOTAL    2048U
#define HTTP_BODY_BYTES          PROT_MAX_FRAME_BYTES   /* multiple of 4 for flash words */
#define HTTP_IDLE_TIMEOUT_S      15U
#define HTTP_PIN_MAX_FAILS       5U
#define HTTP_PIN_LOCKOUT_MS      10000U
#define HTTP_PIN_CLIENTS         4U      /* lockout is tracked per client IP */
#define HTTP_REQUEST_TIMEOUT_S   10U     /* a started request must be complete by then */

_Static_assert((HTTP_BODY_BYTES % 4U) == 0U, "body buffer must hold whole flash words");

typedef enum {
    HC_FREE = 0,
    HC_REQ_LINE,
    HC_HEADERS,
    HC_BODY,       /* collecting a MaraProt frame */
    HC_UPLOAD,     /* streaming the HMI image into flash */
    HC_WAIT,       /* MaraProt job running */
    HC_SEND,
    HC_DRAIN,      /* discard the rest of a rejected request body, then close */
    HC_CLOSING
} HttpState_t;

typedef enum {
    JOB_MARA = 0,
    JOB_ERASE,
    JOB_PROGRAM,
    JOB_FINALIZE
} HttpJob_t;

typedef enum {
    JOB_NONE = 0,
    JOB_QUEUED,    /* waiting for HTTP_Server_Poll */
    JOB_EXECUTED,  /* done, completion not yet posted to tcpip_thread */
    JOB_POSTED
} HttpJobState_t;

typedef enum {
    ROUTE_NONE = 0,
    ROUTE_PAGE,
    ROUTE_NONCE,
    ROUTE_MARA,
    ROUTE_HMI
} HttpRoute_t;

typedef struct {
    struct tcp_pcb  *p_pcb;
    struct pbuf     *p_pending;       /* received, not yet consumed */
    HttpState_t      state;
    HttpRoute_t      route;
    volatile uint8_t jobState;
    uint8_t          job;
    bool             jobOk;
    bool             isGet;
    bool             isPost;
    bool             closeAfter;
    bool             havePin;
    bool             haveAdminAuth;
    bool             adminAuthMalformed;
    bool             haveBodySha256;
    bool             bodySha256Malformed;
    bool             lineTruncated;
    bool             finReceived;
    bool             streamsFlash;
    bool             uploadGzip;
    bool             hostOk;
    uint8_t          idleSec;
    uint8_t          reqSec;
    uint16_t         headerTotal;
    uint16_t         lineLen;
    uint16_t         bodyLen;
    uint16_t         hdrLen;
    uint16_t         hdrSent;
    uint32_t         contentLen;
    uint32_t         bodyReceived;
    uint32_t         flashOffset;
    uint32_t         drainRemaining;
    const uint8_t   *p_tx;
    uint32_t         txRemaining;
    uint8_t          adminNonce[HTTP_AUTH_NONCE_BYTES];
    uint8_t          adminMac[HTTP_AUTH_MAC_BYTES];
    uint8_t          bodySha256[MARA_SHA256_BYTES];
    char             pin[PROT_MAX_PASSWORD_BYTES + 2U];
    char             line[HTTP_LINE_BYTES];
    char             hdr[HTTP_HDR_BYTES];
    uint8_t          body[HTTP_BODY_BYTES] __attribute__((aligned(4)));
} HttpConn_t;

static HttpConn_t      g_http_conns[HTTP_MAX_CONNS];
static struct tcp_pcb *g_http_listenPcb;
static HttpConn_t     *g_http_uploadConn;
static MaraSha256_t    g_http_uploadSha;
static HttpNonceTable_t g_http_nonces;
static volatile bool   g_http_ready;
static bool            g_http_hmiValid;

typedef struct {
    uint32_t ip;               /* 0 = free */
    uint32_t lockUntilMs;
    uint32_t lastMs;
    uint8_t  fails;
} HttpPinClient_t;

/* Per client so that one host guessing PINs cannot lock everybody else out. */
static HttpPinClient_t g_http_pinClients[HTTP_PIN_CLIENTS];

static const char kFallbackPage[] =
    "<!DOCTYPE html><html><head><meta charset=\"utf-8\"><title>PLC HMI</title></head>"
    "<body style=\"font-family:sans-serif;background:#D9DCE0;color:#2E3338;padding:2em\">"
    "<h2>No HMI deployed</h2><p>Upload one via Maraview or POST /api/hmi.</p></body></html>";

static void http_run(HttpConn_t *p_c);

// ---------------------------------------------------------------------------------------------
// HMI flash
// ---------------------------------------------------------------------------------------------

static bool hmi_image_valid(void)
{
    const HmiFlashHeader_t *p_hdr = (const HmiFlashHeader_t *)HMI_FLASH_BASE;
    if (p_hdr->magic != HMI_FLASH_MAGIC || p_hdr->sizeBytes == 0U || p_hdr->sizeBytes > HMI_MAX_BYTES) {
        return false;
    }
    const uint8_t *p_data = (const uint8_t *)(HMI_FLASH_BASE + sizeof(HmiFlashHeader_t));
    return VM_CalcCrc32(p_data, p_hdr->sizeBytes) == p_hdr->crc32;
}

static bool hmi_erase(void)
{
    FLASH_EraseInitTypeDef erase = {
        .TypeErase    = FLASH_TYPEERASE_SECTORS,
        .Sector       = FLASH_SECTOR_7,
        .NbSectors    = 1U,
        .VoltageRange = FLASH_VOLTAGE_RANGE_3
    };
    uint32_t sectorError = 0U;

    // A single-bank F407 stalls all flash fetches for 1-2 s while erasing.
    PLC_HAL_FlashGuard(true);
    HAL_IWDG_Refresh(&hiwdg);
    HAL_FLASH_Unlock();
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_EOP | FLASH_FLAG_OPERR | FLASH_FLAG_WRPERR |
                           FLASH_FLAG_PGAERR | FLASH_FLAG_PGPERR | FLASH_FLAG_PGSERR);
    HAL_StatusTypeDef st = HAL_FLASHEx_Erase(&erase, &sectorError);
    HAL_FLASH_Lock();
    HAL_IWDG_Refresh(&hiwdg);
    PLC_HAL_FlashGuard(false);
    return st == HAL_OK;
}

static bool hmi_program(uint32_t address, const uint8_t *p_data, uint32_t lenBytes)
{
    if (address < HMI_FLASH_BASE || (address + lenBytes) > (HMI_FLASH_BASE + HMI_FLASH_SIZE)) {
        return false;
    }
    bool ok = true;
    HAL_FLASH_Unlock();
    for (uint32_t off = 0U; off < lenBytes && ok; off += 4U) {
        uint32_t word = 0xFFFFFFFFUL;
        uint32_t n = (lenBytes - off < 4U) ? (lenBytes - off) : 4U;
        memcpy(&word, &p_data[off], n);
        ok = (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, address + off, word) == HAL_OK);
    }
    HAL_FLASH_Lock();
    return ok;
}

// The header is written last, so an interrupted upload leaves the sector invalid.
static bool hmi_finalize(uint32_t sizeBytes, bool gzip)
{
    HmiFlashHeader_t hdr = {
        .magic     = HMI_FLASH_MAGIC,
        .sizeBytes = sizeBytes,
        .crc32     = VM_CalcCrc32((const uint8_t *)(HMI_FLASH_BASE + sizeof(HmiFlashHeader_t)), sizeBytes),
        .flags     = gzip ? HMI_FLASH_FLAG_GZIP : 0U,
        .reserved  = 0U
    };
    return hmi_program(HMI_FLASH_BASE, (const uint8_t *)&hdr, sizeof(hdr));
}

// ---------------------------------------------------------------------------------------------
// Connection lifecycle (tcpip_thread)
// ---------------------------------------------------------------------------------------------

static void conn_release(HttpConn_t *p_c)
{
    if (p_c->p_pending != NULL) {
        pbuf_free(p_c->p_pending);
        p_c->p_pending = NULL;
    }
    p_c->p_pcb = NULL;
    if (p_c->jobState != JOB_NONE) {
        return;   /* slot is reclaimed when the job completes */
    }
    if (g_http_uploadConn == p_c) {
        g_http_uploadConn = NULL;
    }
    p_c->state = HC_FREE;
}

static void conn_detach(struct tcp_pcb *p_pcb)
{
    tcp_arg(p_pcb, NULL);
    tcp_recv(p_pcb, NULL);
    tcp_sent(p_pcb, NULL);
    tcp_err(p_pcb, NULL);
    tcp_poll(p_pcb, NULL, 0U);
}

static void conn_close(HttpConn_t *p_c)
{
    struct tcp_pcb *p_pcb = p_c->p_pcb;
    if (p_pcb == NULL) {
        conn_release(p_c);
        return;
    }
    if (p_c->p_pending != NULL) {
        tcp_recved(p_pcb, p_c->p_pending->tot_len);
        pbuf_free(p_c->p_pending);
        p_c->p_pending = NULL;
    }
    if (tcp_close(p_pcb) != ERR_OK) {
        p_c->state = HC_CLOSING;   /* retried from the poll callback */
        return;
    }
    conn_detach(p_pcb);
    conn_release(p_c);
}

// Only for connections other than the one whose callback is currently running.
static void conn_abort(HttpConn_t *p_c)
{
    struct tcp_pcb *p_pcb = p_c->p_pcb;
    if (p_pcb != NULL) {
        conn_detach(p_pcb);
        tcp_abort(p_pcb);
    }
    conn_release(p_c);
}

static void conn_reset_request(HttpConn_t *p_c)
{
    p_c->route          = ROUTE_NONE;
    p_c->isGet          = false;
    p_c->isPost         = false;
    p_c->closeAfter         = false;
    p_c->havePin            = false;
    p_c->haveAdminAuth      = false;
    p_c->adminAuthMalformed = false;
    p_c->haveBodySha256     = false;
    p_c->bodySha256Malformed = false;
    p_c->lineTruncated      = false;
    p_c->hostOk             = false;
    p_c->streamsFlash       = false;
    p_c->reqSec             = 0U;
    p_c->headerTotal        = 0U;
    p_c->lineLen            = 0U;
    p_c->bodyLen            = 0U;
    p_c->contentLen         = 0U;
    p_c->bodyReceived       = 0U;
    p_c->flashOffset        = 0U;
    p_c->drainRemaining     = 0U;
    p_c->pin[0]             = '\0';
    memset(p_c->adminNonce, 0, sizeof(p_c->adminNonce));
    memset(p_c->adminMac, 0, sizeof(p_c->adminMac));
    memset(p_c->bodySha256, 0, sizeof(p_c->bodySha256));
    p_c->state              = HC_REQ_LINE;
}

static void conn_consume(HttpConn_t *p_c, uint16_t lenBytes)
{
    p_c->p_pending = pbuf_free_header(p_c->p_pending, lenBytes);
    if (p_c->p_pcb != NULL) {
        tcp_recved(p_c->p_pcb, lenBytes);
    }
}

static void queue_job(HttpConn_t *p_c, HttpJob_t job)
{
    p_c->job = (uint8_t)job;
    __DMB();
    p_c->jobState = JOB_QUEUED;
}

// ---------------------------------------------------------------------------------------------
// Responses
// ---------------------------------------------------------------------------------------------

static void respond(HttpConn_t *p_c, const char *p_status, const char *p_type,
                    const char *p_extra, const void *p_data, uint32_t lenBytes)
{
    int n = NUM_Snprintf(p_c->hdr, sizeof(p_c->hdr),
                         "HTTP/1.1 %s\r\nContent-Type: %s\r\nContent-Length: %lu\r\n%s"
                         "Cache-Control: no-cache\r\nConnection: %s\r\n\r\n",
                         p_status, p_type, (unsigned long)lenBytes, p_extra,
                         p_c->closeAfter ? "close" : "keep-alive");
    p_c->hdrLen      = (n > 0 && n < (int)sizeof(p_c->hdr)) ? (uint16_t)n : 0U;
    p_c->hdrSent     = 0U;
    p_c->p_tx        = (const uint8_t *)p_data;
    p_c->txRemaining = lenBytes;
    p_c->state       = HC_SEND;
}

static void respond_text(HttpConn_t *p_c, const char *p_status, const char *p_text)
{
    respond(p_c, p_status, "text/plain", "", p_text, (uint32_t)strlen(p_text));
}

// Error reply followed by connection close; any unread request body is discarded first.
static void respond_error(HttpConn_t *p_c, const char *p_status)
{
    p_c->closeAfter     = true;
    p_c->drainRemaining = (p_c->contentLen > p_c->bodyReceived) ? (p_c->contentLen - p_c->bodyReceived) : 0U;
    respond_text(p_c, p_status, p_status);
}

// Returns true once the whole response has been handed to LwIP.
static bool send_pump(HttpConn_t *p_c)
{
    while (p_c->hdrSent < p_c->hdrLen || p_c->txRemaining > 0U) {
        bool           isHdr = (p_c->hdrSent < p_c->hdrLen);
        const uint8_t *p_src = isHdr ? (const uint8_t *)&p_c->hdr[p_c->hdrSent] : p_c->p_tx;
        uint32_t       len   = isHdr ? (uint32_t)(p_c->hdrLen - p_c->hdrSent) : p_c->txRemaining;
        uint32_t       room  = tcp_sndbuf(p_c->p_pcb);
        if (len > TCP_MSS) { len = TCP_MSS; }
        if (len > room)    { len = room; }
        if (len == 0U) {
            break;
        }
        bool    more  = isHdr ? (p_c->txRemaining > 0U) : (len < p_c->txRemaining);
        uint8_t flags = (uint8_t)(TCP_WRITE_FLAG_COPY | (more ? TCP_WRITE_FLAG_MORE : 0U));
        if (tcp_write(p_c->p_pcb, p_src, (uint16_t)len, flags) != ERR_OK) {
            break;
        }
        if (isHdr) {
            p_c->hdrSent = (uint16_t)(p_c->hdrSent + len);
        } else {
            p_c->p_tx        += len;
            p_c->txRemaining -= len;
        }
    }
    tcp_output(p_c->p_pcb);
    return p_c->hdrSent >= p_c->hdrLen && p_c->txRemaining == 0U;
}

// ---------------------------------------------------------------------------------------------
// Request handling
// ---------------------------------------------------------------------------------------------

// Entry for a client IP. When the table is full the least recently used entry is reused,
// preferring one that is not locked out.
static HttpPinClient_t *pin_client(uint32_t ip, uint32_t nowMs)
{
    HttpPinClient_t *p_victim = NULL;
    bool victimLocked = true;
    uint32_t victimAge = 0U;
    for (uint8_t i = 0U; i < HTTP_PIN_CLIENTS; i++) {
        HttpPinClient_t *p_e = &g_http_pinClients[i];
        if (p_e->ip == ip) {
            return p_e;
        }
        bool locked = (p_e->ip != 0U) && (p_e->fails >= HTTP_PIN_MAX_FAILS) &&
                      ((int32_t)(nowMs - p_e->lockUntilMs) < 0);
        uint32_t age = (p_e->ip == 0U) ? UINT32_MAX : (nowMs - p_e->lastMs);
        if (p_victim == NULL || (victimLocked && !locked) || (locked == victimLocked && age > victimAge)) {
            p_victim     = p_e;
            victimLocked = locked;
            victimAge    = age;
        }
    }
    memset(p_victim, 0, sizeof(*p_victim));
    p_victim->ip = ip;
    return p_victim;
}

static HttpPinClient_t *conn_client_slot(HttpConn_t *p_c, uint32_t nowMs)
{
    uint32_t ip = ip4_addr_get_u32(ip_2_ip4(&p_c->p_pcb->remote_ip));
    HttpPinClient_t *p_e = pin_client((ip != 0U) ? ip : 1U, nowMs);
    p_e->lastMs = nowMs;
    return p_e;
}

static bool client_locked(HttpPinClient_t *p_e, uint32_t nowMs)
{
    if (p_e->fails >= HTTP_PIN_MAX_FAILS) {
        if ((int32_t)(nowMs - p_e->lockUntilMs) < 0) {
            return true;
        }
        p_e->fails = 0U;
    }
    return false;
}

static bool pin_accept(HttpConn_t *p_c)
{
    if (!p_c->havePin || p_c->p_pcb == NULL) {
        return false;
    }
    uint32_t nowMs = HAL_GetTick();
    HttpPinClient_t *p_e = conn_client_slot(p_c, nowMs);
    if (client_locked(p_e, nowMs)) {
        return false;
    }
    if (PLC_HAL_CheckOperatorPin(p_c->pin)) {
        p_e->fails = 0U;
        return true;
    }
    p_e->fails++;
    p_e->lockUntilMs = nowMs + HTTP_PIN_LOCKOUT_MS;
    return false;
}

static bool admin_consume_nonce(HttpConn_t *p_c, const char **pp_errStatus)
{
    if (!p_c->haveAdminAuth) {
        *pp_errStatus = "401 Unauthorized";
        return false;
    }
    if (p_c->adminAuthMalformed || p_c->p_pcb == NULL) {
        *pp_errStatus = "403 Forbidden";
        return false;
    }
    uint32_t nowMs = HAL_GetTick();
    HttpPinClient_t *p_e = conn_client_slot(p_c, nowMs);
    if (client_locked(p_e, nowMs)) {
        *pp_errStatus = "403 Forbidden";
        return false;
    }
    if (!HTTP_NonceConsume(&g_http_nonces, p_c->adminNonce, nowMs)) {
        *pp_errStatus = "403 Forbidden";
        return false;
    }
    return true;
}

static bool admin_verify_mac(HttpConn_t *p_c, const char *p_method, const char *p_path,
                             const uint8_t bodySha256[MARA_SHA256_BYTES])
{
    if (p_c->p_pcb == NULL) {
        return false;
    }
    uint32_t nowMs = HAL_GetTick();
    HttpPinClient_t *p_e = conn_client_slot(p_c, nowMs);
    if (PLC_HAL_VerifyAdminAuth(p_c->adminNonce, p_method, p_path, bodySha256, p_c->adminMac)) {
        p_e->fails = 0U;
        return true;
    }
    p_e->fails++;
    p_e->lockUntilMs = nowMs + HTTP_PIN_LOCKOUT_MS;
    return false;
}

static void handle_nonce(HttpConn_t *p_c)
{
    uint8_t nonce[HTTP_AUTH_NONCE_BYTES];
    for (uint8_t i = 0U; i < HTTP_AUTH_NONCE_BYTES; i += 4U) {
        uint32_t r = PLC_HAL_RngNext();
        memcpy(&nonce[i], &r, 4U);
    }
    HTTP_NonceIssue(&g_http_nonces, nonce, HAL_GetTick());

    /* Use p_c->body so the response buffer outlives respond() until send_pump finishes. */
    memcpy(&p_c->body[0], "{\"nonce\":\"", 10U);
    HTTP_AuthFormatHex(nonce, HTTP_AUTH_NONCE_BYTES, (char *)&p_c->body[10]);
    memcpy(&p_c->body[42], "\"}", 2U);
    respond(p_c, "200 OK", "application/json", "", p_c->body, 44U);
}

static void handle_page(HttpConn_t *p_c)
{
    if (g_http_hmiValid) {
        const HmiFlashHeader_t *p_hdr = (const HmiFlashHeader_t *)HMI_FLASH_BASE;
        const char *p_enc = ((p_hdr->flags & HMI_FLASH_FLAG_GZIP) != 0U) ? "Content-Encoding: gzip\r\n" : "";
        p_c->streamsFlash = true;
        respond(p_c, "200 OK", "text/html; charset=utf-8", p_enc,
                (const void *)(HMI_FLASH_BASE + sizeof(HmiFlashHeader_t)), p_hdr->sizeBytes);
    } else {
        respond(p_c, "200 OK", "text/html; charset=utf-8", "", kFallbackPage, sizeof(kFallbackPage) - 1U);
    }
}

static void begin_upload(HttpConn_t *p_c)
{
    if (!p_c->haveAdminAuth || !p_c->haveBodySha256) {
        respond_error(p_c, "401 Unauthorized");
        return;
    }
    if (p_c->adminAuthMalformed || p_c->bodySha256Malformed) {
        respond_error(p_c, "403 Forbidden");
        return;
    }
    if (p_c->contentLen == 0U) {
        respond_error(p_c, "411 Length Required");
        return;
    }
    if (p_c->contentLen > HMI_MAX_BYTES) {
        respond_error(p_c, "413 Payload Too Large");
        return;
    }
    if (g_http_uploadConn != NULL) {
        respond_error(p_c, "503 Busy");
        return;
    }
    const char *p_err = "403 Forbidden";
    if (!admin_consume_nonce(p_c, &p_err) ||
        !admin_verify_mac(p_c, "POST", "/api/hmi", p_c->bodySha256)) {
        respond_error(p_c, p_err);
        return;
    }
    g_http_uploadConn = p_c;
    g_http_hmiValid   = false;
    MaraSha256_Init(&g_http_uploadSha);
    for (uint8_t i = 0U; i < HTTP_MAX_CONNS; i++) {
        HttpConn_t *p_o = &g_http_conns[i];
        if (p_o != p_c && p_o->state == HC_SEND && p_o->streamsFlash) {
            conn_abort(p_o);   /* its source data is about to be erased */
        }
    }
    p_c->closeAfter = true;
    p_c->state      = HC_UPLOAD;
    queue_job(p_c, JOB_ERASE);
}

static void headers_complete(HttpConn_t *p_c)
{
    if (p_c->isPost && !p_c->hostOk) {
        respond_error(p_c, "403 Forbidden");
        return;
    }
    if (p_c->isGet && p_c->route == ROUTE_PAGE) {
        handle_page(p_c);
    } else if (p_c->isGet && p_c->route == ROUTE_NONCE) {
        handle_nonce(p_c);
    } else if (p_c->isPost && p_c->route == ROUTE_MARA) {
        if (p_c->contentLen < PROT_OVERHEAD_BYTES || p_c->contentLen > PROT_MAX_FRAME_BYTES) {
            respond_error(p_c, "400 Bad Request");
        } else {
            p_c->state = HC_BODY;
        }
    } else if (p_c->isPost && p_c->route == ROUTE_HMI) {
        begin_upload(p_c);
    } else {
        respond_error(p_c, "404 Not Found");
    }
}

static void mara_frame_complete(HttpConn_t *p_c)
{
    const uint8_t *p_f = p_c->body;
    uint16_t payloadLen = (uint16_t)(p_f[8] | ((uint16_t)p_f[9] << 8U));
    if (p_f[0] != PROT_MAGIC_0 || p_f[1] != PROT_MAGIC_1 ||
        (p_f[2] & PROT_FLAG_ENCRYPTED) != 0U ||
        (uint32_t)payloadLen + PROT_OVERHEAD_BYTES != p_c->bodyLen) {
        respond_error(p_c, "400 Bad Request");
        return;
    }
    uint8_t bodyHash[MARA_SHA256_BYTES];
    bool haveHash = false;
    if (p_c->haveBodySha256) {
        if (p_c->bodySha256Malformed) {
            respond_error(p_c, "403 Forbidden");
            return;
        }
        MaraSha256_Two(p_c->body, p_c->bodyLen, NULL, 0U, bodyHash);
        haveHash = true;
        if (!HTTP_AuthBodySha256Equal(p_c->bodySha256, bodyHash)) {
            respond_error(p_c, "403 Forbidden");
            return;
        }
    }
    HttpMaraAccess_t access = HTTP_AuthClassifyOpcode(p_f[6]);
    if (access == HTTP_MARA_DENY) {
        /* Program upload, UNIT_CONFIG_EXT, DFU etc. stay off HTTP. */
        respond_error(p_c, "403 Forbidden");
        return;
    }
    if (access == HTTP_MARA_OPERATOR) {
        if (p_c->haveAdminAuth) {
            const char *p_err = "403 Forbidden";
            if (!haveHash) {
                MaraSha256_Two(p_c->body, p_c->bodyLen, NULL, 0U, bodyHash);
            }
            if (!admin_consume_nonce(p_c, &p_err) ||
                !admin_verify_mac(p_c, "POST", "/api/mara", bodyHash)) {
                respond_error(p_c, "403 Forbidden");
                return;
            }
        } else if (!pin_accept(p_c)) {
            respond_error(p_c, "401 Unauthorized");
            return;
        }
    } else if (access == HTTP_MARA_ADMIN) {
        const char *p_err = "403 Forbidden";
        if (!admin_consume_nonce(p_c, &p_err)) {
            respond_error(p_c, p_err);
            return;
        }
        if (!haveHash) {
            MaraSha256_Two(p_c->body, p_c->bodyLen, NULL, 0U, bodyHash);
        }
        if (!admin_verify_mac(p_c, "POST", "/api/mara", bodyHash)) {
            respond_error(p_c, "403 Forbidden");
            return;
        }
    }
    p_c->state = HC_WAIT;
    queue_job(p_c, JOB_MARA);
}

static void parse_request_line(HttpConn_t *p_c)
{
    char *p_path;
    p_c->isGet  = (strncmp(p_c->line, "GET ", 4U) == 0);
    p_c->isPost = (strncmp(p_c->line, "POST ", 5U) == 0);
    p_path = strchr(p_c->line, ' ');
    if (p_path == NULL) {
        return;
    }
    p_path++;
    size_t n = strcspn(p_path, " ?");
    if ((n == 1U && p_path[0] == '/') || (n == 11U && strncmp(p_path, "/index.html", n) == 0)) {
        p_c->route = ROUTE_PAGE;
    } else if (n == 10U && strncmp(p_path, "/api/nonce", n) == 0) {
        p_c->route = ROUTE_NONCE;
    } else if (n == 9U && strncmp(p_path, "/api/mara", n) == 0) {
        p_c->route = ROUTE_MARA;
    } else if (n == 8U && strncmp(p_path, "/api/hmi", n) == 0) {
        p_c->route = ROUTE_HMI;
    }
    if (strstr(p_path, "HTTP/1.0") != NULL) {
        p_c->closeAfter = true;
    }
}

static const char *header_value(const char *p_line, const char *p_name)
{
    size_t n = strlen(p_name);
    if (strncasecmp(p_line, p_name, n) != 0 || p_line[n] != ':') {
        return NULL;
    }
    p_line += n + 1U;
    while (*p_line == ' ' || *p_line == '\t') {
        p_line++;
    }
    return p_line;
}

static void parse_header_line(HttpConn_t *p_c, bool truncated)
{
    const char *p_val;
    if ((p_val = header_value(p_c->line, "Content-Length")) != NULL) {
        p_c->contentLen = NUM_ParseU32(p_val);
    } else if ((p_val = header_value(p_c->line, "X-Hmi-Pin")) != NULL) {
        strncpy(p_c->pin, p_val, sizeof(p_c->pin) - 1U);   /* over-long values never match */
        p_c->pin[sizeof(p_c->pin) - 1U] = '\0';
        p_c->havePin = true;
    } else if ((p_val = header_value(p_c->line, "X-Admin-Auth")) != NULL) {
        p_c->haveAdminAuth      = true;
        p_c->adminAuthMalformed = truncated || !HTTP_AuthParseHeader(p_val, p_c->adminNonce, p_c->adminMac);
    } else if ((p_val = header_value(p_c->line, "X-Body-Sha256")) != NULL) {
        p_c->haveBodySha256      = true;
        p_c->bodySha256Malformed = truncated || !HTTP_AuthParseBodySha256(p_val, p_c->bodySha256);
    } else if ((p_val = header_value(p_c->line, "Connection")) != NULL) {
        if (strncasecmp(p_val, "close", 5U) == 0) {
            p_c->closeAfter = true;
        }
    } else if ((p_val = header_value(p_c->line, "Host")) != NULL && p_c->p_pcb != NULL) {
        char ipStr[IP4ADDR_STRLEN_MAX];
        const struct netif *p_netif = netif_default;
        ip4addr_ntoa_r(ip_2_ip4(&p_c->p_pcb->local_ip), ipStr, (int)sizeof(ipStr));
        p_c->hostOk = NETP_HostAllowed(p_val, ipStr,
                                       (p_netif != NULL) ? netif_get_hostname(p_netif) : NULL);
    }
}

// Consume buffered input and push pending output as far as possible.
static void http_run(HttpConn_t *p_c)
{
    while (p_c->p_pcb != NULL) {
        switch (p_c->state) {
            case HC_REQ_LINE:
            case HC_HEADERS: {
                if (p_c->p_pending == NULL) {
                    goto idle;
                }
                char ch = (char)pbuf_get_at(p_c->p_pending, 0U);
                conn_consume(p_c, 1U);
                if (++p_c->headerTotal > HTTP_MAX_HEADER_TOTAL) {
                    respond_error(p_c, "431 Headers Too Large");
                } else if (ch == '\n') {
                    bool truncated = p_c->lineTruncated;
                    p_c->lineTruncated = false;
                    p_c->line[p_c->lineLen] = '\0';
                    p_c->lineLen = 0U;
                    if (p_c->state == HC_REQ_LINE) {
                        if (p_c->line[0] != '\0') {
                            parse_request_line(p_c);
                            p_c->state = HC_HEADERS;
                        }
                    } else if (p_c->line[0] == '\0') {
                        headers_complete(p_c);
                    } else {
                        parse_header_line(p_c, truncated);
                    }
                } else if (ch != '\r') {
                    if (p_c->lineLen < (HTTP_LINE_BYTES - 1U)) {
                        p_c->line[p_c->lineLen++] = ch;
                    } else {
                        p_c->lineTruncated = true;
                    }
                }
                break;
            }

            case HC_BODY:
            case HC_UPLOAD: {
                bool upload = (p_c->state == HC_UPLOAD);
                if (p_c->jobState != JOB_NONE) {
                    goto idle;
                }
                uint32_t want = p_c->contentLen - p_c->bodyReceived;
                uint32_t room = HTTP_BODY_BYTES - p_c->bodyLen;
                if (want > room) { want = room; }
                if (want > 0U) {
                    if (p_c->p_pending == NULL) {
                        goto idle;
                    }
                    uint16_t got = pbuf_copy_partial(p_c->p_pending, &p_c->body[p_c->bodyLen], (uint16_t)want, 0U);
                    conn_consume(p_c, got);
                    if (upload && got > 0U) {
                        MaraSha256_Update(&g_http_uploadSha, &p_c->body[p_c->bodyLen], got);
                    }
                    p_c->bodyLen      = (uint16_t)(p_c->bodyLen + got);
                    p_c->bodyReceived += got;
                }
                bool complete = (p_c->bodyReceived >= p_c->contentLen);
                if (!upload) {
                    if (complete) {
                        mara_frame_complete(p_c);
                    }
                } else if (p_c->bodyLen == HTTP_BODY_BYTES || (complete && p_c->bodyLen > 0U)) {
                    if (p_c->flashOffset == 0U) {
                        p_c->uploadGzip = (p_c->bodyLen >= 2U && p_c->body[0] == 0x1FU && p_c->body[1] == 0x8BU);
                    }
                    queue_job(p_c, JOB_PROGRAM);
                }
                break;
            }

            case HC_SEND:
                if (p_c->drainRemaining > 0U && p_c->p_pending != NULL) {
                    uint16_t n = p_c->p_pending->tot_len;
                    if (n > p_c->drainRemaining) { n = (uint16_t)p_c->drainRemaining; }
                    conn_consume(p_c, n);
                    p_c->drainRemaining -= n;
                }
                if (!send_pump(p_c)) {
                    goto idle;
                }
                if (!p_c->closeAfter) {
                    conn_reset_request(p_c);
                } else if (p_c->drainRemaining > 0U) {
                    p_c->state = HC_DRAIN;
                } else {
                    conn_close(p_c);
                    return;
                }
                break;

            case HC_DRAIN:
                if (p_c->p_pending != NULL) {
                    uint16_t n = p_c->p_pending->tot_len;
                    if (n > p_c->drainRemaining) { n = (uint16_t)p_c->drainRemaining; }
                    conn_consume(p_c, n);
                    p_c->drainRemaining -= n;
                }
                if (p_c->drainRemaining == 0U) {
                    conn_close(p_c);
                    return;
                }
                goto idle;

            default:
                goto idle;
        }
    }
    return;

idle:
    // Peer closed its side and nothing more can happen without further input.
    if (p_c->finReceived && p_c->jobState == JOB_NONE && p_c->state != HC_SEND) {
        conn_close(p_c);
    }
}

// ---------------------------------------------------------------------------------------------
// Job completion (tcpip_thread) and execution (protocol task)
// ---------------------------------------------------------------------------------------------

static void job_done_cb(void *p_arg)
{
    HttpConn_t *p_c = (HttpConn_t *)p_arg;
    p_c->jobState = JOB_NONE;

    if (p_c->job == (uint8_t)JOB_FINALIZE) {
        g_http_hmiValid = hmi_image_valid();
        p_c->jobOk      = p_c->jobOk && g_http_hmiValid;
    }
    if (p_c->p_pcb == NULL) {
        conn_release(p_c);
        return;
    }
    p_c->idleSec = 0U;

    switch ((HttpJob_t)p_c->job) {
        case JOB_MARA:
            if (p_c->bodyLen > 0U) {
                respond(p_c, "200 OK", "application/octet-stream", "", p_c->body, p_c->bodyLen);
            } else {
                respond_error(p_c, "400 Bad Request");   /* e.g. frame addressed elsewhere */
            }
            break;
        case JOB_ERASE:
            if (!p_c->jobOk) {
                g_http_uploadConn = NULL;
                respond_error(p_c, "500 Flash Erase Failed");
            }
            break;
        case JOB_PROGRAM:
            if (!p_c->jobOk) {
                g_http_uploadConn = NULL;
                respond_error(p_c, "500 Flash Write Failed");
            } else {
                p_c->flashOffset += p_c->bodyLen;
                p_c->bodyLen = 0U;
                if (p_c->bodyReceived >= p_c->contentLen) {
                    uint8_t bodyHash[MARA_SHA256_BYTES];
                    MaraSha256_Final(&g_http_uploadSha, bodyHash);
                    if (!HTTP_AuthBodySha256Equal(p_c->bodySha256, bodyHash)) {
                        g_http_uploadConn = NULL;
                        respond_error(p_c, "403 Forbidden");
                    } else {
                        queue_job(p_c, JOB_FINALIZE);
                    }
                }
            }
            break;
        case JOB_FINALIZE:
            g_http_uploadConn = NULL;
            if (p_c->jobOk) {
                respond_text(p_c, "200 OK", "OK");
            } else {
                respond_error(p_c, "500 Verify Failed");
            }
            break;
    }
    http_run(p_c);
}

void HTTP_Server_Poll(void)
{
    if (!g_http_ready) {
        return;
    }
    for (uint8_t i = 0U; i < HTTP_MAX_CONNS; i++) {
        HttpConn_t *p_c = &g_http_conns[i];
        if (p_c->jobState == JOB_QUEUED) {
            __DMB();
            switch ((HttpJob_t)p_c->job) {
                case JOB_MARA:
                    p_c->bodyLen = PLC_HAL_HttpMara(p_c->body, p_c->bodyLen, p_c->body);
                    p_c->jobOk   = true;
                    break;
                case JOB_ERASE:
                    p_c->jobOk = hmi_erase();
                    break;
                case JOB_PROGRAM:
                    p_c->jobOk = hmi_program(HMI_FLASH_BASE + sizeof(HmiFlashHeader_t) + p_c->flashOffset,
                                             p_c->body, p_c->bodyLen);
                    break;
                case JOB_FINALIZE:
                    p_c->jobOk = hmi_finalize(p_c->flashOffset, p_c->uploadGzip);
                    break;
            }
            __DMB();
            p_c->jobState = JOB_EXECUTED;
        }
        if (p_c->jobState == JOB_EXECUTED) {
            p_c->jobState = JOB_POSTED;
            if (tcpip_callback(job_done_cb, p_c) != ERR_OK) {
                p_c->jobState = JOB_EXECUTED;   /* mailbox full, retry on next poll */
            }
        }
    }
}

// ---------------------------------------------------------------------------------------------
// LwIP callbacks
// ---------------------------------------------------------------------------------------------

static err_t on_recv(void *p_arg, struct tcp_pcb *p_pcb, struct pbuf *p, err_t err)
{
    HttpConn_t *p_c = (HttpConn_t *)p_arg;
    if (p_c == NULL || err != ERR_OK) {
        if (p != NULL) {
            tcp_recved(p_pcb, p->tot_len);
            pbuf_free(p);
        }
        return ERR_OK;
    }
    if (p == NULL) {
        p_c->finReceived = true;
    } else if (p_c->state == HC_CLOSING) {
        tcp_recved(p_pcb, p->tot_len);
        pbuf_free(p);
        return ERR_OK;
    } else {
        p_c->idleSec = 0U;
        if (p_c->p_pending == NULL) {
            p_c->p_pending = p;
        } else {
            pbuf_cat(p_c->p_pending, p);
        }
    }
    http_run(p_c);
    return ERR_OK;
}

static err_t on_sent(void *p_arg, struct tcp_pcb *p_pcb, u16_t len)
{
    HttpConn_t *p_c = (HttpConn_t *)p_arg;
    (void)p_pcb;
    (void)len;
    if (p_c != NULL) {
        p_c->idleSec = 0U;
        http_run(p_c);
    }
    return ERR_OK;
}

static err_t on_poll(void *p_arg, struct tcp_pcb *p_pcb)
{
    HttpConn_t *p_c = (HttpConn_t *)p_arg;
    (void)p_pcb;
    if (p_c == NULL) {
        return ERR_OK;
    }
    bool inRequest = (p_c->state == HC_REQ_LINE && p_c->headerTotal > 0U) ||
                     p_c->state == HC_HEADERS || p_c->state == HC_BODY;
    if (p_c->state == HC_CLOSING) {
        conn_close(p_c);
    } else if (p_c->jobState == JOB_NONE && ++p_c->idleSec >= HTTP_IDLE_TIMEOUT_S) {
        conn_close(p_c);
    } else if (inRequest && p_c->jobState == JOB_NONE && ++p_c->reqSec >= HTTP_REQUEST_TIMEOUT_S) {
        conn_close(p_c);   /* trickling a byte now and then must not hold a slot for hours */
    } else {
        http_run(p_c);
    }
    return ERR_OK;
}

static void on_err(void *p_arg, err_t err)
{
    HttpConn_t *p_c = (HttpConn_t *)p_arg;
    (void)err;
    if (p_c != NULL) {
        conn_release(p_c);   /* LwIP has already freed the pcb */
    }
}

static HttpConn_t *alloc_conn(void)
{
    HttpConn_t *p_victim = NULL;
    for (uint8_t i = 0U; i < HTTP_MAX_CONNS; i++) {
        HttpConn_t *p_c = &g_http_conns[i];
        if (p_c->state == HC_FREE) {
            return p_c;
        }
        // Browsers keep spare sockets open; recycle the longest-idle one between requests.
        if (p_c->state == HC_REQ_LINE && p_c->headerTotal == 0U && p_c->jobState == JOB_NONE &&
            (p_victim == NULL || p_c->idleSec > p_victim->idleSec)) {
            p_victim = p_c;
        }
    }
    if (p_victim != NULL) {
        conn_abort(p_victim);
    }
    return p_victim;
}

static err_t on_accept(void *p_arg, struct tcp_pcb *p_pcb, err_t err)
{
    (void)p_arg;
    if (err != ERR_OK || p_pcb == NULL) {
        return ERR_VAL;
    }
    HttpConn_t *p_c = alloc_conn();
    if (p_c == NULL) {
        tcp_abort(p_pcb);
        return ERR_ABRT;
    }
    memset(p_c, 0, sizeof(*p_c));
    p_c->p_pcb = p_pcb;
    conn_reset_request(p_c);
    tcp_arg(p_pcb, p_c);
    tcp_recv(p_pcb, on_recv);
    tcp_sent(p_pcb, on_sent);
    tcp_err(p_pcb, on_err);
    tcp_poll(p_pcb, on_poll, 2U);   /* 2 x 500 ms */
    tcp_nagle_disable(p_pcb);
    return ERR_OK;
}

static void init_cb(void *p_arg)
{
    (void)p_arg;
    if (g_http_listenPcb != NULL) {
        return;
    }
    HTTP_NonceInit(&g_http_nonces);
    g_http_hmiValid = hmi_image_valid();
    struct tcp_pcb *p_pcb = tcp_new();
    if (p_pcb == NULL) {
        return;
    }
    if (tcp_bind(p_pcb, IP_ADDR_ANY, HTTP_SERVER_PORT) != ERR_OK) {
        tcp_close(p_pcb);
        return;
    }
    g_http_listenPcb = tcp_listen(p_pcb);
    if (g_http_listenPcb != NULL) {
        tcp_accept(g_http_listenPcb, on_accept);
        g_http_ready = true;
    }
}

void HTTP_Server_Init(void)
{
    tcpip_callback(init_cb, NULL);
}
