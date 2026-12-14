// Non-blocking LwIP raw-TCP HTTP/1.1 REST client for RestGet and RestPost VM blocks.

#include "rest_client.h"
#include "net_parse.h"
#include "num_fmt.h"
#include "stm32f4xx_hal.h"
#include "lwip/dns.h"
#include "lwip/ip_addr.h"
#include "lwip/tcp.h"
#include "lwip/tcpip.h"
#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* Request lifecycle. The VM task owns the request (gen, active, parameters) and never blocks:
 * it posts to the tcpip thread with tcpip_try_callback() and retries on the next scan when the
 * mailbox is full. Every lwIP callback argument carries the slot index and the request
 * generation, so a DNS answer, connect or receive that belongs to an older request is ignored
 * and its connection closed. Results come back through res* and doneGen. */

#define REST_GEN_MASK        0x00FFFFFFU
#define REST_POLL_INTERVAL   2U          /* x 500 ms: reaps connections of dropped requests */
#define REST_STS_UNSUPPORTED (-3)        /* https:// or another scheme: never sent */

typedef struct {
    /* VM task */
    bool                 inUse;
    bool                 active;         /* a request is outstanding */
    bool                 startPosted;
    uint16_t             slotKey;
    int32_t              localStatus;    /* != 0: failed before reaching lwIP */
    volatile uint32_t    gen;            /* current request; bumped to drop it */
    bool                 isPost;
    char                 url[REST_MAX_URL_LEN + 1U];
    char                 jsonKey[REST_MAX_KEY_LEN + 1U];
    char                 host[96];
    char                 path[128];
    uint16_t             port;
    uint16_t             timeoutMs;
    float                txVal;
    uint32_t             startTickMs;
    float                lastVal;
    int32_t              lastStatus;
    /* tcpip thread */
    struct tcp_pcb      *p_pcb;
    NetpHttpRsp_t        rsp;
    char                 rxBuf[REST_RX_BUF_BYTES];
    /* tcpip thread to VM task, valid once doneGen == gen */
    int32_t              resStatus;
    float                resVal;
    bool                 resValOk;
    volatile uint32_t    doneGen;
} RestSlot_t;

static RestSlot_t g_rest_slots[REST_MAX_SLOTS];

static uint32_t next_gen(uint32_t gen)
{
    gen = (gen + 1U) & REST_GEN_MASK;
    return (gen == 0U) ? 1U : gen;
}

static void *make_arg(const RestSlot_t *p_slot, uint32_t gen)
{
    uintptr_t idx = (uintptr_t)(p_slot - g_rest_slots);
    return (void *)(((uintptr_t)gen << 8U) | (idx + 1U));
}

static RestSlot_t *arg_slot(void *arg, uint32_t *p_gen)
{
    uintptr_t v = (uintptr_t)arg;
    uintptr_t idx = (v & 0xFFU);
    if (idx == 0U || idx > REST_MAX_SLOTS) {
        return NULL;
    }
    *p_gen = (uint32_t)(v >> 8U);
    return &g_rest_slots[idx - 1U];
}

static bool is_current(const RestSlot_t *p_slot, uint32_t gen)
{
    return p_slot->inUse && p_slot->gen == gen;
}

static RestSlot_t *find_or_alloc_slot(uint16_t slotKey)
{
    for (uint8_t i = 0U; i < REST_MAX_SLOTS; i++) {
        if (g_rest_slots[i].inUse && g_rest_slots[i].slotKey == slotKey) {
            return &g_rest_slots[i];
        }
    }
    for (uint8_t i = 0U; i < REST_MAX_SLOTS; i++) {
        if (!g_rest_slots[i].inUse && g_rest_slots[i].p_pcb == NULL) {
            uint32_t gen = g_rest_slots[i].gen;   /* keep counting: old callbacks may be queued */
            memset(&g_rest_slots[i], 0, sizeof(RestSlot_t));
            g_rest_slots[i].gen     = gen;
            g_rest_slots[i].inUse   = true;
            g_rest_slots[i].slotKey = slotKey;
            return &g_rest_slots[i];
        }
    }
    return NULL;
}

/* Returns false for a URL that is not plain http. */
static bool parse_http_url(RestSlot_t *p_slot)
{
    const char *p = p_slot->url;
    if (strncmp(p, "http://", 7U) == 0) {
        p += 7U;
    } else if (strstr(p, "://") != NULL) {
        return false;   /* https needs TLS: refuse rather than send it in clear text */
    }

    const char *p_slash = strchr(p, '/');
    size_t hostPortLen = (p_slash != NULL) ? (size_t)(p_slash - p) : strlen(p);
    if (hostPortLen >= sizeof(p_slot->host)) {
        hostPortLen = sizeof(p_slot->host) - 1U;
    }
    memcpy(p_slot->host, p, hostPortLen);
    p_slot->host[hostPortLen] = '\0';

    p_slot->port = 80U;
    char *p_colon = strchr(p_slot->host, ':');
    if (p_colon != NULL) {
        *p_colon = '\0';
        uint32_t parsedPort = NUM_ParseU32(p_colon + 1);
        if (parsedPort >= 1U && parsedPort <= 65535U) {
            p_slot->port = (uint16_t)parsedPort;
        }
    }

    if (p_slash != NULL && p_slash[0] != '\0') {
        strncpy(p_slot->path, p_slash, sizeof(p_slot->path) - 1U);
        p_slot->path[sizeof(p_slot->path) - 1U] = '\0';
    } else {
        strcpy(p_slot->path, "/");
    }
    return true;
}

static bool parse_json_float(const char *p_body, const char *p_key, float *p_out)
{
    if (p_body == NULL || p_out == NULL) {
        return false;
    }
    const char *p_search = p_body;
    if (p_key != NULL && p_key[0] != '\0') {
        char pattern[REST_MAX_KEY_LEN + 4U];
        NUM_Snprintf(pattern, sizeof(pattern), "\"%s\"", p_key);
        const char *p_found = strstr(p_body, pattern);
        if (p_found == NULL) {
            return false;
        }
        p_search = strchr(p_found + strlen(pattern), ':');
        if (p_search == NULL) {
            return false;
        }
        p_search++;
    }
    while (*p_search != '\0' && (isspace((unsigned char)*p_search) || *p_search == '"')) {
        p_search++;
    }
    return NUM_ParseFloat(p_search, p_out, NULL);
}

/* ------------------------------------------------------------------ tcpip thread */

/* Returns ERR_ABRT when the pcb had to be aborted (a callback of that pcb must return it). */
static err_t close_tpcb(struct tcp_pcb *p_pcb)
{
    tcp_arg(p_pcb, NULL);
    tcp_recv(p_pcb, NULL);
    tcp_err(p_pcb, NULL);
    tcp_poll(p_pcb, NULL, 0U);
    if (tcp_close(p_pcb) != ERR_OK) {
        tcp_abort(p_pcb);
        return ERR_ABRT;
    }
    return ERR_OK;
}

static err_t close_slot_pcb(RestSlot_t *p_slot, const struct tcp_pcb *p_current)
{
    struct tcp_pcb *p_pcb = p_slot->p_pcb;
    if (p_pcb == NULL) {
        return ERR_OK;
    }
    p_slot->p_pcb = NULL;
    err_t err = close_tpcb(p_pcb);
    return (p_pcb == p_current) ? err : ERR_OK;
}

/* Closes tpcb from inside one of its own callbacks. */
static err_t close_this(RestSlot_t *p_slot, struct tcp_pcb *tpcb)
{
    if (p_slot->p_pcb == tpcb) {
        return close_slot_pcb(p_slot, tpcb);
    }
    return close_tpcb(tpcb);
}

/* Publishes the result of request gen (if it is still the current one) and closes its pcb. */
static err_t publish_req(RestSlot_t *p_slot, uint32_t gen, int32_t status, bool valOk, float val,
                         const struct tcp_pcb *p_current)
{
    err_t err = close_slot_pcb(p_slot, p_current);
    if (is_current(p_slot, gen)) {
        p_slot->resStatus = status;
        p_slot->resValOk  = valOk;
        p_slot->resVal    = val;
        __DMB();
        p_slot->doneGen = gen;
    }
    return err;
}

static err_t finish_req(RestSlot_t *p_slot, uint32_t gen, int32_t status, const struct tcp_pcb *p_current)
{
    return publish_req(p_slot, gen, status, false, 0.0f, p_current);
}

static err_t complete_req(RestSlot_t *p_slot, uint32_t gen, const struct tcp_pcb *p_current)
{
    int32_t status = NETP_RspFinish(&p_slot->rsp, !p_slot->isPost);
    float parsed = 0.0f;
    bool valOk = !p_slot->isPost && status >= 0 && parse_json_float(p_slot->rxBuf, p_slot->jsonKey, &parsed);
    return publish_req(p_slot, gen, status, valOk, parsed, p_current);
}

static void rest_tcp_err(void *arg, err_t err)
{
    (void)err;
    uint32_t gen = 0U;
    RestSlot_t *p_slot = arg_slot(arg, &gen);
    if (p_slot != NULL) {
        p_slot->p_pcb = NULL;   /* already freed; only the slot's own pcb has callbacks set */
        (void)finish_req(p_slot, gen, -1, NULL);
    }
}

static err_t rest_tcp_poll(void *arg, struct tcp_pcb *tpcb)
{
    uint32_t gen = 0U;
    RestSlot_t *p_slot = arg_slot(arg, &gen);
    if (p_slot == NULL) {
        return close_tpcb(tpcb);
    }
    if (!is_current(p_slot, gen)) {
        return close_this(p_slot, tpcb);   /* the VM timed out or dropped this request */
    }
    return ERR_OK;
}

static err_t rest_tcp_recv(void *arg, struct tcp_pcb *tpcb, struct pbuf *p, err_t err)
{
    uint32_t gen = 0U;
    RestSlot_t *p_slot = arg_slot(arg, &gen);
    if (p != NULL) {
        if (p_slot != NULL && err == ERR_OK && is_current(p_slot, gen)) {
            for (const struct pbuf *q = p; q != NULL; q = q->next) {
                NETP_RspFeed(&p_slot->rsp, (const uint8_t *)q->payload, q->len);
            }
        }
        tcp_recved(tpcb, p->tot_len);
        pbuf_free(p);
    }
    if (p_slot == NULL) {
        return (p == NULL) ? close_tpcb(tpcb) : ERR_OK;
    }
    if (!is_current(p_slot, gen)) {
        return close_this(p_slot, tpcb);
    }
    if (p == NULL || NETP_RspComplete(&p_slot->rsp)) {
        return complete_req(p_slot, gen, tpcb);
    }
    return ERR_OK;
}

static err_t rest_tcp_connected(void *arg, struct tcp_pcb *tpcb, err_t err)
{
    uint32_t gen = 0U;
    RestSlot_t *p_slot = arg_slot(arg, &gen);
    if (p_slot == NULL) {
        return close_tpcb(tpcb);
    }
    if (!is_current(p_slot, gen)) {
        return close_this(p_slot, tpcb);
    }
    if (err != ERR_OK) {
        return finish_req(p_slot, gen, -1, tpcb);
    }

    /* Host carries the port when it is not the default, for virtual hosts and proxies. */
    char hostHdr[sizeof(p_slot->host) + 6U];
    if (p_slot->port != 80U) {
        NUM_Snprintf(hostHdr, sizeof(hostHdr), "%s:%u", p_slot->host, (unsigned)p_slot->port);
    } else {
        NUM_Snprintf(hostHdr, sizeof(hostHdr), "%s", p_slot->host);
    }

    char txBuf[512];
    int len = 0;
    if (p_slot->isPost) {
        /* nano printf has no %f: format the number ourselves; NaN/inf are not valid JSON. */
        char num[NUM_FMT_FLOAT_MAX_CHARS + 1U];
        if (isfinite(p_slot->txVal)) {
            num[NUM_FormatFloat(num, p_slot->txVal, 4U)] = '\0';
        } else {
            strcpy(num, "null");
        }
        char body[128];
        if (p_slot->jsonKey[0] != '\0') {
            NUM_Snprintf(body, sizeof(body), "{\"%s\":%s}", p_slot->jsonKey, num);
        } else {
            NUM_Snprintf(body, sizeof(body), "%s", num);
        }
        len = NUM_Snprintf(txBuf, sizeof(txBuf),
                           "POST %s HTTP/1.1\r\nHost: %s\r\nContent-Type: application/json\r\nContent-Length: %u\r\nConnection: close\r\n\r\n%s",
                           p_slot->path, hostHdr, (unsigned)strlen(body), body);
    } else {
        len = NUM_Snprintf(txBuf, sizeof(txBuf),
                           "GET %s HTTP/1.1\r\nHost: %s\r\nAccept: application/json\r\nConnection: close\r\n\r\n",
                           p_slot->path, hostHdr);
    }

    if (len <= 0 || len >= (int)sizeof(txBuf) ||
        tcp_write(tpcb, txBuf, (u16_t)len, TCP_WRITE_FLAG_COPY) != ERR_OK) {
        return finish_req(p_slot, gen, -1, tpcb);
    }
    tcp_output(tpcb);
    return ERR_OK;
}

static void start_tcp_connect(RestSlot_t *p_slot, uint32_t gen, const ip_addr_t *p_ip)
{
    (void)close_slot_pcb(p_slot, NULL);   /* never leave an older connection behind */
    struct tcp_pcb *p_pcb = tcp_new();
    if (p_pcb == NULL) {
        (void)finish_req(p_slot, gen, -1, NULL);
        return;
    }
    p_slot->p_pcb = p_pcb;
    NETP_RspInit(&p_slot->rsp, p_slot->rxBuf, (uint16_t)sizeof(p_slot->rxBuf));
    tcp_arg(p_pcb, make_arg(p_slot, gen));
    tcp_err(p_pcb, rest_tcp_err);
    tcp_recv(p_pcb, rest_tcp_recv);
    tcp_poll(p_pcb, rest_tcp_poll, REST_POLL_INTERVAL);
    if (tcp_connect(p_pcb, p_ip, p_slot->port, rest_tcp_connected) != ERR_OK) {
        (void)finish_req(p_slot, gen, -1, NULL);
    }
}

static void rest_dns_cb(const char *name, const ip_addr_t *ipaddr, void *callback_arg)
{
    (void)name;
    uint32_t gen = 0U;
    RestSlot_t *p_slot = arg_slot(callback_arg, &gen);
    if (p_slot == NULL || !is_current(p_slot, gen)) {
        return;   /* an older request's lookup */
    }
    if (ipaddr == NULL) {
        (void)finish_req(p_slot, gen, -1, NULL);
        return;
    }
    start_tcp_connect(p_slot, gen, ipaddr);
}

static void rest_start_cb(void *arg)
{
    uint32_t gen = 0U;
    RestSlot_t *p_slot = arg_slot(arg, &gen);
    if (p_slot == NULL || !is_current(p_slot, gen)) {
        return;
    }
    (void)close_slot_pcb(p_slot, NULL);
    ip_addr_t ip;
    if (ip4addr_aton(p_slot->host, ip_2_ip4(&ip))) {
        IP_SET_TYPE_VAL(ip, IPADDR_TYPE_V4);
        start_tcp_connect(p_slot, gen, &ip);
    } else {
        err_t dnsErr = dns_gethostbyname(p_slot->host, &ip, rest_dns_cb, arg);
        if (dnsErr == ERR_OK) {
            start_tcp_connect(p_slot, gen, &ip);
        } else if (dnsErr != ERR_INPROGRESS) {
            (void)finish_req(p_slot, gen, -1, NULL);
        }
    }
}

/* Closes the connection of a request the VM has dropped (the poll callback would, later). */
static void rest_reap_cb(void *arg)
{
    uint32_t gen = 0U;
    RestSlot_t *p_slot = arg_slot(arg, &gen);
    if (p_slot != NULL && !is_current(p_slot, gen)) {
        (void)close_slot_pcb(p_slot, NULL);
    }
}

/* ------------------------------------------------------------------ VM task / protocol task */

void REST_ResetAll(void)
{
    bool any = false;
    for (uint8_t i = 0U; i < REST_MAX_SLOTS; i++) {
        any = any || g_rest_slots[i].inUse || g_rest_slots[i].p_pcb != NULL;
    }
    if (!any) {
        return;   /* also covers boot, before lwIP exists */
    }
    /* Close the connections here, under the core lock, before the slots can be reused. */
    LOCK_TCPIP_CORE();
    for (uint8_t i = 0U; i < REST_MAX_SLOTS; i++) {
        RestSlot_t *p_slot = &g_rest_slots[i];
        (void)close_slot_pcb(p_slot, NULL);
        uint32_t gen = next_gen(p_slot->gen);   /* queued DNS answers become stale */
        memset(p_slot, 0, sizeof(*p_slot));
        p_slot->gen = gen;
    }
    UNLOCK_TCPIP_CORE();
}

static void report(const RestSlot_t *p_slot, bool ready, float *p_outVal, int32_t *p_httpStatus, bool *p_ready)
{
    if (p_outVal != NULL)     { *p_outVal = p_slot->lastVal; }
    if (p_httpStatus != NULL) { *p_httpStatus = p_slot->lastStatus; }
    if (p_ready != NULL)      { *p_ready = ready; }
}

void REST_Exec(uint16_t slotKey, bool isPost, const RestReqParams_t *p_req, bool ethReady,
               float *p_outVal, int32_t *p_httpStatus, bool *p_ready)
{
    if (!ethReady || p_req == NULL || p_req->p_url == NULL || p_req->urlLen == 0U) {
        if (p_outVal != NULL)     { *p_outVal = 0.0f; }
        if (p_httpStatus != NULL) { *p_httpStatus = -2; }
        if (p_ready != NULL)      { *p_ready = false; }
        return;
    }

    RestSlot_t *p_slot = find_or_alloc_slot(slotKey);
    if (p_slot == NULL) {
        if (p_outVal != NULL)     { *p_outVal = 0.0f; }
        if (p_httpStatus != NULL) { *p_httpStatus = -1; }
        if (p_ready != NULL)      { *p_ready = false; }
        return;
    }

    uint32_t nowMs = HAL_GetTick();
    if (!p_slot->active) {
        uint8_t uLen = (p_req->urlLen > REST_MAX_URL_LEN) ? REST_MAX_URL_LEN : p_req->urlLen;
        uint8_t kLen = (p_req->keyLen > REST_MAX_KEY_LEN) ? REST_MAX_KEY_LEN : p_req->keyLen;
        memcpy(p_slot->url, p_req->p_url, uLen);
        p_slot->url[uLen] = '\0';
        if (p_req->p_jsonKey != NULL && kLen > 0U) {
            memcpy(p_slot->jsonKey, p_req->p_jsonKey, kLen);
        }
        p_slot->jsonKey[kLen] = '\0';
        p_slot->gen         = next_gen(p_slot->gen);
        p_slot->localStatus = parse_http_url(p_slot) ? 0 : REST_STS_UNSUPPORTED;
        p_slot->isPost      = isPost;
        p_slot->timeoutMs   = (p_req->timeoutMs >= 100U) ? p_req->timeoutMs : 1000U;
        p_slot->txVal       = p_req->txFloatVal;
        p_slot->startTickMs = nowMs;
        p_slot->active      = true;
        p_slot->startPosted = (p_slot->localStatus != 0) ||
                              (tcpip_try_callback(rest_start_cb, make_arg(p_slot, p_slot->gen)) == ERR_OK);
        report(p_slot, false, p_outVal, p_httpStatus, p_ready);
        return;
    }

    if (p_slot->localStatus != 0) {
        p_slot->lastStatus = p_slot->localStatus;
        p_slot->active     = false;
        report(p_slot, true, p_outVal, p_httpStatus, p_ready);
    } else if (p_slot->doneGen == p_slot->gen) {
        __DMB();
        p_slot->lastStatus = p_slot->resStatus;
        if (p_slot->resValOk) {
            p_slot->lastVal = p_slot->resVal;
        }
        p_slot->active = false;
        report(p_slot, true, p_outVal, p_httpStatus, p_ready);
    } else if ((nowMs - p_slot->startTickMs) >= p_slot->timeoutMs) {
        /* Drop the request: its late callbacks see a stale gen and close its connection. */
        uint32_t oldGen = p_slot->gen;
        p_slot->gen        = next_gen(oldGen);
        p_slot->lastStatus = -1;
        p_slot->active     = false;
        if (p_slot->startPosted) {
            (void)tcpip_try_callback(rest_reap_cb, make_arg(p_slot, oldGen));
        }
        report(p_slot, true, p_outVal, p_httpStatus, p_ready);
    } else {
        if (!p_slot->startPosted) {
            /* The tcpip mailbox was full: retry rather than block the scan. */
            p_slot->startPosted = (tcpip_try_callback(rest_start_cb, make_arg(p_slot, p_slot->gen)) == ERR_OK);
        }
        report(p_slot, false, p_outVal, p_httpStatus, p_ready);
    }
}
