// Lightweight opt-in LwIP UDP SNTP client (RFC 4330, port 123).

#include "sntp_client.h"
#include "net_parse.h"
#include "lwip.h"
#include "lwip/dns.h"
#include "lwip/ip_addr.h"
#include "lwip/pbuf.h"
#include "lwip/tcpip.h"
#include "lwip/udp.h"
#include <string.h>

extern struct netif gnetif;

#define SNTP_PORT                123U
#define SNTP_PACKET_BYTES        NETP_SNTP_PACKET_BYTES
#define SNTP_SYNC_INTERVAL_MS    3600000U /* 1 hour */
#define SNTP_RETRY_INTERVAL_MS   30000U   /* 30 s retry on failure */
#define SNTP_RTC_RETRY_MS        5000U    /* reply was good but the RTC write failed */
#define SNTP_PORT_TRIES          4U

static bool            g_sntp_enabled     = false;
static char            g_sntp_host[32]    = "pool.ntp.org";
static SntpSetRtcFn_t  g_sntp_setRtcFn    = NULL;
static volatile bool   g_sntp_syncDone    = false;
static volatile bool   g_sntp_inFlight    = false;
static volatile bool   g_sntp_retrySoon   = false;
static uint32_t        g_sntp_nextPollMs  = 0U;

/* tcpip thread only. A reply counts only while a request is outstanding, from the server we
 * asked, to the port we sent from, echoing the random transmit timestamp we sent. */
static struct udp_pcb *g_sntp_pcb         = NULL;
static bool            g_sntp_pending     = false;
static ip_addr_t       g_sntp_serverIp;
static uint8_t         g_sntp_nonce[8];

static void sntp_drop_pcb(void)
{
    if (g_sntp_pcb != NULL) {
        udp_remove(g_sntp_pcb);
        g_sntp_pcb = NULL;
    }
    g_sntp_pending = false;
}

static void sntp_udp_recv(void *arg, struct udp_pcb *pcb, struct pbuf *p,
                          const ip_addr_t *addr, u16_t port)
{
    (void)arg;
    if (p == NULL) {
        return;
    }
    int64_t unixSec = 0;
    bool ok = g_sntp_pending && pcb == g_sntp_pcb && addr != NULL &&
              ip_addr_cmp(addr, &g_sntp_serverIp) && port == SNTP_PORT &&
              p->tot_len >= SNTP_PACKET_BYTES;
    if (ok) {
        uint8_t buf[SNTP_PACKET_BYTES];
        pbuf_copy_partial(p, buf, SNTP_PACKET_BYTES, 0U);
        ok = NETP_SntpCheckReply(buf, g_sntp_nonce, &unixSec);
    }
    pbuf_free(p);
    if (!ok) {
        return;   /* not our answer: keep waiting for it */
    }
    sntp_drop_pcb();
    if (g_sntp_setRtcFn != NULL && !g_sntp_setRtcFn(unixSec)) {
        g_sntp_syncDone  = false;
        g_sntp_retrySoon = true;   /* e.g. HAL busy: try again in seconds, not in an hour */
    } else {
        g_sntp_syncDone = true;
    }
    g_sntp_inFlight = false;
}

/* A fresh pcb on a random local port for every request, so a spoofer has to guess the port as
 * well as the 64-bit nonce. */
static bool sntp_open_pcb(void)
{
    sntp_drop_pcb();
    g_sntp_pcb = udp_new();
    if (g_sntp_pcb == NULL) {
        return false;
    }
    err_t err = ERR_USE;
    for (uint8_t i = 0U; i < SNTP_PORT_TRIES && err != ERR_OK; i++) {
        u16_t port = (u16_t)(0xC000U | ((uint32_t)LWIP_RAND() & 0x3FFFU));
        err = udp_bind(g_sntp_pcb, IP_ADDR_ANY, port);
    }
    if (err != ERR_OK && udp_bind(g_sntp_pcb, IP_ADDR_ANY, 0U) != ERR_OK) {
        sntp_drop_pcb();
        return false;
    }
    udp_recv(g_sntp_pcb, sntp_udp_recv, NULL);
    return true;
}

static void sntp_send_request_to_ip(const ip_addr_t *ipaddr)
{
    if (ipaddr == NULL || ip_addr_isany(ipaddr) || !sntp_open_pcb()) {
        g_sntp_inFlight = false;
        return;
    }
    if (udp_connect(g_sntp_pcb, ipaddr, SNTP_PORT) != ERR_OK) {
        sntp_drop_pcb();
        g_sntp_inFlight = false;
        return;
    }

    struct pbuf *p = pbuf_alloc(PBUF_TRANSPORT, SNTP_PACKET_BYTES, PBUF_RAM);
    if (p == NULL) {
        sntp_drop_pcb();
        g_sntp_inFlight = false;
        return;
    }
    uint8_t *payload = (uint8_t *)p->payload;
    memset(payload, 0, SNTP_PACKET_BYTES);
    payload[0] = 0x23U; /* LI=0, VN=4, Mode=3 (Client) */
    for (uint8_t i = 0U; i < sizeof(g_sntp_nonce); i += 4U) {
        uint32_t r = (uint32_t)LWIP_RAND();
        memcpy(&g_sntp_nonce[i], &r, 4U);
    }
    memcpy(&payload[40], g_sntp_nonce, sizeof(g_sntp_nonce));   /* transmit timestamp */
    ip_addr_copy(g_sntp_serverIp, *ipaddr);
    g_sntp_pending = true;
    if (udp_send(g_sntp_pcb, p) != ERR_OK) {
        sntp_drop_pcb();
        g_sntp_inFlight = false;
    }
    pbuf_free(p);
}

static void sntp_dns_found_cb(const char *name, const ip_addr_t *ipaddr, void *arg)
{
    (void)name;
    (void)arg;
    if (ipaddr != NULL) {
        sntp_send_request_to_ip(ipaddr);
    } else {
        g_sntp_inFlight = false;
    }
}

static void sntp_start_sync_cb(void *arg)
{
    (void)arg;
    sntp_drop_pcb();   /* an unanswered older request is abandoned */
    if (!g_sntp_enabled || g_sntp_host[0] == '\0') {
        g_sntp_inFlight = false;
        return;
    }
    if (!netif_is_up(&gnetif) || !netif_is_link_up(&gnetif) ||
        ip4_addr_isany_val(*netif_ip4_addr(&gnetif))) {
        g_sntp_inFlight = false;
        return;
    }

    ip_addr_t resolved;
    err_t err = dns_gethostbyname(g_sntp_host, &resolved, sntp_dns_found_cb, NULL);
    if (err == ERR_OK) {
        sntp_send_request_to_ip(&resolved);
    } else if (err != ERR_INPROGRESS) {
        g_sntp_inFlight = false;
    }
}

void SNTP_Client_Configure(bool enabled, const char *p_serverHost, SntpSetRtcFn_t setRtcFn)
{
    g_sntp_enabled  = enabled;
    g_sntp_setRtcFn = setRtcFn;
    if (p_serverHost != NULL && p_serverHost[0] != '\0') {
        strncpy(g_sntp_host, p_serverHost, sizeof(g_sntp_host) - 1U);
        g_sntp_host[sizeof(g_sntp_host) - 1U] = '\0';
    } else {
        strncpy(g_sntp_host, "pool.ntp.org", sizeof(g_sntp_host) - 1U);
        g_sntp_host[sizeof(g_sntp_host) - 1U] = '\0';
    }
    g_sntp_syncDone   = false;
    g_sntp_nextPollMs = 0U;
}

void SNTP_Client_RequestSyncNow(void)
{
    g_sntp_nextPollMs = 0U;
}

void SNTP_Client_Poll(uint32_t nowMs)
{
    if (!g_sntp_enabled) {
        return;
    }
    if (g_sntp_retrySoon) {
        g_sntp_retrySoon  = false;
        g_sntp_nextPollMs = nowMs + SNTP_RTC_RETRY_MS;
        return;
    }
    if (g_sntp_nextPollMs != 0U && (int32_t)(nowMs - g_sntp_nextPollMs) < 0) {
        return;
    }
    /* A request still in flight here was never answered; the next one replaces it. */
    if (tcpip_try_callback(sntp_start_sync_cb, NULL) != ERR_OK) {
        g_sntp_nextPollMs = nowMs + 1000U;   /* mailbox full: retry soon without blocking */
        return;
    }
    g_sntp_inFlight   = true;
    g_sntp_nextPollMs = nowMs + (g_sntp_syncDone ? SNTP_SYNC_INTERVAL_MS : SNTP_RETRY_INTERVAL_MS);
}
