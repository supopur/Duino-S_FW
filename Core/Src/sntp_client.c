// Lightweight opt-in LwIP UDP SNTP client (RFC 4330, port 123).

#include "sntp_client.h"
#include "lwip.h"
#include "lwip/dns.h"
#include "lwip/ip_addr.h"
#include "lwip/pbuf.h"
#include "lwip/tcpip.h"
#include "lwip/udp.h"
#include <string.h>

extern struct netif gnetif;

#define SNTP_PORT                123U
#define SNTP_PACKET_BYTES        48U
#define SNTP_UNIX_EPOCH_DELTA    2208988800ULL
#define SNTP_SYNC_INTERVAL_MS    3600000U /* 1 hour */
#define SNTP_RETRY_INTERVAL_MS   30000U   /* 30 s retry on failure */

static bool            g_sntp_enabled     = false;
static char            g_sntp_host[32]    = "pool.ntp.org";
static SntpSetRtcFn_t  g_sntp_setRtcFn    = NULL;
static struct udp_pcb *g_sntp_pcb         = NULL;
static volatile bool   g_sntp_syncDone    = false;
static volatile bool   g_sntp_inFlight    = false;
static uint32_t        g_sntp_nextPollMs  = 0U;

static void sntp_udp_recv(void *arg, struct udp_pcb *pcb, struct pbuf *p,
                          const ip_addr_t *addr, u16_t port)
{
    (void)arg;
    (void)pcb;
    (void)addr;
    (void)port;
    if (p != NULL) {
        if (p->tot_len >= SNTP_PACKET_BYTES) {
            uint8_t buf[SNTP_PACKET_BYTES];
            pbuf_copy_partial(p, buf, SNTP_PACKET_BYTES, 0U);
            uint8_t mode = buf[0] & 0x07U;
            uint8_t stratum = buf[1];
            if ((mode == 4U || mode == 5U) && stratum > 0U && stratum < 16U) {
                uint32_t ntpSec = ((uint32_t)buf[40] << 24) |
                                  ((uint32_t)buf[41] << 16) |
                                  ((uint32_t)buf[42] << 8)  |
                                  ((uint32_t)buf[43]);
                if ((uint64_t)ntpSec > SNTP_UNIX_EPOCH_DELTA) {
                    int64_t unixSec = (int64_t)((uint64_t)ntpSec - SNTP_UNIX_EPOCH_DELTA);
                    if (g_sntp_setRtcFn != NULL) {
                        g_sntp_setRtcFn(unixSec);
                    }
                    g_sntp_syncDone = true;
                }
            }
        }
        pbuf_free(p);
    }
    g_sntp_inFlight = false;
}

static void sntp_send_request_to_ip(const ip_addr_t *ipaddr)
{
    if (ipaddr == NULL || ip_addr_isany(ipaddr)) {
        g_sntp_inFlight = false;
        return;
    }
    if (g_sntp_pcb == NULL) {
        g_sntp_pcb = udp_new();
        if (g_sntp_pcb == NULL) {
            g_sntp_inFlight = false;
            return;
        }
        udp_recv(g_sntp_pcb, sntp_udp_recv, NULL);
    }

    struct pbuf *p = pbuf_alloc(PBUF_TRANSPORT, SNTP_PACKET_BYTES, PBUF_RAM);
    if (p == NULL) {
        g_sntp_inFlight = false;
        return;
    }
    uint8_t *payload = (uint8_t *)p->payload;
    memset(payload, 0, SNTP_PACKET_BYTES);
    payload[0] = 0x23U; /* LI=0, VN=4, Mode=3 (Client) */
    if (udp_sendto(g_sntp_pcb, p, ipaddr, SNTP_PORT) != ERR_OK) {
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
    if (g_sntp_nextPollMs != 0U && (int32_t)(nowMs - g_sntp_nextPollMs) < 0) {
        return;
    }
    if (g_sntp_inFlight) {
        /* Timeout stuck request after 10s */
        g_sntp_inFlight = false;
    }
    g_sntp_inFlight   = true;
    g_sntp_nextPollMs = nowMs + (g_sntp_syncDone ? SNTP_SYNC_INTERVAL_MS : SNTP_RETRY_INTERVAL_MS);
    tcpip_callback(sntp_start_sync_cb, NULL);
}
