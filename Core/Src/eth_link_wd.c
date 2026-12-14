/* Ethernet link watchdog, see eth_link_wd.h. */

#include "eth_link_wd.h"
#include <string.h>

/* Probe the gateway 150 ms and 500 ms after link-up, then every second until proven. */
#define ETH_WD_PROBE1_MS       150U
#define ETH_WD_PROBE2_MS       500U
#define ETH_WD_PROBE_EVERY_MS 1000U

void EthLinkWd_Init(EthLinkWd_t *p_wd)
{
    memset(p_wd, 0, sizeof(*p_wd));
}

static uint32_t rxdead_deadline_ms(uint8_t streak)
{
    if (streak < ETH_WD_RXDEAD_FAST) {
        return ETH_WD_FIRST_DEADLINE_MS;
    }
    uint32_t d = ETH_WD_FIRST_DEADLINE_MS;
    uint8_t shift = (uint8_t)(streak - ETH_WD_RXDEAD_FAST + 1U);
    for (uint8_t i = 0U; i < shift && d < ETH_WD_MAX_DEADLINE_MS; i++) {
        d *= 2U;
    }
    return (d < ETH_WD_MAX_DEADLINE_MS) ? d : ETH_WD_MAX_DEADLINE_MS;
}

static uint32_t rxalive_deadline_ms(uint8_t attempt)
{
    if (attempt + 1U >= ETH_WD_RXALIVE_MAX_ATTEMPTS) {
        return ETH_WD_RXALIVE_MAX_DEADLINE_MS;
    }
    uint32_t d = ETH_WD_FIRST_DEADLINE_MS;
    for (uint8_t i = 0U; i < attempt && d < ETH_WD_RXALIVE_MAX_DEADLINE_MS; i++) {
        d *= 2U;
    }
    return (d < ETH_WD_RXALIVE_MAX_DEADLINE_MS) ? d : ETH_WD_RXALIVE_MAX_DEADLINE_MS;
}

EthWdAction_t EthLinkWd_Step(EthLinkWd_t *p_wd, uint32_t nowMs, bool linkUp, uint32_t rxFrames,
                             uint32_t proofRx, uint32_t unicastRx, bool haveGateway)
{
    if (!linkUp) {
        if (p_wd->linkUp || !p_wd->downSeen) {
            if (p_wd->linkUp && !p_wd->resetPending) {
                p_wd->attempt      = 0U;     /* cable pulled: the next plug-in starts fresh */
                p_wd->rxDeadStreak = 0U;
            }
            p_wd->linkUp          = false;
            p_wd->downSeen        = true;
            p_wd->linkDownMs      = nowMs;
            p_wd->lastDownResetMs = nowMs;
        }
        if ((uint32_t)(nowMs - p_wd->lastDownResetMs) >= ETH_WD_DOWN_RESET_MS) {
            p_wd->lastDownResetMs = nowMs;   /* PHY stuck without link, or no cable: kick it */
            p_wd->resetPending    = true;
            p_wd->downResets++;
            p_wd->totalResets++;
            return ETH_WD_ACT_RESET_PHY;
        }
        return ETH_WD_ACT_NONE;
    }

    if (!p_wd->linkUp) {
        p_wd->linkUp = true;
        p_wd->totalLinkUps++;
        if (p_wd->resetPending && (uint32_t)(nowMs - p_wd->linkDownMs) > ETH_WD_REPLUG_MS) {
            p_wd->attempt      = 0U;         /* down for long after our reset: treat as a re-plug */
            p_wd->rxDeadStreak = 0U;
        }
        p_wd->resetPending    = false;
        p_wd->proven          = false;
        p_wd->rxSeen          = false;
        p_wd->probes          = 0U;
        p_wd->nextProbeMs     = nowMs + ETH_WD_PROBE1_MS;
        p_wd->linkUpMs        = nowMs;
        p_wd->rxAtLinkUp      = rxFrames;
        p_wd->proofAtLinkUp   = proofRx;
        p_wd->unicastAtLinkUp = unicastRx;
        return ETH_WD_ACT_NONE;
    }

    if (p_wd->proven) {
        return ETH_WD_ACT_NONE;
    }

    uint32_t elapsed = nowMs - p_wd->linkUpMs;
    if (proofRx != p_wd->proofAtLinkUp || (!haveGateway && unicastRx != p_wd->unicastAtLinkUp)) {
        p_wd->proven            = true;
        p_wd->attempt           = 0U;
        p_wd->rxDeadStreak      = 0U;
        p_wd->lastProvenAfterMs = elapsed;
        return ETH_WD_ACT_NONE;
    }

    if (rxFrames != p_wd->rxAtLinkUp) {
        p_wd->rxSeen       = true;
        p_wd->rxDeadStreak = 0U;             /* receiver is alive; clear any prior dead streak */
    }

    bool rxDead = !p_wd->rxSeen;
    bool shouldReset = false;
    if (rxDead) {
        shouldReset = (elapsed >= rxdead_deadline_ms(p_wd->rxDeadStreak));
    } else if (p_wd->attempt < ETH_WD_RXALIVE_MAX_ATTEMPTS) {
        shouldReset = (elapsed >= rxalive_deadline_ms(p_wd->attempt));
    }

    if (shouldReset) {
        if (rxDead) {
            p_wd->rxDeadResets++;
            if (p_wd->rxDeadStreak < 255U) {
                p_wd->rxDeadStreak++;
            }
        } else if (p_wd->attempt < 255U) {
            p_wd->attempt++;
        }
        p_wd->resetPending = true;
        p_wd->totalResets++;
        /* The PHY reset drops the link; until the thread sees that, don't fire again. */
        p_wd->rxSeen      = false;
        p_wd->rxAtLinkUp  = rxFrames;
        p_wd->linkUpMs    = nowMs;
        p_wd->probes      = 0U;
        p_wd->nextProbeMs = nowMs + ETH_WD_PROBE1_MS;
        return ETH_WD_ACT_RESET_PHY;
    }

    if ((int32_t)(nowMs - p_wd->nextProbeMs) >= 0) {
        if (p_wd->probes < 255U) {
            p_wd->probes++;
        }
        p_wd->nextProbeMs = (p_wd->probes == 1U) ? (p_wd->linkUpMs + ETH_WD_PROBE2_MS)
                                                 : (nowMs + ETH_WD_PROBE_EVERY_MS);
        return ETH_WD_ACT_ARP_PROBE;
    }
    return ETH_WD_ACT_NONE;
}

uint8_t EthLinkWd_ClassifyFrame(const uint8_t *p_frame, size_t len)
{
    if (p_frame == NULL || len < 14U || (p_frame[0] & 0x01U) != 0U) {
        return 0U;                                   /* runt, broadcast or multicast */
    }
    uint8_t  flags     = ETH_WD_FRAME_UNICAST;
    uint16_t etherType = (uint16_t)(((uint16_t)p_frame[12] << 8) | p_frame[13]);

    if (etherType == 0x0806U) {                      /* ARP: opcode at 20..21, 2 = reply */
        if (len >= 22U && p_frame[20] == 0x00U && p_frame[21] == 0x02U) {
            flags |= ETH_WD_FRAME_TX_PROOF;
        }
    } else if (etherType == 0x0800U && len >= 34U) { /* IPv4 */
        size_t ihl = (size_t)(p_frame[14] & 0x0FU) * 4U;
        size_t udp = 14U + ihl;
        if (ihl >= 20U && p_frame[23] == 17U && len >= udp + 4U &&
            p_frame[udp + 2U] == 0x00U && p_frame[udp + 3U] == 68U) {   /* UDP to bootpc */
            flags |= ETH_WD_FRAME_TX_PROOF;
        }
    }
    return flags;
}
