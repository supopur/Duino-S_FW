/**
 * Ethernet link watchdog: recovers a link that is "up" but does not carry traffic both ways.
 *
 * On this board the PHY pairs are wired with a polarity swap, so after link-up the DP83848 has to
 * detect and correct polarity. Sometimes it locks up wrong: the link LED is on, but frames don't
 * get through in one direction. Only a PHY reset (or a cable re-plug) gets it out of that state.
 *
 * The watchdog decides when the link is proven to work both ways: an ARP reply addressed to us
 * (an answer to our own ARP probe of the gateway) or a DHCP reply. A received unicast frame alone
 * is not proof, since a peer with a stale ARP entry can still reach us while our transmit side is
 * broken. With no gateway configured there is nobody to probe, so any unicast frame counts.
 *
 * Two failure modes are told apart:
 *  - nothing at all received since link-up: our receiver is dead (any real LAN carries ARP/mDNS
 *    broadcasts within seconds). Reset the PHY after ETH_WD_FIRST_DEADLINE_MS, the first
 *    ETH_WD_RXDEAD_FAST times in a row; after that the deadline doubles (capped), because a
 *    receiver that stays dead through that many resets has another cause (switch port shut by
 *    flap protection, cable) and resetting every few seconds only adds link flaps.
 *  - frames arrive but no reply to our probes: our transmit side may be dead, or the gateway may
 *    simply be switched off. Reset with a doubling back-off (capped), so a missing gateway costs
 *    a short outage every ETH_WD_MAX_DEADLINE_MS instead of making the PLC unreachable.
 *
 * A PHY can also get stuck reporting no link at all while the cable is plugged in. A link that
 * stays down for ETH_WD_DOWN_RESET_MS gets a PHY reset, repeated at that interval; with the cable
 * really unplugged that costs nothing.
 *
 * Pure logic, no HAL: the link thread feeds it the link state, time and frame counters, and
 * performs the returned action. Host tests: tests/host/test_eth_link_wd.c.
 */
#ifndef ETH_LINK_WD_H
#define ETH_LINK_WD_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define ETH_WD_FIRST_DEADLINE_MS   3000U   /* PHY reset when unproven this long after link-up */
#define ETH_WD_MAX_DEADLINE_MS    30000U   /* RX-alive failures: deadline doubles up to this */
#define ETH_WD_REPLUG_MS          10000U   /* link down longer than this after our reset = re-plug */
#define ETH_WD_DOWN_RESET_MS      10000U   /* link down this long: reset the PHY (and again after) */
#define ETH_WD_RXDEAD_FAST           20U   /* receiver-dead resets in a row before backing off */

typedef enum {
    ETH_WD_ACT_NONE      = 0,
    ETH_WD_ACT_ARP_PROBE = 1,   /* ARP-request the gateway (or gratuitous ARP without one) */
    ETH_WD_ACT_RESET_PHY = 2    /* stop the MAC, pulse the PHY reset, restart auto-negotiation */
} EthWdAction_t;

/* Frame classification flags (EthLinkWd_ClassifyFrame). */
#define ETH_WD_FRAME_UNICAST   0x01U  /* destination is a unicast MAC (the MAC filter makes it ours) */
#define ETH_WD_FRAME_TX_PROOF  0x02U  /* unicast ARP reply or DHCP reply: our transmit side works */

typedef struct {
    /* state */
    bool     linkUp;
    bool     proven;           /* two-way traffic seen since this link-up */
    bool     resetPending;     /* we reset the PHY; the next link-down is ours */
    uint8_t  probes;           /* ARP probes sent since link-up */
    uint8_t  attempt;          /* RX-alive PHY resets since the link was last proven/re-plugged */
    uint8_t  rxDeadStreak;     /* receiver-dead PHY resets since then */
    uint32_t linkUpMs;
    uint32_t linkDownMs;       /* start of the current link-down period */
    uint32_t lastDownResetMs;  /* last PHY reset issued while the link was down */
    bool     downSeen;         /* linkDownMs is valid (set on the first down poll) */
    uint32_t nextProbeMs;      /* elapsed-since-link-up of the next probe */
    uint32_t rxAtLinkUp;
    uint32_t proofAtLinkUp;
    uint32_t unicastAtLinkUp;
    /* statistics (read over SWD / diagnostics) */
    uint32_t totalResets;
    uint32_t rxDeadResets;     /* resets with nothing received at all (receiver dead) */
    uint32_t downResets;       /* resets while the link stayed down */
    uint32_t totalLinkUps;
    uint32_t lastProvenAfterMs; /* link-up to proof time of the last proven link */
} EthLinkWd_t;

void EthLinkWd_Init(EthLinkWd_t *p_wd);

/**
 * Call periodically (the link thread runs every 100 ms).
 * @param nowMs       monotonic milliseconds (wraps safely)
 * @param linkUp      netif link state after this cycle's PHY poll
 * @param rxFrames    running count of all received frames
 * @param proofRx     running count of ETH_WD_FRAME_TX_PROOF frames
 * @param unicastRx   running count of ETH_WD_FRAME_UNICAST frames
 * @param haveGateway a gateway is configured (else unicast counts as proof)
 */
EthWdAction_t EthLinkWd_Step(EthLinkWd_t *p_wd, uint32_t nowMs, bool linkUp, uint32_t rxFrames,
                             uint32_t proofRx, uint32_t unicastRx, bool haveGateway);

/** Classifies one received Ethernet frame (starting at the destination MAC). */
uint8_t EthLinkWd_ClassifyFrame(const uint8_t *p_frame, size_t len);

#ifdef __cplusplus
}
#endif

#endif /* ETH_LINK_WD_H */
