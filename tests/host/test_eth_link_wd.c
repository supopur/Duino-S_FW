/* Host tests for the Ethernet link watchdog (Core/Src/eth_link_wd.c). */
#include "eth_link_wd.h"
#include "test.h"
#include <string.h>

/* ------------------------------------------------------------------ helpers */

typedef struct {
    EthLinkWd_t wd;
    uint32_t    now;
    bool        link;
    bool        gw;
    bool        chatter;        /* LAN broadcasts reach us (our receiver works) */
    uint32_t    rx;
    uint32_t    proof;
    uint32_t    unicast;
    int         probes;
    int         resets;
    uint32_t    lastResetAt;
} Sim_t;

static void sim_init(Sim_t *s, uint32_t start)
{
    memset(s, 0, sizeof(*s));
    EthLinkWd_Init(&s->wd);
    s->now = start;
    s->gw  = true;
}

/* Advance time in 100 ms link-thread ticks, counting actions. */
static void sim_run(Sim_t *s, uint32_t ms)
{
    for (uint32_t t = 0; t < ms; t += 100U) {
        s->now += 100U;
        if (s->link && s->chatter) { s->rx++; }
        EthWdAction_t a = EthLinkWd_Step(&s->wd, s->now, s->link, s->rx, s->proof, s->unicast, s->gw);
        if (a == ETH_WD_ACT_ARP_PROBE) { s->probes++; }
        if (a == ETH_WD_ACT_RESET_PHY) { s->resets++; s->lastResetAt = s->now; s->link = false; }
    }
}

/* Run until the watchdog resets the PHY (fails the test after maxMs instead of hanging). */
static bool sim_until_reset_ms(Sim_t *s, uint32_t maxMs)
{
    int r = s->resets;
    for (uint32_t t = 0; t < maxMs && s->resets == r; t += 100U) { sim_run(s, 100); }
    CHECK(s->resets != r);
    return s->resets != r;
}

static bool sim_until_reset(Sim_t *s)
{
    return sim_until_reset_ms(s, 120000U);
}

/* ------------------------------------------------------------------ state machine */

static void test_proven_link_never_resets(void)
{
    Sim_t s; sim_init(&s, 1000);
    s.link = true;
    sim_run(&s, 300);           /* link-up seen, first probe at 150 ms */
    CHECK_EQ(s.probes, 1);
    s.proof++; s.rx++;          /* gateway answered the ARP */
    sim_run(&s, 120000);
    CHECK_EQ(s.resets, 0);
    CHECK(s.wd.proven);
    CHECK_EQ(s.probes, 1);      /* no more probing once proven */
}

static void test_probe_schedule_then_reset_at_3s(void)
{
    Sim_t s; sim_init(&s, 0);
    s.link = true;
    sim_run(&s, 100);           /* link-up registered at t=100 */
    uint32_t up = s.now;
    int probesAt[8]; int n = 0;
    while (s.resets == 0 && s.now - up < 10000U) {
        int before = s.probes;
        sim_run(&s, 100);
        if (s.probes != before && n < 8) { probesAt[n++] = (int)(s.now - up); }
    }
    CHECK_EQ(s.resets, 1);
    CHECK_EQ(s.lastResetAt - up, ETH_WD_FIRST_DEADLINE_MS);
    CHECK_EQ(n, 4);             /* 200 (first tick >= 150), 500, 1500, 2500 */
    CHECK_EQ(probesAt[0], 200);
    CHECK_EQ(probesAt[1], 500);
    CHECK_EQ(probesAt[2], 1500);
    CHECK_EQ(probesAt[3], 2500);
}

/* RX-alive with unanswered probes: doubles 3..48 s, one rare 10 min retry, then stops. */
static void test_rx_alive_backoff_and_stop(void)
{
    Sim_t s; sim_init(&s, 0);
    s.chatter = true;           /* frames arrive, our probes go unanswered */
    const uint32_t expect[] = { 3000, 6000, 12000, 24000, 48000, 600000 };
    for (unsigned i = 0; i < sizeof(expect) / sizeof(expect[0]); i++) {
        s.link = true;          /* PHY relinks right after each reset */
        sim_run(&s, 100);
        uint32_t up = s.now;
        (void)sim_until_reset_ms(&s, expect[i] + 5000U);
        CHECK_EQ(s.lastResetAt - up, expect[i]);
        sim_run(&s, 2000);      /* link down for 2 s while the PHY renegotiates */
    }
    CHECK_EQ(s.wd.totalResets, ETH_WD_RXALIVE_MAX_ATTEMPTS);
    CHECK_EQ(s.wd.attempt, ETH_WD_RXALIVE_MAX_ATTEMPTS);

    /* Stopped: stays silent (no resets) for an hour even though probes are still unanswered. */
    s.link = true;
    sim_run(&s, 3600000U);
    CHECK_EQ(s.resets, (int)ETH_WD_RXALIVE_MAX_ATTEMPTS);
}

static void test_success_after_resets_clears_backoff(void)
{
    Sim_t s; sim_init(&s, 0);
    s.chatter = true;           /* frames arrive, our probes go unanswered */
    for (int i = 0; i < 3; i++) {   /* three failed link-ups */
        s.link = true; sim_run(&s, 100);
        (void)sim_until_reset(&s);
        sim_run(&s, 1000);
    }
    CHECK_EQ(s.wd.attempt, 3);
    s.link = true; sim_run(&s, 600);
    s.proof++; sim_run(&s, 100);
    CHECK(s.wd.proven);
    CHECK_EQ(s.wd.attempt, 0);
    CHECK_EQ(s.wd.lastProvenAfterMs, 600);
    /* a later cable re-plug that stays broken starts again at 3 s */
    s.link = false; sim_run(&s, 500);
    s.link = true;  sim_run(&s, 100);
    uint32_t up = s.now;
    (void)sim_until_reset(&s);
    CHECK_EQ(s.lastResetAt - up, 3000);
}

static void test_cable_pull_resets_backoff(void)
{
    Sim_t s; sim_init(&s, 0);
    s.chatter = true;           /* frames arrive, our probes go unanswered */
    for (int i = 0; i < 3; i++) {
        s.link = true; sim_run(&s, 100);
        (void)sim_until_reset(&s);
        sim_run(&s, 1000);
    }
    /* link comes up after our reset, then the user pulls the cable */
    s.link = true;  sim_run(&s, 1000);
    s.link = false; sim_run(&s, 1000);
    CHECK_EQ(s.wd.attempt, 0);
    s.link = true; sim_run(&s, 100);
    uint32_t up = s.now;
    (void)sim_until_reset(&s);
    CHECK_EQ(s.lastResetAt - up, 3000);
}

static void test_long_outage_after_reset_counts_as_replug(void)
{
    Sim_t s; sim_init(&s, 0);
    s.chatter = true;           /* frames arrive, our probes go unanswered */
    for (int i = 0; i < 2; i++) {
        s.link = true; sim_run(&s, 100);
        (void)sim_until_reset(&s);
        sim_run(&s, 1000);
    }
    CHECK_EQ(s.wd.attempt, 2);
    s.link = true; sim_run(&s, 100);
    (void)sim_until_reset(&s);
    sim_run(&s, ETH_WD_REPLUG_MS + 1000);   /* our reset, then link stays down (cable out) */
    s.link = true; sim_run(&s, 100);
    CHECK_EQ(s.wd.attempt, 0);
}

static void test_unicast_is_proof_only_without_gateway(void)
{
    Sim_t s; sim_init(&s, 0);
    s.link = true; sim_run(&s, 100);
    s.unicast += 5; s.rx += 5;  /* stale-ARP peer pinging us: not proof */
    sim_run(&s, 3000);
    CHECK_EQ(s.resets, 1);

    Sim_t g; sim_init(&g, 0);
    g.gw = false;
    g.link = true; sim_run(&g, 100);
    g.unicast++; g.rx++;        /* nobody to probe: any unicast proves the link */
    sim_run(&g, 60000);
    CHECK_EQ(g.resets, 0);
    CHECK(g.wd.proven);
}

/* Receiver dead (nothing at all arrives): reset every 3 s for the first ETH_WD_RXDEAD_FAST tries,
 * then back off 6/12/24/30/30 s; proof clears the streak. */
static void test_rx_dead_fast_then_backoff(void)
{
    uint32_t expect[ETH_WD_RXDEAD_FAST + 5];
    for (unsigned i = 0; i < ETH_WD_RXDEAD_FAST; i++) { expect[i] = ETH_WD_FIRST_DEADLINE_MS; }
    static const uint32_t tail[5] = {6000, 12000, 24000, 30000, 30000};
    memcpy(&expect[ETH_WD_RXDEAD_FAST], tail, sizeof(tail));
    Sim_t s; sim_init(&s, 0);
    for (unsigned i = 0; i < sizeof(expect) / sizeof(expect[0]); i++) {
        s.link = true; sim_run(&s, 100);
        uint32_t up = s.now; (void)sim_until_reset(&s);
        CHECK_EQ(s.lastResetAt - up, expect[i]);
        sim_run(&s, 2500);
    }
    CHECK_EQ(s.wd.rxDeadResets, ETH_WD_RXDEAD_FAST + 5);
    CHECK_EQ(s.wd.attempt, 0);
    s.link = true; sim_run(&s, 100);
    s.proof++; sim_run(&s, 200);
    CHECK(s.wd.proven);
    CHECK_EQ(s.wd.rxDeadStreak, 0);
    s.link = false; sim_run(&s, 2000);       /* cable pulled briefly, then dead again: fast */
    s.link = true; sim_run(&s, 100);
    uint32_t up = s.now; (void)sim_until_reset(&s);
    CHECK_EQ(s.lastResetAt - up, ETH_WD_FIRST_DEADLINE_MS);
}

/* Gateway absent on an idle LAN: backs off to max 1 reset per 10 min, then stops. */
static void test_dead_gateway_outage_share_is_small(void)
{
    Sim_t s; sim_init(&s, 0);
    s.chatter = true;
    uint32_t downMs = 0, t0 = s.now;
    int resetsMin10to20 = 0, resetsMin20to40 = 0;
    s.link = true;
    for (int i = 0; i < 24000; i++) {          /* 40 minutes */
        bool wasLink = s.link;
        int prevResets = s.resets;
        sim_run(&s, 100);
        if (!wasLink) { downMs += 100U; }
        if (s.resets != prevResets) {
            uint32_t elapsed = s.now - t0;
            if (elapsed > 600000U && elapsed <= 1200000U) { resetsMin10to20++; }
            if (elapsed > 1200000U) { resetsMin20to40++; }
        }
        if (!s.link && (s.now - s.lastResetAt) >= 2500U) { s.link = true; }  /* relink 2.5 s */
    }
    double share = (double)downMs / (double)(s.now - t0);
    printf("    dead gateway: %d PHY resets in 40 min, link down %.2f%% of the time\n", s.resets, share * 100.0);
    CHECK_EQ(s.resets, (int)ETH_WD_RXALIVE_MAX_ATTEMPTS);
    CHECK(resetsMin10to20 <= 1);               /* at most 1 reset per 10 min once backed off */
    CHECK_EQ(resetsMin20to40, 0);              /* stopped completely after ~15 min */
    CHECK(share < 0.01);
}

/* Absent gateway stops resets; when the gateway later comes back, probes prove the link. */
static void test_absent_gateway_stops_then_gateway_returns(void)
{
    Sim_t s; sim_init(&s, 0);
    s.chatter = true;
    s.link = true;
    for (int i = 0; i < 18000; i++) {          /* 30 minutes with absent gateway */
        sim_run(&s, 100);
        if (!s.link && (s.now - s.lastResetAt) >= 2000U) { s.link = true; }
    }
    CHECK_EQ(s.resets, (int)ETH_WD_RXALIVE_MAX_ATTEMPTS);
    CHECK_EQ(s.wd.attempt, ETH_WD_RXALIVE_MAX_ATTEMPTS);
    CHECK(!s.wd.proven);

    /* Gateway comes online: watchdog is still probing and proves TX on the reply. */
    int probesBefore = s.probes;
    sim_run(&s, 1500);
    CHECK(s.probes > probesBefore);
    s.proof++; s.rx++;
    sim_run(&s, 100);
    CHECK(s.wd.proven);
    CHECK_EQ(s.wd.attempt, 0);
    sim_run(&s, 60000);
    CHECK_EQ(s.resets, (int)ETH_WD_RXALIVE_MAX_ATTEMPTS);
}

/* After stopping on an absent gateway, a cable replug resets back-off to fresh 3 s recovery. */
static void test_cable_replug_resets_backoff_after_stop(void)
{
    Sim_t s; sim_init(&s, 0);
    s.chatter = true;
    s.link = true;
    for (int i = 0; i < 18000; i++) {          /* exhaust all RX-alive reset attempts */
        sim_run(&s, 100);
        if (!s.link && (s.now - s.lastResetAt) >= 2000U) { s.link = true; }
    }
    CHECK_EQ(s.wd.attempt, ETH_WD_RXALIVE_MAX_ATTEMPTS);
    int resetsBefore = s.resets;

    /* Unplug cable and plug into a different port/LAN: back-off resets to 0. */
    s.link = false;
    sim_run(&s, 1000);
    CHECK_EQ(s.wd.attempt, 0);
    s.link = true;
    sim_run(&s, 100);
    uint32_t up = s.now;
    (void)sim_until_reset(&s);
    CHECK_EQ(s.resets, resetsBefore + 1);
    CHECK_EQ(s.lastResetAt - up, ETH_WD_FIRST_DEADLINE_MS);
}

/* Stopped RX-alive state survives 32-bit tick wraparound without spurious resets. */
static void test_rx_alive_stopped_wraparound(void)
{
    Sim_t s; sim_init(&s, 0xFFFFFFFFU - 950000U);
    s.chatter = true;
    s.link = true;
    for (int i = 0; i < 9000; i++) {           /* ~15 min up to near 0xFFFFFFFF */
        sim_run(&s, 100);
        if (!s.link && (s.now - s.lastResetAt) >= 2000U) { s.link = true; }
    }
    CHECK_EQ(s.wd.attempt, ETH_WD_RXALIVE_MAX_ATTEMPTS);
    int resetsAtWrap = s.resets;
    int probesBefore = s.probes;
    sim_run(&s, 120000U);                      /* crosses 0xFFFFFFFF -> 0 */
    CHECK_EQ(s.resets, resetsAtWrap);
    CHECK(s.probes >= probesBefore + 100);     /* probes keep ticking across wrap */
}

/* No link at all (PHY stuck, or no cable): a PHY reset every 10 s, never ARP probes. */
static void test_link_down_resets_every_10s(void)
{
    Sim_t s; sim_init(&s, 0);
    sim_run(&s, 60000);              /* first down poll at 0.1 s: resets at 10.1 .. 50.1 s */
    CHECK_EQ(s.resets, 5);
    CHECK_EQ(s.wd.downResets, 5);
    CHECK_EQ(s.probes, 0);
    /* a short down period (re-plug, renegotiation) never triggers it */
    Sim_t q; sim_init(&q, 0);
    q.chatter = true;
    for (int i = 0; i < 20; i++) {
        q.link = true;  sim_run(&q, 500); q.proof++; sim_run(&q, 4000);
        q.link = false; sim_run(&q, 9000);
    }
    CHECK_EQ(q.resets, 0);
}

/* A cable plugged in long after boot is handled like any other link-up. */
static void test_plug_in_after_long_unplugged(void)
{
    Sim_t s; sim_init(&s, 0);
    sim_run(&s, 125000);                 /* 12 down-resets while unplugged */
    s.chatter = true;
    s.link = true; sim_run(&s, 300);
    CHECK_EQ(s.probes, 1);
    s.proof++; sim_run(&s, 100);
    CHECK(s.wd.proven);
    CHECK_EQ(s.wd.attempt, 0);
}

static void test_tick_wraparound(void)
{
    Sim_t s; sim_init(&s, 0xFFFFFFFFU - 1000U);
    s.link = true; sim_run(&s, 100);
    uint32_t up = s.now; int r = s.resets;
    while (s.resets == r && s.now - up < 20000U) { sim_run(&s, 100); }
    CHECK_EQ(s.resets, 1);
    CHECK_EQ((uint32_t)(s.lastResetAt - up), 3000);
}

static void test_no_double_reset_before_link_drops(void)
{
    /* The PHY reset takes ~225 ms; if the next poll still reports link up, don't fire again. */
    EthLinkWd_t wd; EthLinkWd_Init(&wd);
    uint32_t t = 0;
    (void)EthLinkWd_Step(&wd, t, true, 0, 0, 0, true);
    int resets = 0;
    for (t = 100; t <= 3000 + 2900; t += 100) {
        if (EthLinkWd_Step(&wd, t, true, 0, 0, 0, true) == ETH_WD_ACT_RESET_PHY) { resets++; }
    }
    CHECK_EQ(resets, 1);
}

/* ------------------------------------------------------------------ frame classifier */

static size_t make_frame(uint8_t *f, int unicast, uint16_t etherType)
{
    memset(f, 0, 128);
    if (unicast) { f[0] = 0x02; f[1] = 0x4D; f[2] = 0x46; f[5] = 0x01; }
    else         { memset(f, 0xFF, 6); }
    f[6] = 0x3C; f[11] = 0x99;
    f[12] = (uint8_t)(etherType >> 8); f[13] = (uint8_t)etherType;
    return 64;
}

static void test_classify_arp(void)
{
    uint8_t f[128];
    size_t n = make_frame(f, 0, 0x0806); f[21] = 1;          /* broadcast who-has */
    CHECK_EQ(EthLinkWd_ClassifyFrame(f, n), 0);
    n = make_frame(f, 1, 0x0806); f[21] = 2;                 /* unicast reply */
    CHECK_EQ(EthLinkWd_ClassifyFrame(f, n), ETH_WD_FRAME_UNICAST | ETH_WD_FRAME_TX_PROOF);
    n = make_frame(f, 1, 0x0806); f[21] = 1;                 /* unicast request */
    CHECK_EQ(EthLinkWd_ClassifyFrame(f, n), ETH_WD_FRAME_UNICAST);
    CHECK_EQ(EthLinkWd_ClassifyFrame(f, 21), ETH_WD_FRAME_UNICAST);   /* too short for opcode */
}

static void test_classify_ipv4(void)
{
    uint8_t f[128];
    size_t n = make_frame(f, 1, 0x0800);
    f[14] = 0x45; f[23] = 17; f[36] = 0; f[37] = 68;          /* UDP -> 68: DHCP reply */
    CHECK_EQ(EthLinkWd_ClassifyFrame(f, n), ETH_WD_FRAME_UNICAST | ETH_WD_FRAME_TX_PROOF);
    f[37] = 53;                                               /* other UDP */
    CHECK_EQ(EthLinkWd_ClassifyFrame(f, n), ETH_WD_FRAME_UNICAST);
    f[23] = 6; f[37] = 68;                                    /* TCP, port bytes irrelevant */
    CHECK_EQ(EthLinkWd_ClassifyFrame(f, n), ETH_WD_FRAME_UNICAST);
    n = make_frame(f, 1, 0x0800);
    f[14] = 0x46; f[23] = 17; f[40] = 0; f[41] = 68;          /* IHL 6 (options) */
    CHECK_EQ(EthLinkWd_ClassifyFrame(f, n), ETH_WD_FRAME_UNICAST | ETH_WD_FRAME_TX_PROOF);
    CHECK_EQ(EthLinkWd_ClassifyFrame(f, 40), ETH_WD_FRAME_UNICAST);   /* truncated UDP header */
    n = make_frame(f, 0, 0x0800); f[14] = 0x45; f[23] = 17; f[37] = 68;  /* broadcast DHCP */
    CHECK_EQ(EthLinkWd_ClassifyFrame(f, n), 0);
    f[0] = 0x01; f[1] = 0x00; f[2] = 0x5E;                    /* IPv4 multicast */
    CHECK_EQ(EthLinkWd_ClassifyFrame(f, n), 0);
}

static void test_classify_garbage_is_safe(void)
{
    uint8_t f[64] = {0};
    CHECK_EQ(EthLinkWd_ClassifyFrame(NULL, 64), 0);
    CHECK_EQ(EthLinkWd_ClassifyFrame(f, 0), 0);
    CHECK_EQ(EthLinkWd_ClassifyFrame(f, 13), 0);
    unsigned long long x = 0x9E3779B97F4A7C15ULL;
    for (int i = 0; i < 200000; i++) {          /* random frames of random length: no crash */
        uint8_t buf[80];
        for (size_t k = 0; k < sizeof buf; k++) { x ^= x << 13; x ^= x >> 7; x ^= x << 17; buf[k] = (uint8_t)x; }
        size_t len = (size_t)(x % sizeof buf);
        uint8_t *heap = malloc(len ? len : 1);  /* exact-size copy so ASan catches overreads */
        memcpy(heap, buf, len);
        (void)EthLinkWd_ClassifyFrame(heap, len);
        free(heap);
    }
    CHECK(1);
}

/* ------------------------------------------------------------------ end-to-end simulation */

/* A PHY that, on every link-up, locks up wrong with probability pBad: 60% of those with the
 * receiver dead (nothing arrives), 20% with the transmitter dead (LAN broadcasts still arrive,
 * our ARP probes get no answer), 20% never reporting link until reset. While right, the gateway answers 5..40 ms after a probe. A reset
 * relinks after 2.0..3.5 s (auto-negotiation). Every plug-in must end up proven, within a bound. */
static void simulate_flaky_phy(double pBad, double maxMeanS, double maxWorstS)
{
    unsigned long long x = 12345;
#define RND() (x ^= x << 13, x ^= x >> 7, x ^= x << 17, x)
    int worstMs = 0, plugins = 2000, totalResets = 0;
    double total = 0;
    for (int run = 0; run < plugins; run++) {
        EthLinkWd_t wd; EthLinkWd_Init(&wd);
        uint32_t now = (uint32_t)RND();
        uint32_t rx = 0, proof = 0, plugAt = now, relinkAt = now + 1500U + (uint32_t)(RND() % 1000U);
        uint32_t replyAt = 0;
        bool link = false, rxOk = true, txOk = true, stuckDown = false;
        for (uint32_t step = 0; step < 6000 && !wd.proven; step++) {   /* <= 10 min */
            now += 100U;
            if (!link && !stuckDown && (int32_t)(now - relinkAt) >= 0) {
                link = true;
                rxOk = txOk = true;
                if ((double)(RND() % 1000U) / 1000.0 < pBad) {
                    unsigned k = (unsigned)(RND() % 10U);
                    if (k < 6U) { rxOk = false; } else if (k < 8U) { txOk = false; }
                    else { link = false; stuckDown = true; }       /* no link until a PHY reset */
                }
            }
            if (link && rxOk && RND() % 4U == 0U) { rx++; }              /* LAN broadcast chatter */
            if (replyAt != 0 && (int32_t)(now - replyAt) >= 0) { proof++; rx++; replyAt = 0; }
            EthWdAction_t a = EthLinkWd_Step(&wd, now, link, rx, proof, 0, true);
            if (a == ETH_WD_ACT_ARP_PROBE && link && rxOk && txOk) {
                replyAt = now + 5U + (uint32_t)(RND() % 35U);
            } else if (a == ETH_WD_ACT_RESET_PHY) {
                link = false; stuckDown = false; replyAt = 0; totalResets++;
                relinkAt = now + 2000U + (uint32_t)(RND() % 1500U);
            }
        }
        CHECK(wd.proven);
        int took = (int)(now - plugAt);
        total += took;
        if (took > worstMs) { worstMs = took; }
    }
    printf("    %d plug-ins, PHY wrong on %.0f%% of link-ups: %d PHY resets, mean %.1f s, worst %.1f s to a working link\n",
           plugins, pBad * 100.0, totalResets, total / 1000.0 / plugins, worstMs / 1000.0);
    CHECK(total / 1000.0 / plugins < maxMeanS);
    CHECK(worstMs < (int)(maxWorstS * 1000.0));
#undef RND
}

static void test_simulated_flaky_phy_always_recovers(void)
{
    simulate_flaky_phy(0.3, 8.0, 60.0);     /* plausible: the PHY gets it wrong now and then */
    simulate_flaky_phy(0.7, 30.0, 300.0);   /* harsh: wrong on most link-ups */
}

int main(void)
{
    RUN(test_proven_link_never_resets);
    RUN(test_probe_schedule_then_reset_at_3s);
    RUN(test_rx_alive_backoff_and_stop);
    RUN(test_success_after_resets_clears_backoff);
    RUN(test_cable_pull_resets_backoff);
    RUN(test_long_outage_after_reset_counts_as_replug);
    RUN(test_unicast_is_proof_only_without_gateway);
    RUN(test_rx_dead_fast_then_backoff);
    RUN(test_dead_gateway_outage_share_is_small);
    RUN(test_absent_gateway_stops_then_gateway_returns);
    RUN(test_cable_replug_resets_backoff_after_stop);
    RUN(test_rx_alive_stopped_wraparound);
    RUN(test_link_down_resets_every_10s);
    RUN(test_plug_in_after_long_unplugged);
    RUN(test_tick_wraparound);
    RUN(test_no_double_reset_before_link_drops);
    RUN(test_classify_arp);
    RUN(test_classify_ipv4);
    RUN(test_classify_garbage_is_safe);
    RUN(test_simulated_flaky_phy_always_recovers);
    return TEST_EXIT();
}
