/* Host tests for the MaraProt session, auth, RS485 and watch logic (Core/Src/mara_prot.c).
 * The .c file is included so the tests can reach its static helpers. */
#include "../../Core/Src/mara_prot.c"
#include "test.h"

/* ------------------------------------------------------------------ VM stubs */

static int32_t g_slotVal[512];

VmRunState_t VM_GetState(const VmInstance_t *p_vm) { return p_vm->runState; }
VmStatus_t VM_SetState(VmInstance_t *p_vm, VmRunState_t s) { p_vm->runState = s; return VM_OK; }
VmStatus_t VM_Reset(VmInstance_t *p_vm) { (void)p_vm; return VM_OK; }
VmStatus_t VM_LoadImage(VmInstance_t *p_vm, const uint8_t *p, uint32_t n)
{
    (void)p; (void)n;
    p_vm->hasValidImage = true;
    return VM_OK;
}
uint32_t VM_CalcCrc32(const uint8_t *p, uint32_t n)
{
    uint32_t c = 0U;
    for (uint32_t i = 0U; i < n; i++) { c = (c * 31U) + p[i]; }
    return c;
}
uint8_t VM_GetSlotSize(uint16_t slotId) { return (slotId < 512U) ? 4U : 0U; }
uint8_t VM_ReadSlotRaw(const VmInstance_t *p_vm, uint16_t slotId, uint8_t *p_out)
{
    (void)p_vm;
    if (slotId >= 512U) { return 0U; }
    memcpy(p_out, &g_slotVal[slotId], 4U);
    return 4U;
}
uint8_t VM_WriteSlotRaw(VmInstance_t *p_vm, uint16_t slotId, const uint8_t *p_in)
{
    (void)p_vm;
    if (slotId >= 512U) { return 0U; }
    memcpy(&g_slotVal[slotId], p_in, 4U);
    return 4U;
}

/* ------------------------------------------------------------------ harness */

static VmInstance_t   g_vm;
static ProtInstance_t g_a;      /* USB/TCP-like instance */
static ProtInstance_t g_b;      /* second instance (RS485 in some tests) */
static uint32_t       g_now;
static uint8_t        g_tx[PROT_MAX_FRAME_BYTES];
static uint16_t       g_txLen;
static int            g_txCount;
static uint16_t       g_seq = 1U;

static uint32_t now_ms(void) { return g_now; }
static bool tx(const uint8_t *p, uint16_t n) { memcpy(g_tx, p, n); g_txLen = n; g_txCount++; return true; }
static uint32_t rng(void) { static uint32_t r = 0x1234U; r = r * 1103515245U + 12345U; return r; }

static void setup(ProtTransportKind_t kindB, const char *pw)
{
    ProtTransport_t t;
    memset(&t, 0, sizeof(t));
    t.kind          = PROT_TRANSPORT_USB_CDC;
    t.maxMtuBytes   = 512U;
    t.stationId     = 5U;
    t.tx_send       = tx;
    t.get_uptime_ms = now_ms;
    t.rng_next      = rng;
    t.p_password    = pw;
    memset(&g_vm, 0, sizeof(g_vm));
    PROT_Init(&g_a, &g_vm, &t);
    t.kind = kindB;
    PROT_Init(&g_b, &g_vm, &t);
    s_uploadOwner = NULL;
    g_now = 1000U;
    g_txCount = 0;
}

/* Sends one request; returns the response status, or -1 if nothing was sent back. */
static int req_ex(ProtInstance_t *p, uint8_t verFlags, uint8_t station, uint8_t op,
                  const uint8_t *pl, uint16_t len, bool corrupt)
{
    uint8_t f[PROT_MAX_FRAME_BYTES];
    uint16_t seq = g_seq++;
    f[0] = PROT_MAGIC_0; f[1] = PROT_MAGIC_1; f[2] = verFlags; f[3] = station;
    f[4] = (uint8_t)seq; f[5] = (uint8_t)(seq >> 8); f[6] = op; f[7] = 0U;
    f[8] = (uint8_t)len; f[9] = (uint8_t)(len >> 8);
    if (len > 0U) { memcpy(&f[10], pl, len); }
    uint16_t crc = PROT_CalcCrc16(f, (uint16_t)(10U + len));
    if (corrupt) { crc ^= 0x5555U; }
    f[10 + len] = (uint8_t)crc; f[11 + len] = (uint8_t)(crc >> 8);
    int before = g_txCount;
    PROT_FeedBuffer(p, f, (uint16_t)(12U + len));
    return (g_txCount == before) ? -1 : g_tx[7];
}

static int req(ProtInstance_t *p, uint8_t op, const uint8_t *pl, uint16_t len)
{
    return req_ex(p, PROT_VERSION_1, 0U, op, pl, len, false);
}

static void proof_for(const char *pw, const uint8_t ch[16], uint8_t out[32])
{
    uint8_t key[32];
    MaraSha256_Two((const uint8_t *)pw, (uint16_t)strlen(pw), ch, 16U, key);
    MaraSha256_Two(key, 32U, ch, 16U, out);
}

/* AUTH_CHALLENGE then AUTH_VERIFY with the given password; returns the verify status. */
static int login(ProtInstance_t *p, const char *pw)
{
    if (req(p, PROT_OP_AUTH_CHALLENGE, NULL, 0U) != PROT_STATUS_OK) { return -2; }
    uint8_t ch[16];
    memcpy(ch, &g_tx[11], 16U);
    uint8_t proof[32];
    proof_for(pw, ch, proof);
    return req(p, PROT_OP_AUTH_VERIFY, proof, 32U);
}

/* ------------------------------------------------------------------ tests */

static void test_login_and_challenge_consumed(void)
{
    setup(PROT_TRANSPORT_TCP_IP, "admin");
    CHECK_EQ(req(&g_a, PROT_OP_VM_STATUS, NULL, 0U), PROT_STATUS_ERR_AUTH);
    CHECK_EQ(req(&g_a, PROT_OP_AUTH_CHALLENGE, NULL, 0U), PROT_STATUS_OK);
    uint8_t ch[16], proof[32];
    memcpy(ch, &g_tx[11], 16U);
    proof_for("admin", ch, proof);
    CHECK_EQ(req(&g_a, PROT_OP_AUTH_VERIFY, proof, 32U), PROT_STATUS_OK);
    CHECK_EQ(req(&g_a, PROT_OP_VM_STATUS, NULL, 0U), PROT_STATUS_OK);
    /* the same proof again: the challenge was used up */
    CHECK_EQ(req(&g_a, PROT_OP_AUTH_VERIFY, proof, 32U), PROT_STATUS_ERR_AUTH);
    /* a new challenge and a wrong proof do not end the session */
    CHECK_EQ(login(&g_a, "wrong"), PROT_STATUS_ERR_AUTH);
    CHECK_EQ(req(&g_a, PROT_OP_VM_STATUS, NULL, 0U), PROT_STATUS_OK);
    /* the other instance is not logged in */
    CHECK_EQ(req(&g_b, PROT_OP_VM_STATUS, NULL, 0U), PROT_STATUS_ERR_AUTH);
}

static void test_verify_lockout(void)
{
    setup(PROT_TRANSPORT_TCP_IP, "admin");
    for (int i = 0; i < 5; i++) {
        CHECK_EQ(login(&g_a, "guess"), PROT_STATUS_ERR_AUTH);
    }
    CHECK_EQ(login(&g_a, "admin"), PROT_STATUS_ERR_BUSY);   /* locked */
    g_now += 999U;
    CHECK_EQ(login(&g_a, "admin"), PROT_STATUS_ERR_BUSY);
    g_now += 2U;
    CHECK_EQ(login(&g_a, "admin"), PROT_STATUS_OK);
    CHECK_EQ(req(&g_a, PROT_OP_VM_STATUS, NULL, 0U), PROT_STATUS_OK);
    /* a session reset (new TCP client) does not clear the failure count */
    for (int i = 0; i < 4; i++) {
        CHECK_EQ(login(&g_a, "guess"), PROT_STATUS_ERR_AUTH);
    }
    PROT_ResetSession(&g_a);
    CHECK_EQ(login(&g_a, "guess"), PROT_STATUS_ERR_AUTH);
    CHECK_EQ(login(&g_a, "admin"), PROT_STATUS_ERR_BUSY);
}

static void test_session_reset(void)
{
    setup(PROT_TRANSPORT_TCP_IP, "admin");
    CHECK_EQ(login(&g_a, "admin"), PROT_STATUS_OK);
    /* a partial frame from the old client */
    const uint8_t part[] = { PROT_MAGIC_0, PROT_MAGIC_1, PROT_VERSION_1, 0U, 1U, 0U, PROT_OP_PING, 0U, 4U, 0U, 1U };
    PROT_FeedBuffer(&g_a, part, sizeof(part));
    PROT_ResetSession(&g_a);
    CHECK_EQ(req(&g_a, PROT_OP_VM_STATUS, NULL, 0U), PROT_STATUS_ERR_AUTH);
    CHECK_EQ(req(&g_a, PROT_OP_PING, NULL, 0U), PROT_STATUS_OK);
}

static void test_no_password(void)
{
    setup(PROT_TRANSPORT_TCP_IP, "");
    CHECK_EQ(req(&g_a, PROT_OP_VM_STATUS, NULL, 0U), PROT_STATUS_OK);
    PROT_ResetSession(&g_a);
    CHECK_EQ(req(&g_a, PROT_OP_VM_STATUS, NULL, 0U), PROT_STATUS_OK);   /* plaintext still allowed */
    /* an encrypted frame needs a session key */
    CHECK_EQ(req_ex(&g_a, PROT_VERSION_1 | PROT_FLAG_ENCRYPTED, 0U, PROT_OP_VM_STATUS, NULL, 0U, false),
             PROT_STATUS_ERR_AUTH);
}

static void test_inter_byte_timeout(void)
{
    setup(PROT_TRANSPORT_USB_CDC, "");
    const uint8_t part[] = { PROT_MAGIC_0, PROT_MAGIC_1, PROT_VERSION_1, 0U, 1U, 0U, PROT_OP_PING, 0U, 40U, 0U, 1U, 2U };
    PROT_FeedBuffer(&g_a, part, sizeof(part));
    g_now += 499U;
    CHECK_EQ(req(&g_a, PROT_OP_PING, NULL, 0U), -1);   /* swallowed as payload */
    PROT_FeedBuffer(&g_a, part, sizeof(part));
    g_now += PROT_RX_GAP_TIMEOUT_MS;
    CHECK_EQ(req(&g_a, PROT_OP_PING, NULL, 0U), PROT_STATUS_OK);
}

static void test_header_checks(void)
{
    setup(PROT_TRANSPORT_RS485, "");
    /* a response frame is never executed */
    CHECK_EQ(req_ex(&g_a, PROT_VERSION_1 | PROT_FLAG_RESPONSE, 0U, PROT_OP_PING, NULL, 0U, false), -1);
    CHECK_EQ(req_ex(&g_b, PROT_VERSION_1 | PROT_FLAG_RESPONSE, 5U, PROT_OP_PING, NULL, 0U, false), -1);
    /* wrong version: error on USB, silence on RS485 */
    CHECK_EQ(req_ex(&g_a, 0x20U, 0U, PROT_OP_PING, NULL, 0U, false), PROT_STATUS_ERR_PARAM);
    CHECK_EQ(req_ex(&g_b, 0x20U, 5U, PROT_OP_PING, NULL, 0U, false), -1);
    /* CRC errors: reply on USB only */
    CHECK_EQ(req_ex(&g_a, PROT_VERSION_1, 0U, PROT_OP_PING, NULL, 0U, true), PROT_STATUS_ERR_CRC);
    CHECK_EQ(req_ex(&g_b, PROT_VERSION_1, 5U, PROT_OP_PING, NULL, 0U, true), -1);
}

static void test_rs485_addressing(void)
{
    setup(PROT_TRANSPORT_RS485, "");
    CHECK_EQ(req_ex(&g_b, PROT_VERSION_1, 5U, PROT_OP_PING, NULL, 0U, false), PROT_STATUS_OK);
    CHECK_EQ(req_ex(&g_b, PROT_VERSION_1, 0U, PROT_OP_PING, NULL, 0U, false), PROT_STATUS_OK);
    CHECK_EQ(req_ex(&g_b, PROT_VERSION_1, 6U, PROT_OP_PING, NULL, 0U, false), -1);
    /* broadcast: executed, not answered */
    uint8_t w[] = { 1U, 0U, 7U, 0U, 0x2AU, 0U, 0U, 0U };   /* count 1, slot 7 = 42 */
    g_slotVal[7] = 0;
    CHECK_EQ(req_ex(&g_b, PROT_VERSION_1, PROT_STATION_BROADCAST, PROT_OP_SLOT_WRITE_BATCH, w, sizeof(w), false), -1);
    CHECK_EQ(g_slotVal[7], 42);
    CHECK_EQ(req_ex(&g_b, PROT_VERSION_1, 5U, PROT_OP_PING, NULL, 0U, false), PROT_STATUS_OK);
    /* broadcast is answered on USB (point to point) */
    CHECK_EQ(req_ex(&g_a, PROT_VERSION_1, PROT_STATION_BROADCAST, PROT_OP_PING, NULL, 0U, false), PROT_STATUS_OK);
    /* no DFU callback: refused */
    uint8_t magic[4] = { 0x07U, 0xB0U, 0x00U, 0xDFU };
    CHECK_EQ(req_ex(&g_b, PROT_VERSION_1, 5U, PROT_OP_FW_ENTER_ROM_DFU, magic, 4U, false), PROT_STATUS_ERR_OPCODE);
}

static void test_upload_busy_and_idle_timeout(void)
{
    setup(PROT_TRANSPORT_RS485, "");
    uint8_t begin[8] = { 100U, 0U, 0U, 0U, 0U, 0U, 0U, 0U };
    CHECK_EQ(req(&g_a, PROT_OP_VM_UPLOAD_BEGIN, begin, 8U), PROT_STATUS_OK);
    CHECK_EQ(req_ex(&g_b, PROT_VERSION_1, 5U, PROT_OP_VM_UPLOAD_BEGIN, begin, 8U, false), PROT_STATUS_ERR_BUSY);
    /* the owner may restart its own upload */
    CHECK_EQ(req(&g_a, PROT_OP_VM_UPLOAD_BEGIN, begin, 8U), PROT_STATUS_OK);
    uint8_t chunk[14] = { 0U };
    g_now += 9000U;
    CHECK_EQ(req(&g_a, PROT_OP_VM_UPLOAD_CHUNK, chunk, sizeof(chunk)), PROT_STATUS_OK);
    g_now += 9999U;
    PROT_Poll(&g_a);
    CHECK(g_a.uploadActive);
    g_now += 1U;
    PROT_Poll(&g_a);
    CHECK(!g_a.uploadActive);
    CHECK(!g_vm.hasValidImage);
    CHECK_EQ(g_vm.runState, VM_STATE_STOPPED);
    CHECK_EQ(req_ex(&g_b, PROT_VERSION_1, 5U, PROT_OP_VM_UPLOAD_BEGIN, begin, 8U, false), PROT_STATUS_OK);
    /* a closed connection ends the upload too */
    PROT_ResetSession(&g_b);
    CHECK(!g_b.uploadActive);
    CHECK_EQ(req(&g_a, PROT_OP_VM_UPLOAD_BEGIN, begin, 8U), PROT_STATUS_OK);
}

static uint16_t watch_subscribe(ProtInstance_t *p, uint16_t n)
{
    uint8_t pl[3 + 2 * 250];
    uint16_t epoch = 0U;
    for (uint16_t off = 0U; off < n; ) {
        uint16_t c = (uint16_t)((n - off > 250U) ? 250U : (n - off));
        pl[0] = (off == 0U) ? 0U : 1U;
        pl[1] = (uint8_t)c; pl[2] = (uint8_t)(c >> 8);
        for (uint16_t i = 0U; i < c; i++) { pl[3 + 2 * i] = (uint8_t)(off + i); pl[4 + 2 * i] = (uint8_t)((off + i) >> 8); }
        CHECK_EQ(req(p, PROT_OP_WATCH_SUBSCRIBE, pl, (uint16_t)(3U + 2U * c)), PROT_STATUS_OK);
        epoch = (uint16_t)(g_tx[12] | (g_tx[13] << 8));
        off = (uint16_t)(off + c);
    }
    return epoch;
}

/* Polls; marks the slots it received in seen[]; returns the new epoch. */
static uint16_t watch_poll(ProtInstance_t *p, uint16_t ack, int seen[512], int *p_count)
{
    uint8_t pl[4] = { (uint8_t)ack, (uint8_t)(ack >> 8), 0U, 2U };
    CHECK_EQ(req(p, PROT_OP_WATCH_POLL, pl, 4U), PROT_STATUS_OK);
    uint16_t cnt = (uint16_t)(g_tx[14] | (g_tx[15] << 8));
    for (uint16_t i = 0U; i < cnt; i++) {
        uint16_t slot = (uint16_t)(g_tx[16 + 6 * i] | (g_tx[17 + 6 * i] << 8));
        int32_t v;
        memcpy(&v, &g_tx[18 + 6 * i], 4U);
        if (slot < 512U) { seen[slot] = v; }
    }
    if (p_count != NULL) { *p_count = cnt; }
    return (uint16_t)(g_tx[10] | (g_tx[11] << 8));
}

static void test_watch_owed_slots(void)
{
    setup(PROT_TRANSPORT_TCP_IP, "");
    memset(g_slotVal, 0, sizeof(g_slotVal));
    CHECK_EQ(watch_subscribe(&g_a, 256U), 1);
    CHECK_EQ(req(&g_a, PROT_OP_WATCH_SUBSCRIBE, (const uint8_t[]){ 1U, 1U, 0U, 0U, 1U }, 5U), PROT_STATUS_ERR_PARAM);

    int seen[512];
    for (int i = 0; i < 512; i++) { seen[i] = -1; }
    /* all slots are 0, still every one is delivered once, over several polls */
    uint16_t ep = 1U;
    int cnt = 0, total = 0;
    for (int k = 0; k < 4; k++) { ep = watch_poll(&g_a, ep, seen, &cnt); total += cnt; }
    CHECK_EQ(total, 256);
    int missing = 0;
    for (int i = 0; i < 256; i++) { if (seen[i] != 0) { missing++; } }
    CHECK_EQ(missing, 0);
    ep = watch_poll(&g_a, ep, seen, &cnt);
    CHECK_EQ(cnt, 0);

    /* slot 200 changes, the response is lost: the retry (old epoch) and later polls deliver it */
    g_slotVal[200] = 77;
    uint16_t lostEp = watch_poll(&g_a, ep, seen, &cnt);
    (void)lostEp;
    CHECK_EQ(seen[200], 77);
    seen[200] = -1;                  /* host never saw it */
    ep = watch_poll(&g_a, ep, seen, &cnt);   /* stale ack: forced, cut at the MTU */
    for (int k = 0; k < 4 && seen[200] != 77; k++) { ep = watch_poll(&g_a, ep, seen, &cnt); }
    CHECK_EQ(seen[200], 77);
}

/* Emulates plc_hal: a password change logs out every instance. */
static bool cfg_saved(const ProtUnitConfig_t *p_cfg, const char *p_pw)
{
    (void)p_cfg;
    ProtInstance_t *all[2] = { &g_a, &g_b };
    for (int i = 0; i < 2; i++) {
        if (all[i]->password != p_pw) { strcpy(all[i]->password, p_pw); }
        all[i]->authRequired = (p_pw[0] != '\0');
        PROT_Logout(all[i]);
    }
    return true;
}

static void test_password_change_keeps_caller(void)
{
    setup(PROT_TRANSPORT_RS485, "admin");
    g_a.transport.unit_config_saved = cfg_saved;
    CHECK_EQ(login(&g_a, "admin"), PROT_STATUS_OK);
    CHECK_EQ(req_ex(&g_b, PROT_VERSION_1, 5U, PROT_OP_VM_STATUS, NULL, 0U, false), PROT_STATUS_ERR_AUTH);
    g_b.authValid = true;   /* pretend B was logged in too */
    uint8_t cfg[84] = { 0 };
    cfg[16] = 5U;
    memcpy(&cfg[38], "newpass123", 10U);
    CHECK_EQ(req(&g_a, PROT_OP_UNIT_CONFIG_SET, cfg, sizeof(cfg)), PROT_STATUS_OK);
    CHECK_EQ(req(&g_a, PROT_OP_VM_STATUS, NULL, 0U), PROT_STATUS_OK);     /* caller stays in */
    CHECK_EQ(req_ex(&g_b, PROT_VERSION_1, 5U, PROT_OP_VM_STATUS, NULL, 0U, false), PROT_STATUS_ERR_AUTH);
    CHECK_EQ(login(&g_b, "admin"), PROT_STATUS_ERR_AUTH);
    CHECK_EQ(login(&g_b, "newpass123"), PROT_STATUS_OK);
}

static void test_get_info_capabilities(void)
{
    setup(PROT_TRANSPORT_TCP_IP, "admin");
    CHECK_EQ(req(&g_a, PROT_OP_GET_INFO, NULL, 0U), PROT_STATUS_OK);
    uint16_t payLen = read_u16_le(&g_tx[8]);
    CHECK_EQ(payLen, 48U);
    uint32_t caps = read_u32_le(&g_tx[10 + 44]);
    CHECK_EQ(caps, PROT_CAP_MAC_FRAMING | PROT_CAP_UNIT_CFG_EXT | PROT_CAP_HTTP_ADMIN);
}

static void test_legacy_seq_wrap_rejected(void)
{
    setup(PROT_TRANSPORT_TCP_IP, "admin");
    CHECK_EQ(login(&g_a, "admin"), PROT_STATUS_OK);
    g_seq = 0xFFFEU;
    CHECK_EQ(req_ex(&g_a, PROT_VERSION_1 | PROT_FLAG_ENCRYPTED, 0U, PROT_OP_VM_STATUS, NULL, 0U, false),
             PROT_STATUS_OK);
    CHECK_EQ(req_ex(&g_a, PROT_VERSION_1 | PROT_FLAG_ENCRYPTED, 0U, PROT_OP_VM_STATUS, NULL, 0U, false),
             PROT_STATUS_OK);
    /* g_seq has wrapped to 0: refused with ERR_AUTH and logged out so keystream never repeats. */
    CHECK_EQ(req_ex(&g_a, PROT_VERSION_1 | PROT_FLAG_ENCRYPTED, 0U, PROT_OP_VM_STATUS, NULL, 0U, false),
             PROT_STATUS_ERR_AUTH);
    CHECK_EQ(req(&g_a, PROT_OP_VM_STATUS, NULL, 0U), PROT_STATUS_ERR_AUTH);
    g_seq = 10U;
    CHECK_EQ(login(&g_a, "admin"), PROT_STATUS_OK);
    CHECK_EQ(req_ex(&g_a, PROT_VERSION_1 | PROT_FLAG_ENCRYPTED, 0U, PROT_OP_VM_STATUS, NULL, 0U, false),
             PROT_STATUS_OK);
}

int main(void)
{
    RUN(test_login_and_challenge_consumed);
    RUN(test_verify_lockout);
    RUN(test_session_reset);
    RUN(test_no_password);
    RUN(test_inter_byte_timeout);
    RUN(test_header_checks);
    RUN(test_rs485_addressing);
    RUN(test_upload_busy_and_idle_timeout);
    RUN(test_watch_owed_slots);
    RUN(test_password_change_keeps_caller);
    RUN(test_get_info_capabilities);
    RUN(test_legacy_seq_wrap_rejected);
    return TEST_EXIT();
}
