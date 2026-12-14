/* Host tests for MaraProt v2 authenticated framing (Core/Src/mara_prot.c).
 * Builds and parses frames from a client perspective using Core/Inc/mara_crypto.h. */
#include "../../Core/Src/mara_prot.c"
#include "test.h"
#include <stdio.h>

/* ------------------------------------------------------------------ VM & storage stubs */

static int32_t g_slotVal[512];
static uint8_t g_storage[4096];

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

/* ------------------------------------------------------------------ test harness */

static VmInstance_t   g_vm;
static ProtInstance_t g_srv;
static ProtInstance_t g_other;
static uint32_t       g_now;
static uint8_t        g_tx[PROT_MAX_FRAME_BYTES];
static uint16_t       g_txLen;
static int            g_txCount;
static uint8_t        g_fixedChallenge[16];
static bool           g_useFixedChallenge;

static uint32_t now_ms(void) { return g_now; }
static bool tx(const uint8_t *p, uint16_t n) { memcpy(g_tx, p, n); g_txLen = n; g_txCount++; return true; }
static uint32_t rng(void)
{
    static uint32_t idx = 0U;
    if (g_useFixedChallenge) {
        uint32_t v = read_u32_le(&g_fixedChallenge[(idx % 4U) * 4U]);
        idx++;
        return v;
    }
    static uint32_t r = 0xCAFEBABEU;
    r = r * 1103515245U + 12345U;
    return r;
}
static bool storage_wr(uint32_t off, const uint8_t *p, uint16_t len)
{
    if (off + len > sizeof(g_storage)) { return false; }
    memcpy(&g_storage[off], p, len);
    return true;
}

static bool cfg_saved(const ProtUnitConfig_t *p_cfg, const char *p_pw)
{
    (void)p_cfg;
    ProtInstance_t *all[2] = { &g_srv, &g_other };
    for (int i = 0; i < 2; i++) {
        if (all[i]->password != p_pw) { strcpy(all[i]->password, p_pw); }
        all[i]->authRequired = (p_pw[0] != '\0');
        PROT_Logout(all[i]);
    }
    return true;
}

static void setup_mtu(uint16_t mtu, const char *pw)
{
    ProtTransport_t t;
    memset(&t, 0, sizeof(t));
    t.kind              = PROT_TRANSPORT_TCP_IP;
    t.maxMtuBytes       = mtu;
    t.modelId           = 0x0001U;
    t.fwVersion         = 0x00010200U;
    t.stationId         = 1U;
    t.tx_send           = tx;
    t.get_uptime_ms     = now_ms;
    t.rng_next          = rng;
    t.storage_write     = storage_wr;
    t.unit_config_saved = cfg_saved;
    t.p_password        = pw;
    memset(&g_vm, 0, sizeof(g_vm));
    memset(g_slotVal, 0, sizeof(g_slotVal));
    memset(g_storage, 0, sizeof(g_storage));
    PROT_Init(&g_srv, &g_vm, &t);
    t.kind = PROT_TRANSPORT_RS485;
    PROT_Init(&g_other, &g_vm, &t);
    s_uploadOwner       = NULL;
    s_dispatchOwner     = NULL;
    g_now               = 1000U;
    g_txCount           = 0;
    g_useFixedChallenge = false;
}

/* ------------------------------------------------------------------ independent v2 client */

typedef struct {
    uint8_t  sessionKey[32];
    uint8_t  macKey[32];
    uint8_t  encKey[32];
    uint32_t nextCtr;
    uint16_t nextSeq;
    bool     v2Active;
} ClientSession_t;

static uint16_t client_crc16(const uint8_t *p, uint16_t n)
{
    uint16_t c = 0xFFFFU;
    for (uint16_t i = 0U; i < n; i++) {
        c ^= (uint16_t)p[i] << 8U;
        for (uint8_t b = 0U; b < 8U; b++) {
            c = (c & 0x8000U) ? (uint16_t)((c << 1U) ^ 0x1021U) : (uint16_t)(c << 1U);
        }
    }
    return c;
}

static void client_v2_crypt(const uint8_t encKey[32], uint8_t dir, uint32_t ctr, uint8_t *p, uint16_t len)
{
    uint8_t msg[7];
    uint8_t ks[32];
    msg[0] = dir;
    msg[1] = (uint8_t)(ctr & 0xFFU);
    msg[2] = (uint8_t)((ctr >> 8U) & 0xFFU);
    msg[3] = (uint8_t)((ctr >> 16U) & 0xFFU);
    msg[4] = (uint8_t)((ctr >> 24U) & 0xFFU);
    uint16_t off = 0U;
    uint16_t blk = 0U;
    while (off < len) {
        msg[5] = (uint8_t)(blk & 0xFFU);
        msg[6] = (uint8_t)((blk >> 8U) & 0xFFU);
        blk++;
        MaraHmac_Sha256(encKey, 32U, msg, sizeof(msg), ks);
        for (uint16_t i = 0U; i < 32U && off < len; i++, off++) {
            p[off] ^= ks[i];
        }
    }
}

static void client_v2_tag(const uint8_t macKey[32], uint8_t dir, const uint8_t hdr[10],
                          const uint8_t ctrLe[4], const uint8_t *cipher, uint16_t cipherLen,
                          uint8_t outTag[16])
{
    uint8_t full[32];
    MaraHmac_t ctx;
    MaraHmac_Init(&ctx, macKey, 32U);
    MaraHmac_Update(&ctx, &dir, 1U);
    MaraHmac_Update(&ctx, hdr, 10U);
    MaraHmac_Update(&ctx, ctrLe, 4U);
    if (cipherLen > 0U && cipher != NULL) {
        MaraHmac_Update(&ctx, cipher, cipherLen);
    }
    MaraHmac_Final(&ctx, full);
    memcpy(outTag, full, 16U);
}

static int client_send_plain(ProtInstance_t *p_srv, ClientSession_t *p_cli, uint8_t op,
                             const uint8_t *pl, uint16_t len, uint8_t *outPlain, uint16_t *outLen)
{
    uint8_t frame[PROT_MAX_FRAME_BYTES];
    uint16_t seq = p_cli->nextSeq++;
    frame[0] = 0x4DU; frame[1] = 0x50U; frame[2] = 0x10U; frame[3] = 0x01U;
    frame[4] = (uint8_t)seq; frame[5] = (uint8_t)(seq >> 8);
    frame[6] = op; frame[7] = 0U;
    frame[8] = (uint8_t)len; frame[9] = (uint8_t)(len >> 8);
    if (len > 0U) { memcpy(&frame[10], pl, len); }
    uint16_t crc = client_crc16(frame, (uint16_t)(10U + len));
    frame[10 + len] = (uint8_t)crc;
    frame[11 + len] = (uint8_t)(crc >> 8);

    int before = g_txCount;
    PROT_FeedBuffer(p_srv, frame, (uint16_t)(12U + len));
    if (g_txCount == before) { return -1; }
    uint16_t rLen = (uint16_t)(g_tx[8] | (g_tx[9] << 8));
    CHECK_EQ(g_txLen, (uint16_t)(12U + rLen));
    CHECK_EQ(client_crc16(g_tx, (uint16_t)(10U + rLen)),
             (uint16_t)(g_tx[10 + rLen] | (g_tx[11 + rLen] << 8)));
    if (outPlain != NULL && rLen > 0U) { memcpy(outPlain, &g_tx[10], rLen); }
    if (outLen != NULL) { *outLen = rLen; }
    return g_tx[7];
}

static int client_login_v2(ProtInstance_t *p_srv, ClientSession_t *p_cli, const char *pw, uint8_t framingReq)
{
    memset(p_cli, 0, sizeof(*p_cli));
    p_cli->nextSeq = 1U;
    p_cli->nextCtr = 1U;
    uint8_t chalResp[32];
    uint16_t chalLen = 0U;
    int st = client_send_plain(p_srv, p_cli, PROT_OP_AUTH_CHALLENGE, NULL, 0U, chalResp, &chalLen);
    if (st != PROT_STATUS_OK || chalLen < 17U) { return -2; }

    uint8_t ch[16];
    memcpy(ch, &chalResp[1], 16U);
    MaraSha256_Two((const uint8_t *)pw, strlen(pw), ch, 16U, p_cli->sessionKey);
    uint8_t verifyReq[33];
    MaraSha256_Two(p_cli->sessionKey, 32U, ch, 16U, verifyReq);
    uint16_t reqLen = 32U;
    if (framingReq != 0xFFU) {
        verifyReq[32] = framingReq;
        reqLen = 33U;
    }

    uint8_t vResp[8];
    uint16_t vLen = 0U;
    st = client_send_plain(p_srv, p_cli, PROT_OP_AUTH_VERIFY, verifyReq, reqLen, vResp, &vLen);
    if (st != PROT_STATUS_OK) { return st; }

    if (vLen >= 2U && vResp[0] == 1U && vResp[1] == 1U) {
        p_cli->v2Active = true;
        MaraHmac_Sha256(p_cli->sessionKey, 32U, (const uint8_t *)"MaraProt mac v2", 15U, p_cli->macKey);
        MaraHmac_Sha256(p_cli->sessionKey, 32U, (const uint8_t *)"MaraProt enc v2", 15U, p_cli->encKey);
    } else {
        CHECK_EQ(vLen, 1U);
        CHECK_EQ(vResp[0], 1U);
        p_cli->v2Active = false;
    }
    return PROT_STATUS_OK;
}

/* Builds a v2 frame into outFrame[outFrameLen]. */
static uint16_t client_build_v2_frame(ClientSession_t *p_cli, uint8_t station, uint8_t op,
                                      uint32_t ctr, const uint8_t *plain, uint16_t plainLen,
                                      uint8_t outFrame[PROT_MAX_FRAME_BYTES])
{
    uint16_t seq     = p_cli->nextSeq++;
    uint16_t wireLen = (uint16_t)(20U + plainLen);
    outFrame[0] = 0x4DU;
    outFrame[1] = 0x50U;
    outFrame[2] = 0x10U | PROT_FLAG_MAC;
    outFrame[3] = station;
    outFrame[4] = (uint8_t)(seq & 0xFFU);
    outFrame[5] = (uint8_t)(seq >> 8U);
    outFrame[6] = op;
    outFrame[7] = 0x00U;
    outFrame[8] = (uint8_t)(wireLen & 0xFFU);
    outFrame[9] = (uint8_t)(wireLen >> 8U);

    outFrame[10] = (uint8_t)(ctr & 0xFFU);
    outFrame[11] = (uint8_t)((ctr >> 8U) & 0xFFU);
    outFrame[12] = (uint8_t)((ctr >> 16U) & 0xFFU);
    outFrame[13] = (uint8_t)((ctr >> 24U) & 0xFFU);
    if (plainLen > 0U) {
        memcpy(&outFrame[14], plain, plainLen);
        client_v2_crypt(p_cli->encKey, 0x01U, ctr, &outFrame[14], plainLen);
    }
    client_v2_tag(p_cli->macKey, 0x01U, outFrame, &outFrame[10], &outFrame[14], plainLen, &outFrame[14 + plainLen]);
    uint16_t crc = client_crc16(outFrame, (uint16_t)(10U + wireLen));
    outFrame[10 + wireLen] = (uint8_t)(crc & 0xFFU);
    outFrame[11 + wireLen] = (uint8_t)(crc >> 8U);
    return (uint16_t)(12U + wireLen);
}

/* Sends a v2 frame and validates & decrypts the v2 response (if response has PROT_FLAG_MAC). */
static int client_send_v2(ProtInstance_t *p_srv, ClientSession_t *p_cli, uint8_t op,
                          const uint8_t *plain, uint16_t plainLen,
                          uint8_t *outPlain, uint16_t *outPlainLen, bool *outWasV2)
{
    uint32_t ctr = p_cli->nextCtr++;
    uint8_t frame[PROT_MAX_FRAME_BYTES];
    uint16_t frameLen = client_build_v2_frame(p_cli, 1U, op, ctr, plain, plainLen, frame);

    int before = g_txCount;
    PROT_FeedBuffer(p_srv, frame, frameLen);
    if (g_txCount == before) { return -1; }

    uint16_t rWireLen = (uint16_t)(g_tx[8] | (g_tx[9] << 8));
    CHECK_EQ(g_txLen, (uint16_t)(12U + rWireLen));
    CHECK_EQ(client_crc16(g_tx, (uint16_t)(10U + rWireLen)),
             (uint16_t)(g_tx[10 + rWireLen] | (g_tx[11 + rWireLen] << 8)));

    bool isV2 = ((g_tx[2] & PROT_FLAG_MAC) != 0U);
    if (outWasV2 != NULL) { *outWasV2 = isV2; }
    if (!isV2) {
        if (outPlain != NULL && rWireLen > 0U) { memcpy(outPlain, &g_tx[10], rWireLen); }
        if (outPlainLen != NULL) { *outPlainLen = rWireLen; }
        return g_tx[7];
    }

    CHECK(rWireLen >= 20U);
    uint16_t rPlainLen = (uint16_t)(rWireLen - 20U);
    uint32_t rCtr = (uint32_t)g_tx[10] | ((uint32_t)g_tx[11] << 8) |
                    ((uint32_t)g_tx[12] << 16) | ((uint32_t)g_tx[13] << 24);
    CHECK_EQ(rCtr, ctr);
    uint8_t expTag[16];
    client_v2_tag(p_cli->macKey, 0x02U, g_tx, &g_tx[10], &g_tx[14], rPlainLen, expTag);
    CHECK(memcmp(expTag, &g_tx[14 + rPlainLen], 16U) == 0);

    if (outPlain != NULL && rPlainLen > 0U) {
        memcpy(outPlain, &g_tx[14], rPlainLen);
        client_v2_crypt(p_cli->encKey, 0x02U, rCtr, outPlain, rPlainLen);
    }
    if (outPlainLen != NULL) { *outPlainLen = rPlainLen; }
    return g_tx[7];
}

/* ------------------------------------------------------------------ tests */

static void test_v2_negotiation(void)
{
    ClientSession_t cli;
    setup_mtu(512U, "admin");

    /* 32-byte legacy AUTH_VERIFY gives 1-byte response. */
    CHECK_EQ(client_login_v2(&g_srv, &cli, "admin", 0xFFU), PROT_STATUS_OK);
    CHECK(!cli.v2Active);

    /* 33-byte AUTH_VERIFY with framingRequest=0 gives 1-byte response. */
    CHECK_EQ(client_login_v2(&g_srv, &cli, "admin", 0U), PROT_STATUS_OK);
    CHECK(!cli.v2Active);

    /* Wrong proof with framingRequest=1 fails and does not enable v2. */
    CHECK_EQ(client_login_v2(&g_srv, &cli, "wrong", 1U), PROT_STATUS_ERR_AUTH);
    CHECK(!g_srv.framingV2);

    /* Valid proof with framingRequest=1 activates v2 and returns [1, 1]. */
    CHECK_EQ(client_login_v2(&g_srv, &cli, "admin", 1U), PROT_STATUS_OK);
    CHECK(cli.v2Active);
    CHECK(g_srv.framingV2);

    /* No password set: framingRequest=1 returns 1-byte legacy response (no key). */
    setup_mtu(512U, "");
    CHECK_EQ(client_login_v2(&g_srv, &cli, "", 1U), PROT_STATUS_OK);
    CHECK(!cli.v2Active);
    CHECK(!g_srv.framingV2);
}

static void test_v2_round_trip_and_limits(void)
{
    ClientSession_t cli;
    setup_mtu(512U, "secret");
    CHECK_EQ(client_login_v2(&g_srv, &cli, "secret", 1U), PROT_STATUS_OK);

    uint8_t resp[PROT_MAX_PAYLOAD_BYTES];
    uint16_t rLen = 0U;
    bool wasV2 = false;

    /* 0-byte plaintext request (VM_STATUS) -> 32-byte encrypted response. */
    CHECK_EQ(client_send_v2(&g_srv, &cli, PROT_OP_VM_STATUS, NULL, 0U, resp, &rLen, &wasV2), PROT_STATUS_OK);
    CHECK(wasV2);
    CHECK_EQ(rLen, 32U);

    /* Multi-block (> 32 B) request and response via SLOT_WRITE_BATCH + SLOT_READ_BATCH. */
    uint8_t wReq[2 + 12 * 6];
    wReq[0] = 12U; wReq[1] = 0U;
    for (uint16_t i = 0U; i < 12U; i++) {
        uint16_t off = (uint16_t)(2U + i * 6U);
        wReq[off] = (uint8_t)i; wReq[off + 1] = 0U;
        uint32_t val = 0x1000U + i * 17U;
        memcpy(&wReq[off + 2], &val, 4U);
    }
    CHECK_EQ(client_send_v2(&g_srv, &cli, PROT_OP_SLOT_WRITE_BATCH, wReq, sizeof(wReq), resp, &rLen, &wasV2),
             PROT_STATUS_OK);
    CHECK(wasV2);
    CHECK_EQ(rLen, 2U);
    CHECK_EQ((uint16_t)(resp[0] | (resp[1] << 8)), 12U);

    uint8_t rReq[2 + 12 * 2];
    rReq[0] = 12U; rReq[1] = 0U;
    for (uint16_t i = 0U; i < 12U; i++) {
        rReq[2 + i * 2] = (uint8_t)i;
        rReq[3 + i * 2] = 0U;
    }
    CHECK_EQ(client_send_v2(&g_srv, &cli, PROT_OP_SLOT_READ_BATCH, rReq, sizeof(rReq), resp, &rLen, &wasV2),
             PROT_STATUS_OK);
    CHECK(wasV2);
    CHECK_EQ(rLen, (uint16_t)(2U + 12U * 6U));
    for (uint16_t i = 0U; i < 12U; i++) {
        uint16_t off = (uint16_t)(2U + i * 6U);
        CHECK_EQ((uint16_t)(resp[off] | (resp[off + 1] << 8)), i);
        uint32_t val;
        memcpy(&val, &resp[off + 2], 4U);
        CHECK_EQ(val, 0x1000U + i * 17U);
    }

    /* v2 error response carries PROT_FLAG_MAC | PROT_FLAG_ERROR and valid MAC tag. */
    uint8_t badCtrl = 99U;
    CHECK_EQ(client_send_v2(&g_srv, &cli, PROT_OP_VM_CONTROL, &badCtrl, 1U, resp, &rLen, &wasV2),
             PROT_STATUS_ERR_PARAM);
    CHECK(wasV2);
    CHECK_EQ(rLen, 0U);

    /* UPLOAD_BEGIN maxChunk accounts for 20-byte v2 overhead: 512 - 20 - 4 = 488. */
    uint8_t upBegin[8] = { 0x00U, 0x02U, 0x00U, 0x00U, 0U, 0U, 0U, 0U }; /* 512 B image */
    CHECK_EQ(client_send_v2(&g_srv, &cli, PROT_OP_VM_UPLOAD_BEGIN, upBegin, 8U, resp, &rLen, &wasV2),
             PROT_STATUS_OK);
    CHECK_EQ(rLen, 2U);
    CHECK_EQ((uint16_t)(resp[0] | (resp[1] << 8)), 488U);

    /* Upload a 488-byte chunk + 24-byte chunk so wire payload hits exact 512 B MTU. */
    uint8_t chunk[4 + 488];
    memset(chunk, 0xA5, sizeof(chunk));
    memset(chunk, 0, 4);
    CHECK_EQ(client_send_v2(&g_srv, &cli, PROT_OP_VM_UPLOAD_CHUNK, chunk, sizeof(chunk), resp, &rLen, &wasV2),
             PROT_STATUS_OK);
    CHECK_EQ(read_u32_le(resp), 488U);

    /* Plaintext PING, GET_INFO, AUTH_CHALLENGE allowed while v2 is active (plaintext replies). */
    uint8_t pingReq[4] = { 0x11U, 0x22U, 0x33U, 0x44U };
    CHECK_EQ(client_send_plain(&g_srv, &cli, PROT_OP_PING, pingReq, 4U, resp, &rLen), PROT_STATUS_OK);
    CHECK_EQ(rLen, 8U);
    CHECK(memcmp(resp, pingReq, 4U) == 0);
    CHECK_EQ(client_send_plain(&g_srv, &cli, PROT_OP_GET_INFO, NULL, 0U, resp, &rLen), PROT_STATUS_OK);
    CHECK_EQ(rLen, 48U);
    CHECK_EQ(client_send_plain(&g_srv, &cli, PROT_OP_AUTH_CHALLENGE, NULL, 0U, resp, &rLen), PROT_STATUS_OK);
    CHECK_EQ(rLen, 17U);

    /* Plaintext protected opcode and plaintext AUTH_VERIFY rejected with plaintext ERR_AUTH. */
    CHECK_EQ(client_send_plain(&g_srv, &cli, PROT_OP_VM_STATUS, NULL, 0U, resp, &rLen), PROT_STATUS_ERR_AUTH);
    CHECK((g_tx[2] & PROT_FLAG_MAC) == 0U);
    uint8_t dummyProof[32] = { 0 };
    CHECK_EQ(client_send_plain(&g_srv, &cli, PROT_OP_AUTH_VERIFY, dummyProof, 32U, resp, &rLen), PROT_STATUS_ERR_AUTH);

    /* Legacy FLAG_ENCRYPTED frame rejected on v2 session. */
    uint8_t legFrame[12] = { 0x4DU, 0x50U, 0x14U, 1U, 1U, 0U, PROT_OP_VM_STATUS, 0U, 0U, 0U, 0U, 0U };
    uint16_t lcrc = client_crc16(legFrame, 10U);
    legFrame[10] = (uint8_t)lcrc; legFrame[11] = (uint8_t)(lcrc >> 8);
    PROT_FeedBuffer(&g_srv, legFrame, 12U);
    CHECK_EQ(g_tx[7], PROT_STATUS_ERR_AUTH);

    /* Max plaintext limit = 500 bytes when maxMtuBytes = 520. */
    setup_mtu(PROT_MAX_PAYLOAD_BYTES, "secret");
    CHECK_EQ(client_login_v2(&g_srv, &cli, "secret", 1U), PROT_STATUS_OK);
    CHECK_EQ(client_send_v2(&g_srv, &cli, PROT_OP_VM_UPLOAD_BEGIN, upBegin, 8U, resp, &rLen, &wasV2),
             PROT_STATUS_OK);
    CHECK_EQ((uint16_t)(resp[0] | (resp[1] << 8)), PROT_V2_MAX_PLAINTEXT_BYTES - 4U);

    /* 500-byte plaintext SLOT_WRITE_BATCH (count=83 -> 2 + 83*6 = 500 bytes) round-trips cleanly. */
    uint8_t maxPl[PROT_V2_MAX_PLAINTEXT_BYTES];
    maxPl[0] = 83U; maxPl[1] = 0U;
    for (uint16_t i = 0U; i < 83U; i++) {
        uint16_t off = (uint16_t)(2U + i * 6U);
        maxPl[off] = (uint8_t)i; maxPl[off + 1] = 0U;
        uint32_t v = i + 100U;
        memcpy(&maxPl[off + 2], &v, 4U);
    }
    CHECK_EQ(client_send_v2(&g_srv, &cli, PROT_OP_SLOT_WRITE_BATCH, maxPl, sizeof(maxPl), resp, &rLen, &wasV2),
             PROT_STATUS_OK);
    CHECK(wasV2);
    CHECK_EQ((uint16_t)(resp[0] | (resp[1] << 8)), 83U);

    /* SLOT_READ_BATCH of 90 slots caps at <= 500 bytes plaintext (83 slots = 500 B). */
    uint8_t rBig[2 + 90 * 2];
    rBig[0] = 90U; rBig[1] = 0U;
    for (uint16_t i = 0U; i < 90U; i++) { rBig[2 + i * 2] = (uint8_t)i; rBig[3 + i * 2] = 0U; }
    CHECK_EQ(client_send_v2(&g_srv, &cli, PROT_OP_SLOT_READ_BATCH, rBig, sizeof(rBig), resp, &rLen, &wasV2),
             PROT_STATUS_OK);
    CHECK(wasV2);
    CHECK(rLen <= PROT_V2_MAX_PLAINTEXT_BYTES);
    CHECK_EQ((uint16_t)(resp[0] | (resp[1] << 8)), 83U);

    /* Password change via UNIT_CONFIG_SET keeps caller's v2 session alive, logs out other. */
    g_other.authValid = true;
    uint8_t ucfg[84] = { 0 };
    ucfg[16] = 1U;
    memcpy(&ucfg[38], "newpass999", 10U);
    CHECK_EQ(client_send_v2(&g_srv, &cli, PROT_OP_UNIT_CONFIG_SET, ucfg, sizeof(ucfg), resp, &rLen, &wasV2),
             PROT_STATUS_OK);
    CHECK(wasV2);
    CHECK_EQ(resp[0], 1U);
    CHECK(!g_other.authValid);
    CHECK_EQ(client_send_v2(&g_srv, &cli, PROT_OP_VM_STATUS, NULL, 0U, resp, &rLen, &wasV2), PROT_STATUS_OK);
    CHECK(wasV2);
}

static void feed_modified_crc(uint8_t *frame, uint16_t frameLen)
{
    uint16_t crc = client_crc16(frame, (uint16_t)(frameLen - 2U));
    frame[frameLen - 2U] = (uint8_t)(crc & 0xFFU);
    frame[frameLen - 1U] = (uint8_t)(crc >> 8U);
    PROT_FeedBuffer(&g_srv, frame, frameLen);
}

static void test_v2_tamper_and_replay(void)
{
    ClientSession_t cli;
    setup_mtu(512U, "admin");

    /* v2 frame before negotiation -> ERR_AUTH. */
    ClientSession_t fake;
    memset(&fake, 0, sizeof(fake));
    fake.nextSeq = 1U;
    uint8_t frame[PROT_MAX_FRAME_BYTES];
    uint16_t flen = client_build_v2_frame(&fake, 1U, PROT_OP_VM_STATUS, 1U, NULL, 0U, frame);
    PROT_FeedBuffer(&g_srv, frame, flen);
    CHECK_EQ(g_tx[7], PROT_STATUS_ERR_AUTH);

    CHECK_EQ(client_login_v2(&g_srv, &cli, "admin", 1U), PROT_STATUS_OK);
    uint8_t resp[64];
    uint16_t rLen = 0U;
    bool wasV2 = false;

    /* Advance ctr to 1 and 2. */
    CHECK_EQ(client_send_v2(&g_srv, &cli, PROT_OP_VM_STATUS, NULL, 0U, resp, &rLen, &wasV2), PROT_STATUS_OK);
    uint8_t ctrl = PROT_CTRL_START;
    CHECK_EQ(client_send_v2(&g_srv, &cli, PROT_OP_VM_CONTROL, &ctrl, 1U, resp, &rLen, &wasV2), PROT_STATUS_OK);
    CHECK_EQ(g_srv.v2LastCtr, 2U);

    /* Wrong tag (flip bit in tag, fix CRC) -> ERR_AUTH, v2LastCtr stays 2. */
    flen = client_build_v2_frame(&cli, 1U, PROT_OP_VM_STATUS, 3U, NULL, 0U, frame);
    frame[14] ^= 0x01U;
    feed_modified_crc(frame, flen);
    CHECK_EQ(g_tx[7], PROT_STATUS_ERR_AUTH);
    CHECK((g_tx[2] & PROT_FLAG_MAC) == 0U);
    CHECK_EQ(g_srv.v2LastCtr, 2U);

    /* Replayed ctr (2) and ctr (0) -> ERR_AUTH, no state change. */
    flen = client_build_v2_frame(&cli, 1U, PROT_OP_VM_STATUS, 2U, NULL, 0U, frame);
    PROT_FeedBuffer(&g_srv, frame, flen);
    CHECK_EQ(g_tx[7], PROT_STATUS_ERR_AUTH);
    flen = client_build_v2_frame(&cli, 1U, PROT_OP_VM_STATUS, 0U, NULL, 0U, frame);
    PROT_FeedBuffer(&g_srv, frame, flen);
    CHECK_EQ(g_tx[7], PROT_STATUS_ERR_AUTH);
    CHECK_EQ(g_srv.v2LastCtr, 2U);

    /* Tampered header bytes (seqId, stationId, opcode, status) -> ERR_AUTH, no state change. */
    uint8_t hdrIdx[4] = { 4U, 3U, 6U, 7U };
    for (int i = 0; i < 4; i++) {
        flen = client_build_v2_frame(&cli, 1U, PROT_OP_VM_STATUS, 3U, NULL, 0U, frame);
        frame[hdrIdx[i]] ^= 0x01U;
        feed_modified_crc(frame, flen);
        CHECK_EQ(g_tx[7], PROT_STATUS_ERR_AUTH);
        CHECK_EQ(g_srv.v2LastCtr, 2U);
    }

    /* Tampered ciphertext byte -> ERR_AUTH, VM state unchanged. */
    uint8_t stopAct = PROT_CTRL_STOP;
    flen = client_build_v2_frame(&cli, 1U, PROT_OP_VM_CONTROL, 3U, &stopAct, 1U, frame);
    frame[14] ^= 0x80U;
    feed_modified_crc(frame, flen);
    CHECK_EQ(g_tx[7], PROT_STATUS_ERR_AUTH);
    CHECK_EQ(g_vm.runState, VM_STATE_RUNNING);
    CHECK_EQ(g_srv.v2LastCtr, 2U);

    /* Truncated v2 frame (payloadLen = 19) -> ERR_AUTH. */
    uint8_t shortV2[10 + 19 + 2];
    memset(shortV2, 0, sizeof(shortV2));
    shortV2[0] = 0x4DU; shortV2[1] = 0x50U; shortV2[2] = 0x10U | PROT_FLAG_MAC;
    shortV2[3] = 1U; shortV2[4] = 9U; shortV2[6] = PROT_OP_VM_STATUS; shortV2[8] = 19U;
    feed_modified_crc(shortV2, sizeof(shortV2));
    CHECK_EQ(g_tx[7], PROT_STATUS_ERR_AUTH);

    /* PROT_FLAG_MAC | PROT_FLAG_ENCRYPTED together -> ERR_AUTH. */
    flen = client_build_v2_frame(&cli, 1U, PROT_OP_VM_STATUS, 3U, NULL, 0U, frame);
    frame[2] |= PROT_FLAG_ENCRYPTED;
    feed_modified_crc(frame, flen);
    CHECK_EQ(g_tx[7], PROT_STATUS_ERR_AUTH);

    /* Legitimate next ctr (3) still works cleanly. */
    cli.nextCtr = 3U;
    CHECK_EQ(client_send_v2(&g_srv, &cli, PROT_OP_VM_STATUS, NULL, 0U, resp, &rLen, &wasV2), PROT_STATUS_OK);
    CHECK(wasV2);
    CHECK_EQ(g_srv.v2LastCtr, 3U);
}

static void test_v2_ctr_exhaustion(void)
{
    ClientSession_t cli;
    setup_mtu(512U, "admin");
    CHECK_EQ(client_login_v2(&g_srv, &cli, "admin", 1U), PROT_STATUS_OK);

    uint8_t resp[64];
    uint16_t rLen = 0U;
    bool wasV2 = false;

    cli.nextCtr = 0xFFFFFFFEU;
    CHECK_EQ(client_send_v2(&g_srv, &cli, PROT_OP_VM_STATUS, NULL, 0U, resp, &rLen, &wasV2), PROT_STATUS_OK);
    CHECK(wasV2);

    /* 0xFFFFFFFF succeeds and responds, then logs out the session. */
    CHECK_EQ(client_send_v2(&g_srv, &cli, PROT_OP_VM_STATUS, NULL, 0U, resp, &rLen, &wasV2), PROT_STATUS_OK);
    CHECK(wasV2);
    CHECK(!g_srv.authValid);
    CHECK(!g_srv.framingV2);

    /* Any subsequent v2 or plaintext protected command is rejected until re-login. */
    cli.nextCtr = 0xFFFFFFFFU;
    CHECK_EQ(client_send_v2(&g_srv, &cli, PROT_OP_VM_STATUS, NULL, 0U, resp, &rLen, &wasV2), PROT_STATUS_ERR_AUTH);
    CHECK(!wasV2);
    CHECK_EQ(client_send_plain(&g_srv, &cli, PROT_OP_VM_STATUS, NULL, 0U, resp, &rLen), PROT_STATUS_ERR_AUTH);

    /* Re-login resets ctr back to 1. */
    CHECK_EQ(client_login_v2(&g_srv, &cli, "admin", 1U), PROT_STATUS_OK);
    CHECK_EQ(client_send_v2(&g_srv, &cli, PROT_OP_VM_STATUS, NULL, 0U, resp, &rLen, &wasV2), PROT_STATUS_OK);
    CHECK(wasV2);
}

static void test_v2_legacy_client_still_works(void)
{
    ClientSession_t cli;
    setup_mtu(512U, "admin");
    CHECK_EQ(client_login_v2(&g_srv, &cli, "admin", 0xFFU), PROT_STATUS_OK);
    CHECK(!cli.v2Active);

    /* Plaintext works on legacy session. */
    uint8_t resp[64];
    uint16_t rLen = 0U;
    CHECK_EQ(client_send_plain(&g_srv, &cli, PROT_OP_VM_STATUS, NULL, 0U, resp, &rLen), PROT_STATUS_OK);
    CHECK_EQ(rLen, 32U);

    /* Legacy XOR encryption (0x04) works on legacy session. */
    uint8_t frame[16];
    uint16_t seq = cli.nextSeq++;
    frame[0] = 0x4DU; frame[1] = 0x50U; frame[2] = 0x10U | PROT_FLAG_ENCRYPTED; frame[3] = 1U;
    frame[4] = (uint8_t)seq; frame[5] = (uint8_t)(seq >> 8);
    frame[6] = PROT_OP_VM_CONTROL; frame[7] = 0U; frame[8] = 1U; frame[9] = 0U;
    frame[10] = PROT_CTRL_START;
    prot_crypt_payload(cli.sessionKey, seq, 0x01U, &frame[10], 1U);
    uint16_t crc = client_crc16(frame, 11U);
    frame[11] = (uint8_t)crc; frame[12] = (uint8_t)(crc >> 8);
    PROT_FeedBuffer(&g_srv, frame, 13U);
    CHECK_EQ(g_tx[7], PROT_STATUS_OK);
    CHECK_EQ(g_tx[2], (uint8_t)(0x10U | PROT_FLAG_RESPONSE | PROT_FLAG_ENCRYPTED));
    CHECK_EQ(g_vm.runState, VM_STATE_RUNNING);
}

/* A client restarted during a v2 session (USB/RS485 keep the session) can log in again. */
static void test_v2_relogin_after_client_restart(void)
{
    ClientSession_t cli;
    setup_mtu(512U, "admin");
    CHECK_EQ(client_login_v2(&g_srv, &cli, "admin", 1U), PROT_STATUS_OK);
    CHECK(cli.v2Active);
    CHECK(g_srv.framingV2);

    ClientSession_t again;
    CHECK_EQ(client_login_v2(&g_srv, &again, "admin", 1U), PROT_STATUS_OK);
    CHECK(again.v2Active);
    uint8_t resp[64];
    uint16_t rLen = 0U;
    CHECK_EQ(client_send_v2(&g_srv, &again, PROT_OP_VM_STATUS, NULL, 0U, resp, &rLen, NULL), PROT_STATUS_OK);

    /* An old client (no framing byte) also gets back in and drops the server to legacy. */
    ClientSession_t old;
    CHECK_EQ(client_login_v2(&g_srv, &old, "admin", 0xFFU), PROT_STATUS_OK);
    CHECK(!old.v2Active);
    CHECK(!g_srv.framingV2);
    CHECK_EQ(client_send_plain(&g_srv, &old, PROT_OP_VM_STATUS, NULL, 0U, resp, &rLen), PROT_STATUS_OK);

    /* A wrong password on a live v2 session leaves that session working. */
    CHECK_EQ(client_login_v2(&g_srv, &cli, "admin", 1U), PROT_STATUS_OK);
    ClientSession_t bad;
    CHECK_EQ(client_login_v2(&g_srv, &bad, "wrong", 1U), PROT_STATUS_ERR_AUTH);
    CHECK(g_srv.framingV2);
    CHECK_EQ(client_send_v2(&g_srv, &cli, PROT_OP_VM_STATUS, NULL, 0U, resp, &rLen, NULL), PROT_STATUS_OK);
}

static void check_hex(const uint8_t *buf, size_t len, const char *expectHex)
{
    char got[PROT_MAX_FRAME_BYTES * 2U + 1U];
    for (size_t i = 0U; i < len; i++) {
        snprintf(got + (i * 2U), 3U, "%02x", buf[i]);
    }
    if (strcmp(got, expectHex) != 0) {
        fprintf(stderr, "HEX MISMATCH:\n  got: %s\n  exp: %s\n", got, expectHex);
    }
    CHECK(strcmp(got, expectHex) == 0);
}

static void test_v2_fixed_vectors(void)
{
    ClientSession_t cli;
    setup_mtu(512U, "testpass");
    for (uint8_t i = 0U; i < 16U; i++) { g_fixedChallenge[i] = i; }
    g_useFixedChallenge = true;

    CHECK_EQ(client_login_v2(&g_srv, &cli, "testpass", 1U), PROT_STATUS_OK);

    /* Vector 1: key derivation from password="testpass", challenge=00..0f. */
    check_hex(cli.sessionKey, 32U,
              "1f56a75c91009b16111eb91ca00be4768798d7855155883e634915a585723441");
    check_hex(cli.macKey, 32U,
              "fdaafe9d0c422c17cfbf763df6de6c267a0ff3a747f962688ff1959228306445");
    check_hex(cli.encKey, 32U,
              "8e3497237738d9ada3bd859fe7fa19f1f279eaa49b443f35fa388359ce49c4eb");

    /* Vector 2: 1-byte VM_CONTROL(START) request & 2-byte response at seqId=0x002A, ctr=1. */
    cli.nextSeq = 0x002AU;
    cli.nextCtr = 1U;
    uint8_t reqPlain = PROT_CTRL_START;
    uint8_t reqFrame[PROT_MAX_FRAME_BYTES];
    uint16_t reqLen = client_build_v2_frame(&cli, 1U, PROT_OP_VM_CONTROL, 1U, &reqPlain, 1U, reqFrame);
    CHECK_EQ(reqLen, 33U);
    check_hex(reqFrame, reqLen,
              "4d5018012a0011001500010000004be0bf50bc4a8ef1aa9770c60f27c57bee09c2");

    PROT_FeedBuffer(&g_srv, reqFrame, reqLen);
    CHECK_EQ(g_txLen, 34U);
    check_hex(g_tx, g_txLen,
              "4d5019012a0011001600010000006d0533cacc9fdbf46b7fa1ec2c2dff9271bb175d");

    /* Vector 3: Multi-block (>32 B) 38-byte plaintext SLOT_WRITE_BATCH at seqId=0x002B, ctr=2. */
    uint8_t batchPlain38[38];
    batchPlain38[0] = 6U; batchPlain38[1] = 0U;
    for (uint16_t i = 0U; i < 6U; i++) {
        batchPlain38[2 + i * 6] = (uint8_t)i;
        batchPlain38[3 + i * 6] = 0U;
        uint32_t v = 0x11223344U + i;
        memcpy(&batchPlain38[4 + i * 6], &v, 4U);
    }
    reqLen = client_build_v2_frame(&cli, 1U, PROT_OP_SLOT_WRITE_BATCH, 2U,
                                   batchPlain38, sizeof(batchPlain38), reqFrame);
    CHECK_EQ(reqLen, 70U);
    check_hex(reqFrame, reqLen,
              "4d5018012b0033003a00020000001735930e2c5b17a9455788b18333820edddadd74"
              "bd2ff6ebc6ba29708a6834068ae2104403fb8c381cce94c6ab11f310fb09f9ec4b850500");

    PROT_FeedBuffer(&g_srv, reqFrame, reqLen);
    CHECK_EQ(g_txLen, 34U);
    check_hex(g_tx, g_txLen,
              "4d5019012b0033001600020000003cefded6ac2255325978ce936e1017c509a001f2");
}

int main(void)
{
    RUN(test_v2_negotiation);
    RUN(test_v2_round_trip_and_limits);
    RUN(test_v2_tamper_and_replay);
    RUN(test_v2_ctr_exhaustion);
    RUN(test_v2_legacy_client_still_works);
    RUN(test_v2_relogin_after_client_restart);
    RUN(test_v2_fixed_vectors);
    return TEST_EXIT();
}
