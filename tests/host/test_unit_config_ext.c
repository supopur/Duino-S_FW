/* Host tests for UNIT_CONFIG (0x51/0x52) and UNIT_CONFIG_EXT (0x59/0x5A) in Core/Src/mara_prot.c. */
#include "../../Core/Src/mara_prot.c"
#include "test.h"

/* ------------------------------------------------------------------ VM stubs */

VmRunState_t VM_GetState(const VmInstance_t *p_vm) { return p_vm->runState; }
VmStatus_t VM_SetState(VmInstance_t *p_vm, VmRunState_t s) { p_vm->runState = s; return VM_OK; }
VmStatus_t VM_Reset(VmInstance_t *p_vm) { (void)p_vm; return VM_OK; }
VmStatus_t VM_LoadImage(VmInstance_t *p_vm, const uint8_t *p, uint32_t n) { (void)p_vm; (void)p; (void)n; return VM_OK; }
uint32_t VM_CalcCrc32(const uint8_t *p, uint32_t n) { (void)p; (void)n; return 0U; }
uint8_t VM_GetSlotSize(uint16_t slotId) { (void)slotId; return 0U; }
uint8_t VM_ReadSlotRaw(const VmInstance_t *p_vm, uint16_t slotId, uint8_t *p_out) { (void)p_vm; (void)slotId; (void)p_out; return 0U; }
uint8_t VM_WriteSlotRaw(VmInstance_t *p_vm, uint16_t slotId, const uint8_t *p_in) { (void)p_vm; (void)slotId; (void)p_in; return 0U; }

/* ------------------------------------------------------------------ harness */

static VmInstance_t   g_vm;
static ProtInstance_t g_usb;
static ProtInstance_t g_tcp;
static ProtInstance_t g_rs485;
static uint8_t        g_tx[PROT_MAX_FRAME_BYTES];
static uint16_t       g_txLen;
static int            g_txCount;
static uint16_t       g_seq = 1U;
static bool           g_saveShouldFail;
static char           g_savedPw[PROT_MAX_PASSWORD_BYTES + 1U];
static char           g_savedPin[PROT_MAX_PIN_BYTES + 1U];
static ProtUnitConfigExt_t g_savedExt;

static uint32_t now_ms(void) { return 1000U; }
static bool tx(const uint8_t *p, uint16_t n) { memcpy(g_tx, p, n); g_txLen = n; g_txCount++; return true; }
static uint32_t rng(void) { static uint32_t r = 0x5555U; r = r * 1103515245U + 12345U; return r; }

static void sync_all_except_caller(void)
{
    ProtInstance_t *all[3] = { &g_usb, &g_tcp, &g_rs485 };
    for (int i = 0; i < 3; i++) {
        all[i]->unitConfigExt = g_savedExt;
        strcpy(all[i]->password, g_savedPw);
        strcpy(all[i]->operatorPin, g_savedPin);
        all[i]->authRequired = (g_savedPw[0] != '\0');
        PROT_Logout(all[i]);
    }
}

static bool cb_cfg_saved(const ProtUnitConfig_t *p_cfg, const char *p_pw)
{
    (void)p_cfg;
    bool pwChanged = (strcmp(g_savedPw, p_pw) != 0);
    strcpy(g_savedPw, p_pw);
    if (pwChanged) {
        sync_all_except_caller();
    }
    return !g_saveShouldFail;
}

static bool cb_ext_saved(const ProtUnitConfigExt_t *p_ext,
                         const char *p_pw, bool changePw,
                         const char *p_pin, bool changePin)
{
    g_savedExt = *p_ext;
    bool pwChanged = false;
    if (changePw && p_pw != NULL) {
        pwChanged = (strcmp(g_savedPw, p_pw) != 0);
        strcpy(g_savedPw, p_pw);
    }
    if (changePin && p_pin != NULL) {
        strcpy(g_savedPin, p_pin);
    }
    if (pwChanged) {
        sync_all_except_caller();
    } else {
        ProtInstance_t *all[3] = { &g_usb, &g_tcp, &g_rs485 };
        for (int i = 0; i < 3; i++) {
            all[i]->unitConfigExt = g_savedExt;
            strcpy(all[i]->operatorPin, g_savedPin);
        }
    }
    return !g_saveShouldFail;
}

static void setup(const char *pw)
{
    memset(&g_vm, 0, sizeof(g_vm));
    memset(&g_savedExt, 0, sizeof(g_savedExt));
    g_savedExt.layoutVersion = PROT_UNIT_CONFIG_EXT_VER;
    strcpy(g_savedPw, pw);
    g_savedPin[0] = '\0';
    g_saveShouldFail = false;

    ProtTransport_t t;
    memset(&t, 0, sizeof(t));
    t.maxMtuBytes           = 512U;
    t.stationId             = 1U;
    t.tx_send               = tx;
    t.get_uptime_ms         = now_ms;
    t.rng_next              = rng;
    t.p_password            = g_savedPw;
    t.unit_config_saved     = cb_cfg_saved;
    t.unit_config_ext_saved = cb_ext_saved;

    t.kind = PROT_TRANSPORT_USB_CDC; PROT_Init(&g_usb, &g_vm, &t);
    t.kind = PROT_TRANSPORT_TCP_IP;  PROT_Init(&g_tcp, &g_vm, &t);
    t.kind = PROT_TRANSPORT_RS485;   PROT_Init(&g_rs485, &g_vm, &t);
    s_uploadOwner = NULL;
    g_txCount = 0;
}

static int req(ProtInstance_t *p, uint8_t op, const uint8_t *pl, uint16_t len)
{
    uint8_t f[PROT_MAX_FRAME_BYTES];
    uint16_t seq = g_seq++;
    f[0] = PROT_MAGIC_0; f[1] = PROT_MAGIC_1; f[2] = PROT_VERSION_1; f[3] = p->transport.stationId;
    f[4] = (uint8_t)seq; f[5] = (uint8_t)(seq >> 8); f[6] = op; f[7] = 0U;
    f[8] = (uint8_t)len; f[9] = (uint8_t)(len >> 8);
    if (len > 0U) { memcpy(&f[10], pl, len); }
    uint16_t crc = PROT_CalcCrc16(f, (uint16_t)(10U + len));
    f[10 + len] = (uint8_t)crc; f[11 + len] = (uint8_t)(crc >> 8);
    int before = g_txCount;
    PROT_FeedBuffer(p, f, (uint16_t)(12U + len));
    return (g_txCount == before) ? -1 : g_tx[7];
}

static int login(ProtInstance_t *p, const char *pw)
{
    if (req(p, PROT_OP_AUTH_CHALLENGE, NULL, 0U) != PROT_STATUS_OK) { return -2; }
    uint8_t ch[16], key[32], proof[32];
    memcpy(ch, &g_tx[11], 16U);
    MaraSha256_Two((const uint8_t *)pw, strlen(pw), ch, 16U, key);
    MaraSha256_Two(key, 32U, ch, 16U, proof);
    return req(p, PROT_OP_AUTH_VERIFY, proof, 32U);
}

/* ------------------------------------------------------------------ tests */

static void test_ext_auth_and_defaults(void)
{
    setup("admin");
    CHECK_EQ(req(&g_tcp, PROT_OP_UNIT_CONFIG_EXT_GET, NULL, 0U), PROT_STATUS_ERR_AUTH);
    CHECK_EQ(req(&g_tcp, PROT_OP_UNIT_CONFIG_EXT_SET, (const uint8_t[64]){1U}, 64U), PROT_STATUS_ERR_AUTH);

    CHECK_EQ(login(&g_tcp, "admin"), PROT_STATUS_OK);
    CHECK_EQ(req(&g_tcp, PROT_OP_UNIT_CONFIG_EXT_GET, NULL, 0U), PROT_STATUS_OK);
    CHECK_EQ(read_u16_le(&g_tx[8]), PROT_UNIT_CONFIG_EXT_BYTES);
    const uint8_t *pl = &g_tx[10];
    CHECK_EQ(pl[0], 1U);
    CHECK_EQ(pl[1], 0U);
    CHECK_EQ((int16_t)read_u16_le(&pl[2]), 0);
    CHECK_EQ(pl[4] | pl[5] | pl[6] | pl[7], 0U);
    CHECK_EQ(pl[8], PROT_CFGX_GET_HAS_PW);
    for (int i = 9; i < 64; i++) { CHECK_EQ(pl[i], 0U); }
}

static void test_ext_set_32byte_password_pin_tz_dns(void)
{
    setup("admin");
    CHECK_EQ(login(&g_usb, "admin"), PROT_STATUS_OK);
    CHECK_EQ(login(&g_tcp, "admin"), PROT_STATUS_OK);

    uint8_t setPl[64];
    memset(setPl, 0, sizeof(setPl));
    setPl[0] = 1U;
    setPl[1] = PROT_DST_EU;
    write_u16_le(&setPl[2], (uint16_t)(int16_t)60);
    setPl[4] = 8U; setPl[5] = 8U; setPl[6] = 8U; setPl[7] = 8U;
    setPl[8] = PROT_CFGX_SET_PW | PROT_CFGX_SET_PIN | PROT_CFGX_SET_TZ | PROT_CFGX_SET_DNS;
    const char *pw32 = "0123456789abcdefghijklmnopqrstuv"; /* exact 32 bytes, no NUL in field */
    memcpy(&setPl[10], pw32, 32U);
    memcpy(&setPl[42], "9876543210123456", 16U); /* exact 16 bytes */

    CHECK_EQ(req(&g_usb, PROT_OP_UNIT_CONFIG_EXT_SET, setPl, sizeof(setPl)), PROT_STATUS_OK);

    /* Caller (USB) stays logged in; TCP was logged out and needs the full 32-byte password. */
    CHECK_EQ(req(&g_usb, PROT_OP_UNIT_CONFIG_EXT_GET, NULL, 0U), PROT_STATUS_OK);
    const uint8_t *pl = &g_tx[10];
    CHECK_EQ(pl[1], PROT_DST_EU);
    CHECK_EQ((int16_t)read_u16_le(&pl[2]), 60);
    CHECK_EQ(pl[4], 8U); CHECK_EQ(pl[7], 8U);
    CHECK_EQ(pl[8], PROT_CFGX_GET_HAS_PW | PROT_CFGX_GET_HAS_PIN);
    for (int i = 10; i < 64; i++) { CHECK_EQ(pl[i], 0U); }

    CHECK_EQ(req(&g_tcp, PROT_OP_VM_STATUS, NULL, 0U), PROT_STATUS_ERR_AUTH);
    CHECK_EQ(login(&g_tcp, "0123456789abcdefghijklmnopqrstu"), PROT_STATUS_ERR_AUTH);
    CHECK_EQ(login(&g_tcp, pw32), PROT_STATUS_OK);
    CHECK_EQ(strcmp(g_savedPin, "9876543210123456"), 0);

    /* Selective update: only DNS changed (negative TZ test next). */
    memset(setPl, 0, sizeof(setPl));
    setPl[0] = 1U;
    setPl[1] = 99U;                                /* ignored because TZ bit not set */
    write_u16_le(&setPl[2], (uint16_t)(int16_t)999);
    setPl[4] = 1U; setPl[5] = 1U; setPl[6] = 1U; setPl[7] = 1U;
    setPl[8] = PROT_CFGX_SET_DNS;
    CHECK_EQ(req(&g_tcp, PROT_OP_UNIT_CONFIG_EXT_SET, setPl, sizeof(setPl)), PROT_STATUS_OK);
    CHECK_EQ(g_tcp.unitConfigExt.dstRule, PROT_DST_EU);
    CHECK_EQ(g_tcp.unitConfigExt.utcOffsetMin, 60);
    CHECK_EQ(g_tcp.unitConfigExt.dnsServer[0], 1U);

    /* Negative TZ offset (-300). */
    memset(setPl, 0, sizeof(setPl));
    setPl[0] = 1U;
    setPl[1] = PROT_DST_NONE;
    write_u16_le(&setPl[2], (uint16_t)(int16_t)-300);
    setPl[8] = PROT_CFGX_SET_TZ;
    CHECK_EQ(req(&g_tcp, PROT_OP_UNIT_CONFIG_EXT_SET, setPl, sizeof(setPl)), PROT_STATUS_OK);
    CHECK_EQ(g_tcp.unitConfigExt.utcOffsetMin, -300);

    /* Validation rejects out-of-range offset / bad dstRule / bad layoutVersion / short payload. */
    write_u16_le(&setPl[2], (uint16_t)(int16_t)-721);
    CHECK_EQ(req(&g_tcp, PROT_OP_UNIT_CONFIG_EXT_SET, setPl, sizeof(setPl)), PROT_STATUS_ERR_PARAM);
    write_u16_le(&setPl[2], (uint16_t)(int16_t)841);
    CHECK_EQ(req(&g_tcp, PROT_OP_UNIT_CONFIG_EXT_SET, setPl, sizeof(setPl)), PROT_STATUS_ERR_PARAM);
    write_u16_le(&setPl[2], 0U);
    setPl[1] = 2U;
    CHECK_EQ(req(&g_tcp, PROT_OP_UNIT_CONFIG_EXT_SET, setPl, sizeof(setPl)), PROT_STATUS_ERR_PARAM);
    setPl[1] = 0U; setPl[0] = 2U;
    CHECK_EQ(req(&g_tcp, PROT_OP_UNIT_CONFIG_EXT_SET, setPl, sizeof(setPl)), PROT_STATUS_ERR_PARAM);
    CHECK_EQ(req(&g_tcp, PROT_OP_UNIT_CONFIG_EXT_SET, setPl, 63U), PROT_STATUS_ERR_PARAM);
    CHECK_EQ(g_tcp.unitConfigExt.utcOffsetMin, -300);
}

static void test_password_clear_usb_only_and_legacy_10byte(void)
{
    setup("0123456789abcdefghijklmnopqrstuv");
    CHECK_EQ(login(&g_tcp, "0123456789abcdefghijklmnopqrstuv"), PROT_STATUS_OK);
    CHECK_EQ(login(&g_rs485, "0123456789abcdefghijklmnopqrstuv"), PROT_STATUS_OK);
    CHECK_EQ(login(&g_usb, "0123456789abcdefghijklmnopqrstuv"), PROT_STATUS_OK);

    /* Empty password + bit0 over TCP or RS485 -> ERR_STATE. */
    uint8_t clrExt[64] = { 0 };
    clrExt[0] = 1U;
    clrExt[8] = PROT_CFGX_SET_PW;
    CHECK_EQ(req(&g_tcp, PROT_OP_UNIT_CONFIG_EXT_SET, clrExt, sizeof(clrExt)), PROT_STATUS_ERR_STATE);
    CHECK_EQ(req(&g_rs485, PROT_OP_UNIT_CONFIG_EXT_SET, clrExt, sizeof(clrExt)), PROT_STATUS_ERR_STATE);
    CHECK(g_tcp.authRequired);

    /* Legacy byte-83 clear flag over TCP or RS485 -> ERR_STATE, and unitConfig is NOT mutated. */
    uint8_t leg[84] = { 0 };
    memcpy(&leg[0], "hacked", 6U);
    leg[16] = 9U;
    leg[83] = 0x01U;
    CHECK_EQ(req(&g_tcp, PROT_OP_UNIT_CONFIG_SET, leg, sizeof(leg)), PROT_STATUS_ERR_STATE);
    CHECK_EQ(req(&g_rs485, PROT_OP_UNIT_CONFIG_SET, leg, sizeof(leg)), PROT_STATUS_ERR_STATE);
    CHECK_EQ(g_tcp.unitConfig.stationId, 1U);
    CHECK(strcmp(g_tcp.unitConfig.unitName, "hacked") != 0);

    /* Legacy 10-byte password field sets the full password (truncating prior 32-byte pw to those 10 bytes). */
    memset(leg, 0, sizeof(leg));
    leg[16] = 3U;
    memcpy(&leg[38], "tenbytepw!", 10U);
    CHECK_EQ(req(&g_tcp, PROT_OP_UNIT_CONFIG_SET, leg, sizeof(leg)), PROT_STATUS_OK);
    CHECK_EQ(login(&g_usb, "0123456789abcdefghijklmnopqrstuv"), PROT_STATUS_ERR_AUTH);
    CHECK_EQ(login(&g_usb, "tenbytepw!"), PROT_STATUS_OK);

    /* Clearing via legacy byte-83 over USB CDC succeeds. */
    memset(leg, 0, sizeof(leg));
    leg[16] = 3U;
    leg[83] = 0x01U;
    CHECK_EQ(req(&g_usb, PROT_OP_UNIT_CONFIG_SET, leg, sizeof(leg)), PROT_STATUS_OK);
    CHECK(!g_usb.authRequired);
    CHECK(!g_tcp.authRequired);

    /* Set password back, then clear via 0x5A over USB CDC. */
    memset(clrExt, 0, sizeof(clrExt));
    clrExt[0] = 1U;
    clrExt[8] = PROT_CFGX_SET_PW;
    memcpy(&clrExt[10], "secret", 6U);
    CHECK_EQ(req(&g_usb, PROT_OP_UNIT_CONFIG_EXT_SET, clrExt, sizeof(clrExt)), PROT_STATUS_OK);
    CHECK(g_tcp.authRequired);
    memset(&clrExt[10], 0, 32U);
    CHECK_EQ(req(&g_usb, PROT_OP_UNIT_CONFIG_EXT_SET, clrExt, sizeof(clrExt)), PROT_STATUS_OK);
    CHECK(!g_tcp.authRequired);

    /* Storage failure returns ERR_STORAGE. */
    g_saveShouldFail = true;
    CHECK_EQ(req(&g_usb, PROT_OP_UNIT_CONFIG_EXT_SET, clrExt, sizeof(clrExt)), PROT_STATUS_ERR_STORAGE);
}

int main(void)
{
    RUN(test_ext_auth_and_defaults);
    RUN(test_ext_set_32byte_password_pin_tz_dns);
    RUN(test_password_clear_usb_only_and_legacy_10byte);
    return TEST_EXIT();
}
