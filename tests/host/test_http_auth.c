/* Host tests for Core/Src/http_auth.c (opcode whitelist, PIN check, nonce table, X-Admin-Auth MAC). */
#include "http_auth.h"
#include "mara_prot.h"
#include "test.h"
#include <string.h>

static void test_opcode_whitelist(void)
{
    CHECK_EQ(HTTP_AuthClassifyOpcode(PROT_OP_PING),             HTTP_MARA_OPEN);
    CHECK_EQ(HTTP_AuthClassifyOpcode(PROT_OP_GET_INFO),         HTTP_MARA_OPEN);
    CHECK_EQ(HTTP_AuthClassifyOpcode(PROT_OP_VM_STATUS),        HTTP_MARA_OPEN);
    CHECK_EQ(HTTP_AuthClassifyOpcode(PROT_OP_SLOT_READ_BATCH),  HTTP_MARA_OPEN);
    CHECK_EQ(HTTP_AuthClassifyOpcode(PROT_OP_WATCH_SUBSCRIBE),  HTTP_MARA_OPEN);
    CHECK_EQ(HTTP_AuthClassifyOpcode(PROT_OP_WATCH_POLL),       HTTP_MARA_OPEN);
    CHECK_EQ(HTTP_AuthClassifyOpcode(PROT_OP_RTC_GET),          HTTP_MARA_OPEN);

    CHECK_EQ(HTTP_AuthClassifyOpcode(PROT_OP_SLOT_WRITE_BATCH), HTTP_MARA_OPERATOR);

    CHECK_EQ(HTTP_AuthClassifyOpcode(PROT_OP_VM_CONTROL),       HTTP_MARA_ADMIN);
    CHECK_EQ(HTTP_AuthClassifyOpcode(PROT_OP_RTC_SET),          HTTP_MARA_ADMIN);
    CHECK_EQ(HTTP_AuthClassifyOpcode(PROT_OP_UNIT_CONFIG_SET),  HTTP_MARA_ADMIN);
    CHECK_EQ(HTTP_AuthClassifyOpcode(PROT_OP_MODBUS_MAP_SET),   HTTP_MARA_ADMIN);

    CHECK_EQ(HTTP_AuthClassifyOpcode(PROT_OP_AUTH_CHALLENGE),   HTTP_MARA_DENY);
    CHECK_EQ(HTTP_AuthClassifyOpcode(PROT_OP_AUTH_VERIFY),      HTTP_MARA_DENY);
    CHECK_EQ(HTTP_AuthClassifyOpcode(PROT_OP_VM_UPLOAD_BEGIN),  HTTP_MARA_DENY);
    CHECK_EQ(HTTP_AuthClassifyOpcode(PROT_OP_UNIT_CONFIG_GET),  HTTP_MARA_DENY);
    CHECK_EQ(HTTP_AuthClassifyOpcode(PROT_OP_MODBUS_MAP_GET),   HTTP_MARA_DENY);
    CHECK_EQ(HTTP_AuthClassifyOpcode(PROT_OP_MQTT_CONFIG_GET),  HTTP_MARA_DENY);
    CHECK_EQ(HTTP_AuthClassifyOpcode(PROT_OP_MQTT_CONFIG_SET),  HTTP_MARA_DENY);
    CHECK_EQ(HTTP_AuthClassifyOpcode(PROT_OP_UNIT_CONFIG_EXT_GET), HTTP_MARA_DENY);
    CHECK_EQ(HTTP_AuthClassifyOpcode(PROT_OP_UNIT_CONFIG_EXT_SET), HTTP_MARA_DENY);
    CHECK_EQ(HTTP_AuthClassifyOpcode(PROT_OP_FW_ENTER_ROM_DFU), HTTP_MARA_DENY);
}

static void test_operator_pin_check(void)
{
    /* No operator PIN set: admin password is accepted. */
    CHECK(HTTP_AuthCheckPin("admin", "", "admin"));
    CHECK(!HTTP_AuthCheckPin("wrong", "", "admin"));
    CHECK(!HTTP_AuthCheckPin(NULL, "", "admin"));
    CHECK(HTTP_AuthCheckPin("", "", ""));

    /* Operator PIN set: admin password is NOT accepted in X-Hmi-Pin. */
    CHECK(HTTP_AuthCheckPin("1234", "1234", "admin"));
    CHECK(!HTTP_AuthCheckPin("admin", "1234", "admin"));
    CHECK(!HTTP_AuthCheckPin("123", "1234", "admin"));
    CHECK(!HTTP_AuthCheckPin("12345", "1234", "admin"));
}

static void test_nonce_table_single_use_ttl_and_eviction(void)
{
    HttpNonceTable_t tbl;
    HTTP_NonceInit(&tbl);

    uint8_t n1[16] = { 1U };
    uint8_t n2[16] = { 2U };
    HTTP_NonceIssue(&tbl, n1, 1000U);
    HTTP_NonceIssue(&tbl, n2, 1000U);

    /* Single use. */
    CHECK(HTTP_NonceConsume(&tbl, n1, 1500U));
    CHECK(!HTTP_NonceConsume(&tbl, n1, 1500U));

    /* Valid at +29999 ms, expired at +30000 ms. */
    CHECK(!HTTP_NonceConsume(&tbl, n2, 31000U));
    HTTP_NonceIssue(&tbl, n2, 1000U);
    CHECK(HTTP_NonceConsume(&tbl, n2, 30999U));

    /* Tick wraparound across UINT32_MAX. */
    uint8_t nWrap[16] = { 0xAAU };
    HTTP_NonceIssue(&tbl, nWrap, 0xFFFFFFF0U);
    CHECK(HTTP_NonceConsume(&tbl, nWrap, 0x00001000U));

    /* Eviction of oldest when > HTTP_AUTH_NONCE_SLOTS issued. */
    uint8_t first[16] = { 0x10U };
    HTTP_NonceIssue(&tbl, first, 100U);
    for (uint8_t i = 1U; i <= HTTP_AUTH_NONCE_SLOTS; i++) {
        uint8_t nx[16] = { (uint8_t)(0x20U + i) };
        HTTP_NonceIssue(&tbl, nx, 100U + i);
    }
    CHECK(!HTTP_NonceConsume(&tbl, first, 200U));
    uint8_t newest[16] = { (uint8_t)(0x20U + HTTP_AUTH_NONCE_SLOTS) };
    CHECK(HTTP_NonceConsume(&tbl, newest, 200U));
}

static void test_admin_auth_header_and_mac_vector(void)
{
    /* Worked example from MARAPROT.md section 6:
     * adminPassword = "admin", nonce = 00112233445566778899aabbccddeeff,
     * POST /api/mara with 12-byte PING frame (seqId=1). */
    const char *hdr = "00112233445566778899aabbccddeeff:"
                      "31790e496a6ad89f2171253d3bc5d619b5eb64e2586297d870260beb549a4846";
    uint8_t nonce[16], mac[32];
    CHECK(HTTP_AuthParseHeader(hdr, nonce, mac));

    const uint8_t body[12] = { 0x4DU, 0x50U, 0x10U, 0x00U, 0x01U, 0x00U, 0x01U, 0x00U, 0x00U, 0x00U, 0x9FU, 0x19U };
    uint8_t bodySha[32];
    MaraSha256_Two(body, sizeof(body), NULL, 0U, bodySha);

    CHECK(HTTP_AuthVerifyMac("admin", nonce, "POST", "/api/mara", bodySha, mac));
    CHECK(!HTTP_AuthVerifyMac("wrong", nonce, "POST", "/api/mara", bodySha, mac));
    CHECK(!HTTP_AuthVerifyMac("admin", nonce, "GET",  "/api/mara", bodySha, mac));
    CHECK(!HTTP_AuthVerifyMac("admin", nonce, "POST", "/api/hmi",  bodySha, mac));
    bodySha[0] ^= 0x01U;
    CHECK(!HTTP_AuthVerifyMac("admin", nonce, "POST", "/api/mara", bodySha, mac));

    /* Uppercase hex and trailing space parse cleanly; malformed headers fail. */
    const char *hdrUpper = "00112233445566778899AABBCCDDEEFF:"
                           "31790E496A6AD89F2171253D3BC5D619B5EB64E2586297D870260BEB549A4846 ";
    CHECK(HTTP_AuthParseHeader(hdrUpper, nonce, mac));
    CHECK(!HTTP_AuthParseHeader("short:00", nonce, mac));
    CHECK(!HTTP_AuthParseHeader("00112233445566778899aabbccddeeff_31790e496a6ad89f2171253d3bc5d619b5eb64e2586297d870260beb549a4846", nonce, mac));
    CHECK(!HTTP_AuthParseHeader("00112233445566778899aabbccddeefg:31790e496a6ad89f2171253d3bc5d619b5eb64e2586297d870260beb549a4846", nonce, mac));

    /* Empty admin password MAC verification. */
    uint8_t emptyMac[32];
    MaraSha256_Two(body, sizeof(body), NULL, 0U, bodySha);
    HTTP_AuthComputeMac("", nonce, "POST", "/api/hmi", bodySha, emptyMac);
    CHECK(HTTP_AuthVerifyMac("", nonce, "POST", "/api/hmi", bodySha, emptyMac));
    CHECK(!HTTP_AuthVerifyMac("admin", nonce, "POST", "/api/hmi", bodySha, emptyMac));
}

int main(void)
{
    RUN(test_opcode_whitelist);
    RUN(test_operator_pin_check);
    RUN(test_nonce_table_single_use_ttl_and_eviction);
    RUN(test_admin_auth_header_and_mac_vector);
    return TEST_EXIT();
}
