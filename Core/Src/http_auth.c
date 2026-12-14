// HAL-free Web HMI authentication helpers. Host tests: tests/host/test_http_auth.c.

#include "http_auth.h"
#include "mara_prot.h"
#include <string.h>

static int hex_nibble(char c)
{
    if (c >= '0' && c <= '9') { return (int)(c - '0'); }
    if (c >= 'a' && c <= 'f') { return (int)(c - 'a') + 10; }
    if (c >= 'A' && c <= 'F') { return (int)(c - 'A') + 10; }
    return -1;
}

static bool decode_hex(const char *p_hex, size_t numBytes, uint8_t *p_out)
{
    for (size_t i = 0U; i < numBytes; i++) {
        int hi = hex_nibble(p_hex[i * 2U]);
        int lo = hex_nibble(p_hex[(i * 2U) + 1U]);
        if (hi < 0 || lo < 0) {
            return false;
        }
        p_out[i] = (uint8_t)(((uint8_t)hi << 4U) | (uint8_t)lo);
    }
    return true;
}

HttpMaraAccess_t HTTP_AuthClassifyOpcode(uint8_t opcode)
{
    switch (opcode) {
        case PROT_OP_PING:
        case PROT_OP_GET_INFO:
        case PROT_OP_VM_STATUS:
        case PROT_OP_SLOT_READ_BATCH:
        case PROT_OP_WATCH_SUBSCRIBE:
        case PROT_OP_WATCH_POLL:
        case PROT_OP_RTC_GET:
            return HTTP_MARA_OPEN;
        case PROT_OP_SLOT_WRITE_BATCH:
            return HTTP_MARA_OPERATOR;
        case PROT_OP_VM_CONTROL:
        case PROT_OP_RTC_SET:
        case PROT_OP_UNIT_CONFIG_SET:
        case PROT_OP_MODBUS_MAP_SET:
            return HTTP_MARA_ADMIN;
        default:
            return HTTP_MARA_DENY;
    }
}

bool HTTP_AuthCheckPin(const char *p_candidate, const char *p_operatorPin, const char *p_adminPw)
{
    if (p_candidate == NULL) {
        return false;
    }
    const char *p_expected = (p_operatorPin != NULL && p_operatorPin[0] != '\0')
                           ? p_operatorPin
                           : ((p_adminPw != NULL) ? p_adminPw : "");
    size_t expLen  = strlen(p_expected);
    size_t candLen = strlen(p_candidate);
    return (expLen == candLen) &&
           MaraCrypto_Equal((const uint8_t *)p_candidate, (const uint8_t *)p_expected, expLen);
}

void HTTP_NonceInit(HttpNonceTable_t *p_tbl)
{
    if (p_tbl != NULL) {
        memset(p_tbl, 0, sizeof(*p_tbl));
    }
}

void HTTP_NonceIssue(HttpNonceTable_t *p_tbl, const uint8_t nonce[HTTP_AUTH_NONCE_BYTES], uint32_t nowMs)
{
    if (p_tbl == NULL || nonce == NULL) {
        return;
    }
    HttpNonceSlot_t *p_pick = NULL;
    uint32_t oldestAge = 0U;

    for (uint8_t i = 0U; i < HTTP_AUTH_NONCE_SLOTS; i++) {
        HttpNonceSlot_t *p_s = &p_tbl->slots[i];
        if (!p_s->active) {
            p_pick = p_s;
            break;
        }
        uint32_t age = nowMs - p_s->issuedMs;
        if (age >= HTTP_AUTH_NONCE_TTL_MS) {
            p_pick = p_s;
            break;
        }
        if (p_pick == NULL || age > oldestAge) {
            p_pick    = p_s;
            oldestAge = age;
        }
    }

    memcpy(p_pick->nonce, nonce, HTTP_AUTH_NONCE_BYTES);
    p_pick->issuedMs = nowMs;
    p_pick->active   = true;
}

bool HTTP_NonceConsume(HttpNonceTable_t *p_tbl, const uint8_t nonce[HTTP_AUTH_NONCE_BYTES], uint32_t nowMs)
{
    if (p_tbl == NULL || nonce == NULL) {
        return false;
    }
    bool matched = false;
    for (uint8_t i = 0U; i < HTTP_AUTH_NONCE_SLOTS; i++) {
        HttpNonceSlot_t *p_s = &p_tbl->slots[i];
        if (!p_s->active) {
            continue;
        }
        if ((uint32_t)(nowMs - p_s->issuedMs) >= HTTP_AUTH_NONCE_TTL_MS) {
            p_s->active = false;
            memset(p_s->nonce, 0, HTTP_AUTH_NONCE_BYTES);
            continue;
        }
        if (MaraCrypto_Equal(p_s->nonce, nonce, HTTP_AUTH_NONCE_BYTES)) {
            matched     = true;
            p_s->active = false;
            memset(p_s->nonce, 0, HTTP_AUTH_NONCE_BYTES);
        }
    }
    return matched;
}

void HTTP_AuthFormatHex(const uint8_t *p_bytes, size_t lenBytes, char *p_outHex)
{
    static const char kHex[] = "0123456789abcdef";
    for (size_t i = 0U; i < lenBytes; i++) {
        p_outHex[i * 2U]        = kHex[(p_bytes[i] >> 4U) & 0x0FU];
        p_outHex[(i * 2U) + 1U] = kHex[p_bytes[i] & 0x0FU];
    }
    p_outHex[lenBytes * 2U] = '\0';
}

bool HTTP_AuthParseHeader(const char *p_headerVal,
                          uint8_t outNonce[HTTP_AUTH_NONCE_BYTES],
                          uint8_t outMac[HTTP_AUTH_MAC_BYTES])
{
    if (p_headerVal == NULL || outNonce == NULL || outMac == NULL) {
        return false;
    }
    const size_t nonceHexLen = HTTP_AUTH_NONCE_BYTES * 2U;
    const size_t macHexLen   = HTTP_AUTH_MAC_BYTES * 2U;
    size_t len = strlen(p_headerVal);
    while (len > 0U && (p_headerVal[len - 1U] == ' ' || p_headerVal[len - 1U] == '\t')) {
        len--;
    }
    if (len != (nonceHexLen + 1U + macHexLen) || p_headerVal[nonceHexLen] != ':') {
        return false;
    }
    return decode_hex(p_headerVal, HTTP_AUTH_NONCE_BYTES, outNonce) &&
           decode_hex(&p_headerVal[nonceHexLen + 1U], HTTP_AUTH_MAC_BYTES, outMac);
}

bool HTTP_AuthParseBodySha256(const char *p_headerVal,
                              uint8_t outSha256[MARA_SHA256_BYTES])
{
    if (p_headerVal == NULL || outSha256 == NULL) {
        return false;
    }
    const size_t shaHexLen = MARA_SHA256_BYTES * 2U;
    size_t len = strlen(p_headerVal);
    while (len > 0U && (p_headerVal[len - 1U] == ' ' || p_headerVal[len - 1U] == '\t')) {
        len--;
    }
    if (len != shaHexLen) {
        return false;
    }
    uint8_t tmp[MARA_SHA256_BYTES];
    if (!decode_hex(p_headerVal, MARA_SHA256_BYTES, tmp)) {
        return false;
    }
    memcpy(outSha256, tmp, MARA_SHA256_BYTES);
    return true;
}

bool HTTP_AuthBodySha256Equal(const uint8_t declaredSha256[MARA_SHA256_BYTES],
                              const uint8_t actualSha256[MARA_SHA256_BYTES])
{
    if (declaredSha256 == NULL || actualSha256 == NULL) {
        return false;
    }
    return MaraCrypto_Equal(declaredSha256, actualSha256, MARA_SHA256_BYTES);
}

void HTTP_AuthComputeMac(const char *p_adminPw,
                         const uint8_t nonce[HTTP_AUTH_NONCE_BYTES],
                         const char *p_method,
                         const char *p_path,
                         const uint8_t bodySha256[MARA_SHA256_BYTES],
                         uint8_t outMac[HTTP_AUTH_MAC_BYTES])
{
    const char *p_pw = (p_adminPw != NULL) ? p_adminPw : "";
    uint8_t key[MARA_SHA256_BYTES];
    MaraSha256_Two((const uint8_t *)p_pw, strlen(p_pw), nonce, HTTP_AUTH_NONCE_BYTES, key);

    MaraHmac_t hmac;
    MaraHmac_Init(&hmac, key, sizeof(key));
    MaraHmac_Update(&hmac, (const uint8_t *)p_method, strlen(p_method));
    MaraHmac_Update(&hmac, (const uint8_t *)" ", 1U);
    MaraHmac_Update(&hmac, (const uint8_t *)p_path, strlen(p_path));
    MaraHmac_Update(&hmac, (const uint8_t *)"\n", 1U);
    MaraHmac_Update(&hmac, bodySha256, MARA_SHA256_BYTES);
    MaraHmac_Final(&hmac, outMac);

    memset(key, 0, sizeof(key));
    memset(&hmac, 0, sizeof(hmac));
}

bool HTTP_AuthVerifyMac(const char *p_adminPw,
                        const uint8_t nonce[HTTP_AUTH_NONCE_BYTES],
                        const char *p_method,
                        const char *p_path,
                        const uint8_t bodySha256[MARA_SHA256_BYTES],
                        const uint8_t candMac[HTTP_AUTH_MAC_BYTES])
{
    if (nonce == NULL || p_method == NULL || p_path == NULL || bodySha256 == NULL || candMac == NULL) {
        return false;
    }
    uint8_t expected[HTTP_AUTH_MAC_BYTES];
    HTTP_AuthComputeMac(p_adminPw, nonce, p_method, p_path, bodySha256, expected);
    bool ok = MaraCrypto_Equal(expected, candMac, HTTP_AUTH_MAC_BYTES);
    memset(expected, 0, sizeof(expected));
    return ok;
}
