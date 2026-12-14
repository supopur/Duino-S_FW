// SHA-256 (FIPS 180-4) and HMAC-SHA256 (RFC 2104). Host tests: tests/host/test_mara_crypto.c.

#include "mara_crypto.h"
#include <string.h>

static const uint32_t kSha256K[64] = {
    0x428a2f98U, 0x71374491U, 0xb5c0fbcfU, 0xe9b5dba5U, 0x3956c25bU, 0x59f111f1U, 0x923f82a4U, 0xab1c5ed5U,
    0xd807aa98U, 0x12835b01U, 0x243185beU, 0x550c7dc3U, 0x72be5d74U, 0x80deb1feU, 0x9bdc06a7U, 0xc19bf174U,
    0xe49b69c1U, 0xefbe4786U, 0x0fc19dc6U, 0x240ca1ccU, 0x2de92c6fU, 0x4a7484aaU, 0x5cb0a9dcU, 0x76f988daU,
    0x983e5152U, 0xa831c66dU, 0xb00327c8U, 0xbf597fc7U, 0xc6e00bf3U, 0xd5a79147U, 0x06ca6351U, 0x14292967U,
    0x27b70a85U, 0x2e1b2138U, 0x4d2c6dfcU, 0x53380d13U, 0x650a7354U, 0x766a0abbU, 0x81c2c92eU, 0x92722c85U,
    0xa2bfe8a1U, 0xa81a664bU, 0xc24b8b70U, 0xc76c51a3U, 0xd192e819U, 0xd6990624U, 0xf40e3585U, 0x106aa070U,
    0x19a4c116U, 0x1e376c08U, 0x2748774cU, 0x34b0bcb5U, 0x391c0cb3U, 0x4ed8aa4aU, 0x5b9cca4fU, 0x682e6ff3U,
    0x748f82eeU, 0x78a5636fU, 0x84c87814U, 0x8cc70208U, 0x90befffaU, 0xa4506cebU, 0xbef9a3f7U, 0xc67178f2U
};

static inline uint32_t rotr32(uint32_t x, uint32_t n) { return (x >> n) | (x << (32U - n)); }

static void sha256_transform(uint32_t state[8], const uint8_t block[64])
{
    uint32_t w[64];
    for (uint32_t i = 0U; i < 16U; i++) {
        w[i] = ((uint32_t)block[i * 4U] << 24U) | ((uint32_t)block[i * 4U + 1U] << 16U)
             | ((uint32_t)block[i * 4U + 2U] << 8U) | (uint32_t)block[i * 4U + 3U];
    }
    for (uint32_t i = 16U; i < 64U; i++) {
        uint32_t s0 = rotr32(w[i - 15U], 7U) ^ rotr32(w[i - 15U], 18U) ^ (w[i - 15U] >> 3U);
        uint32_t s1 = rotr32(w[i - 2U], 17U) ^ rotr32(w[i - 2U], 19U) ^ (w[i - 2U] >> 10U);
        w[i] = w[i - 16U] + s0 + w[i - 7U] + s1;
    }
    uint32_t a = state[0], b = state[1], c = state[2], d = state[3];
    uint32_t e = state[4], f = state[5], g = state[6], h = state[7];
    for (uint32_t i = 0U; i < 64U; i++) {
        uint32_t S1  = rotr32(e, 6U) ^ rotr32(e, 11U) ^ rotr32(e, 25U);
        uint32_t ch  = (e & f) ^ ((~e) & g);
        uint32_t t1  = h + S1 + ch + kSha256K[i] + w[i];
        uint32_t S0  = rotr32(a, 2U) ^ rotr32(a, 13U) ^ rotr32(a, 22U);
        uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
        uint32_t t2  = S0 + maj;
        h = g; g = f; f = e; e = d + t1;
        d = c; c = b; b = a; a = t1 + t2;
    }
    state[0] += a; state[1] += b; state[2] += c; state[3] += d;
    state[4] += e; state[5] += f; state[6] += g; state[7] += h;
}

void MaraSha256_Init(MaraSha256_t *p_ctx)
{
    static const uint32_t kInit[8] = {
        0x6a09e667U, 0xbb67ae85U, 0x3c6ef372U, 0xa54ff53aU,
        0x510e527fU, 0x9b05688cU, 0x1f83d9abU, 0x5be0cd19U
    };
    memcpy(p_ctx->state, kInit, sizeof(kInit));
    p_ctx->totalBytes = 0U;
    p_ctx->pos        = 0U;
}

void MaraSha256_Update(MaraSha256_t *p_ctx, const uint8_t *p_data, size_t len)
{
    p_ctx->totalBytes += len;
    for (size_t i = 0U; i < len; i++) {
        p_ctx->buf[p_ctx->pos++] = p_data[i];
        if (p_ctx->pos == 64U) {
            sha256_transform(p_ctx->state, p_ctx->buf);
            p_ctx->pos = 0U;
        }
    }
}

void MaraSha256_Final(MaraSha256_t *p_ctx, uint8_t out[MARA_SHA256_BYTES])
{
    uint64_t totalBits = p_ctx->totalBytes * 8ULL;
    uint32_t pos = p_ctx->pos;
    p_ctx->buf[pos++] = 0x80U;
    if (pos > 56U) {
        while (pos < 64U) { p_ctx->buf[pos++] = 0U; }
        sha256_transform(p_ctx->state, p_ctx->buf);
        pos = 0U;
    }
    while (pos < 56U) { p_ctx->buf[pos++] = 0U; }
    for (uint32_t i = 0U; i < 8U; i++) {
        p_ctx->buf[56U + i] = (uint8_t)((totalBits >> ((7U - i) * 8U)) & 0xFFU);
    }
    sha256_transform(p_ctx->state, p_ctx->buf);
    for (uint32_t i = 0U; i < 8U; i++) {
        out[i * 4U + 0U] = (uint8_t)((p_ctx->state[i] >> 24U) & 0xFFU);
        out[i * 4U + 1U] = (uint8_t)((p_ctx->state[i] >> 16U) & 0xFFU);
        out[i * 4U + 2U] = (uint8_t)((p_ctx->state[i] >> 8U) & 0xFFU);
        out[i * 4U + 3U] = (uint8_t)(p_ctx->state[i] & 0xFFU);
    }
}

void MaraSha256_Two(const uint8_t *p_a, size_t lenA, const uint8_t *p_b, size_t lenB,
                    uint8_t out[MARA_SHA256_BYTES])
{
    MaraSha256_t ctx;
    MaraSha256_Init(&ctx);
    MaraSha256_Update(&ctx, p_a, lenA);
    MaraSha256_Update(&ctx, p_b, lenB);
    MaraSha256_Final(&ctx, out);
}

void MaraHmac_Init(MaraHmac_t *p_ctx, const uint8_t *p_key, size_t keyLen)
{
    uint8_t k[64];
    memset(k, 0, sizeof(k));
    if (keyLen > 64U) {
        MaraSha256_Two(p_key, keyLen, NULL, 0U, k);
    } else if (keyLen > 0U) {
        memcpy(k, p_key, keyLen);
    }
    uint8_t ipad[64];
    for (uint32_t i = 0U; i < 64U; i++) {
        ipad[i]                = (uint8_t)(k[i] ^ 0x36U);
        p_ctx->outerKeyPad[i]  = (uint8_t)(k[i] ^ 0x5CU);
    }
    MaraSha256_Init(&p_ctx->inner);
    MaraSha256_Update(&p_ctx->inner, ipad, sizeof(ipad));
}

void MaraHmac_Update(MaraHmac_t *p_ctx, const uint8_t *p_data, size_t len)
{
    MaraSha256_Update(&p_ctx->inner, p_data, len);
}

void MaraHmac_Final(MaraHmac_t *p_ctx, uint8_t out[MARA_SHA256_BYTES])
{
    uint8_t innerHash[MARA_SHA256_BYTES];
    MaraSha256_Final(&p_ctx->inner, innerHash);
    MaraSha256_Two(p_ctx->outerKeyPad, sizeof(p_ctx->outerKeyPad), innerHash, sizeof(innerHash), out);
}

void MaraHmac_Sha256(const uint8_t *p_key, size_t keyLen, const uint8_t *p_msg, size_t msgLen,
                     uint8_t out[MARA_SHA256_BYTES])
{
    MaraHmac_t ctx;
    MaraHmac_Init(&ctx, p_key, keyLen);
    MaraHmac_Update(&ctx, p_msg, msgLen);
    MaraHmac_Final(&ctx, out);
}

bool MaraCrypto_Equal(const uint8_t *p_a, const uint8_t *p_b, size_t n)
{
    uint8_t diff = 0U;
    for (size_t i = 0U; i < n; i++) {
        diff |= (uint8_t)(p_a[i] ^ p_b[i]);
    }
    return diff == 0U;
}
