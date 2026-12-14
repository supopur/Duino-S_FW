/* Host tests for SHA-256 and HMAC-SHA256 (Core/Src/mara_crypto.c) against FIPS 180-2 and RFC 4231. */
#include "mara_crypto.h"
#include "test.h"
#include <stdio.h>
#include <string.h>

static void hex(const uint8_t *p, size_t n, char *out)
{
    for (size_t i = 0U; i < n; i++) { snprintf(out + (i * 2U), 3U, "%02x", p[i]); }
}

static void check_hash(const char *msg, const char *expect)
{
    uint8_t d[32];
    char h[65];
    MaraSha256_Two((const uint8_t *)msg, strlen(msg), NULL, 0U, d);
    hex(d, 32U, h);
    CHECK(strcmp(h, expect) == 0);
}

static void test_sha256_vectors(void)
{
    check_hash("", "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855");
    check_hash("abc", "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
    check_hash("abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq",
               "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1");
}

static void test_sha256_incremental_matches_one_shot(void)
{
    uint8_t msg[300];
    for (size_t i = 0U; i < sizeof(msg); i++) { msg[i] = (uint8_t)(i * 7U); }
    uint8_t a[32], b[32];
    MaraSha256_Two(msg, sizeof(msg), NULL, 0U, a);
    for (size_t split = 0U; split <= sizeof(msg); split += 13U) {
        MaraSha256_t ctx;
        MaraSha256_Init(&ctx);
        MaraSha256_Update(&ctx, msg, split);
        MaraSha256_Update(&ctx, msg + split, sizeof(msg) - split);
        MaraSha256_Final(&ctx, b);
        CHECK(memcmp(a, b, 32U) == 0);
    }
}

static void check_hmac(const uint8_t *key, size_t keyLen, const uint8_t *msg, size_t msgLen, const char *expect)
{
    uint8_t d[32];
    char h[65];
    MaraHmac_Sha256(key, keyLen, msg, msgLen, d);
    hex(d, 32U, h);
    CHECK(strcmp(h, expect) == 0);
}

static void test_hmac_rfc4231(void)
{
    uint8_t k1[20];
    memset(k1, 0x0B, sizeof(k1));
    check_hmac(k1, sizeof(k1), (const uint8_t *)"Hi There", 8U,
               "b0344c61d8db38535ca8afceaf0bf12b881dc200c9833da726e9376c2e32cff7");
    check_hmac((const uint8_t *)"Jefe", 4U, (const uint8_t *)"what do ya want for nothing?", 28U,
               "5bdcc146bf60754e6a042426089575c75a003f089d2739839dec58b964ec3843");
    uint8_t k3[20], m3[50];
    memset(k3, 0xAA, sizeof(k3));
    memset(m3, 0xDD, sizeof(m3));
    check_hmac(k3, sizeof(k3), m3, sizeof(m3),
               "773ea91e36800e46854db8ebd09181a72959098b3ef8c122d9635514ced565fe");
    uint8_t k6[131];
    memset(k6, 0xAA, sizeof(k6));
    const char *m6 = "Test Using Larger Than Block-Size Key - Hash Key First";
    check_hmac(k6, sizeof(k6), (const uint8_t *)m6, strlen(m6),
               "60e431591ee0b67f0d8a26aacbf5b77f8e0bc6213728c5140546040f0ee37f54");
}

static void test_equal(void)
{
    uint8_t a[4] = {1, 2, 3, 4}, b[4] = {1, 2, 3, 4}, c[4] = {1, 2, 3, 5};
    CHECK(MaraCrypto_Equal(a, b, 4U));
    CHECK(!MaraCrypto_Equal(a, c, 4U));
    CHECK(MaraCrypto_Equal(a, c, 3U));
}

int main(void)
{
    RUN(test_sha256_vectors);
    RUN(test_sha256_incremental_matches_one_shot);
    RUN(test_hmac_rfc4231);
    RUN(test_equal);
    return TEST_EXIT();
}
