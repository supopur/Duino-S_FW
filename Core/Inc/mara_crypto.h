// SHA-256 and HMAC-SHA256 for MaraProt login, framing and the Web HMI (no HAL, host-testable).

#ifndef MARA_CRYPTO_H
#define MARA_CRYPTO_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define MARA_SHA256_BYTES 32U

typedef struct {
    uint32_t state[8];
    uint64_t totalBytes;
    uint8_t  buf[64];
    uint32_t pos;
} MaraSha256_t;

typedef struct {
    MaraSha256_t inner;
    uint8_t      outerKeyPad[64];
} MaraHmac_t;

void MaraSha256_Init(MaraSha256_t *p_ctx);
void MaraSha256_Update(MaraSha256_t *p_ctx, const uint8_t *p_data, size_t len);
void MaraSha256_Final(MaraSha256_t *p_ctx, uint8_t out[MARA_SHA256_BYTES]);

// SHA-256(a || b): the MaraProt v1 login and session key derivation.
void MaraSha256_Two(const uint8_t *p_a, size_t lenA, const uint8_t *p_b, size_t lenB,
                    uint8_t out[MARA_SHA256_BYTES]);

// HMAC-SHA256 (RFC 2104), incremental or one shot.
void MaraHmac_Init(MaraHmac_t *p_ctx, const uint8_t *p_key, size_t keyLen);
void MaraHmac_Update(MaraHmac_t *p_ctx, const uint8_t *p_data, size_t len);
void MaraHmac_Final(MaraHmac_t *p_ctx, uint8_t out[MARA_SHA256_BYTES]);
void MaraHmac_Sha256(const uint8_t *p_key, size_t keyLen, const uint8_t *p_msg, size_t msgLen,
                     uint8_t out[MARA_SHA256_BYTES]);

// Constant-time comparison of n bytes.
bool MaraCrypto_Equal(const uint8_t *p_a, const uint8_t *p_b, size_t n);

#ifdef __cplusplus
}
#endif

#endif // MARA_CRYPTO_H
