// HAL-free Web HMI authentication helpers: opcode whitelist, PIN check, nonce table, and X-Admin-Auth MAC.

#ifndef HTTP_AUTH_H
#define HTTP_AUTH_H

#ifdef __cplusplus
extern "C" {
#endif

#include "mara_crypto.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define HTTP_AUTH_NONCE_BYTES   16U
#define HTTP_AUTH_MAC_BYTES     MARA_SHA256_BYTES
#define HTTP_AUTH_NONCE_SLOTS   8U
#define HTTP_AUTH_NONCE_TTL_MS  30000U

typedef enum {
    HTTP_MARA_DENY = 0,
    HTTP_MARA_OPEN,
    HTTP_MARA_OPERATOR,
    HTTP_MARA_ADMIN
} HttpMaraAccess_t;

typedef struct {
    uint8_t  nonce[HTTP_AUTH_NONCE_BYTES];
    uint32_t issuedMs;
    bool     active;
} HttpNonceSlot_t;

typedef struct {
    HttpNonceSlot_t slots[HTTP_AUTH_NONCE_SLOTS];
} HttpNonceTable_t;

// Classify a MaraProt opcode for the POST /api/mara HTTP transport.
HttpMaraAccess_t HTTP_AuthClassifyOpcode(uint8_t opcode);

// Constant-time check of X-Hmi-Pin against operatorPin (when non-empty) or adminPw (when operatorPin is empty).
bool HTTP_AuthCheckPin(const char *p_candidate, const char *p_operatorPin, const char *p_adminPw);

// Clear the nonce table.
void HTTP_NonceInit(HttpNonceTable_t *p_tbl);

// Store a newly generated 16-byte nonce in the table (evicting expired or oldest slot if full).
void HTTP_NonceIssue(HttpNonceTable_t *p_tbl, const uint8_t nonce[HTTP_AUTH_NONCE_BYTES], uint32_t nowMs);

// Look up and consume a valid, unexpired nonce (single use). Returns false if missing or expired.
bool HTTP_NonceConsume(HttpNonceTable_t *p_tbl, const uint8_t nonce[HTTP_AUTH_NONCE_BYTES], uint32_t nowMs);

// Format lenBytes as lowercase hex into p_outHex (must hold 2 * lenBytes + 1 bytes).
void HTTP_AuthFormatHex(const uint8_t *p_bytes, size_t lenBytes, char *p_outHex);

// Parse X-Admin-Auth header value "<32 hex>:<64 hex>".
bool HTTP_AuthParseHeader(const char *p_headerVal,
                          uint8_t outNonce[HTTP_AUTH_NONCE_BYTES],
                          uint8_t outMac[HTTP_AUTH_MAC_BYTES]);

// Parse X-Body-Sha256 header value "<64 hex>".
bool HTTP_AuthParseBodySha256(const char *p_headerVal,
                              uint8_t outSha256[MARA_SHA256_BYTES]);

// Compare a declared X-Body-Sha256 digest against a computed body SHA-256 in constant time.
bool HTTP_AuthBodySha256Equal(const uint8_t declaredSha256[MARA_SHA256_BYTES],
                              const uint8_t actualSha256[MARA_SHA256_BYTES]);

// Compute HMAC-SHA256(SHA-256(adminPw || nonce), METHOD || " " || PATH || "\n" || bodySha256).
void HTTP_AuthComputeMac(const char *p_adminPw,
                         const uint8_t nonce[HTTP_AUTH_NONCE_BYTES],
                         const char *p_method,
                         const char *p_path,
                         const uint8_t bodySha256[MARA_SHA256_BYTES],
                         uint8_t outMac[HTTP_AUTH_MAC_BYTES]);

// Verify candMac against expected MAC in constant time via MaraCrypto_Equal.
bool HTTP_AuthVerifyMac(const char *p_adminPw,
                        const uint8_t nonce[HTTP_AUTH_NONCE_BYTES],
                        const char *p_method,
                        const char *p_path,
                        const uint8_t bodySha256[MARA_SHA256_BYTES],
                        const uint8_t candMac[HTTP_AUTH_MAC_BYTES]);

#ifdef __cplusplus
}
#endif

#endif // HTTP_AUTH_H
