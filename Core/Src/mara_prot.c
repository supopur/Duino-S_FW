// Portable, transport-agnostic MaraProt v1 protocol parser and command dispatcher.

#include "mara_prot.h"
#include "mara_crypto.h"
#include <string.h>

#define PROT_CRC16_POLY          0x1021U
#define PROT_CRC16_INIT          0xFFFFU
#define PROT_MODEL_NAME          "Duino - S"
#define PROT_MODEL_NAME_BYTES    24U
#define PROT_CTRL_STOP           0U
#define PROT_CTRL_START          1U
#define PROT_CTRL_PAUSE          2U
#define PROT_CTRL_ESTOP_TRIP     4U
#define PROT_CTRL_ESTOP_RESET    5U
#define PROT_CTRL_CLEAR_FAULT    6U
#define PROT_CRYPT_DIR_REQ       0x01U
#define PROT_CRYPT_DIR_RESP      0x02U
#define PROT_VERSION_MASK        0xF0U

/* One upload at a time: every transport writes the same imageBuf and EEPROM image area. */
static ProtInstance_t *s_uploadOwner = NULL;
/* Active dispatch_frame target: password-save logouts spare the caller's own session. */
static ProtInstance_t *s_dispatchOwner = NULL;

static void prot_crypt_payload(const uint8_t key[32], uint16_t seqId, uint8_t dir, uint8_t *p_data, uint16_t len)
{
    uint8_t iv[4] = { (uint8_t)(seqId & 0xFFU), (uint8_t)(seqId >> 8U), dir, 0U };
    uint8_t stream[32];
    uint16_t offset = 0U;
    uint8_t blk = 0U;
    while (offset < len) {
        iv[3] = blk++;
        MaraSha256_Two(key, 32U, iv, 4U, stream);
        for (uint16_t i = 0U; i < 32U && offset < len; i++, offset++) {
            p_data[offset] ^= stream[i];
        }
    }
}

static void prot_v2_compute_tag(const uint8_t macKey[PROT_AUTH_KEY_BYTES], uint8_t dir,
                                const uint8_t hdr[PROT_HEADER_BYTES],
                                const uint8_t ctrLe[PROT_V2_CTR_BYTES],
                                const uint8_t *p_cipher, uint16_t cipherLen,
                                uint8_t outTag[MARA_SHA256_BYTES])
{
    MaraHmac_t hmac;
    MaraHmac_Init(&hmac, macKey, PROT_AUTH_KEY_BYTES);
    MaraHmac_Update(&hmac, &dir, 1U);
    MaraHmac_Update(&hmac, hdr, PROT_HEADER_BYTES);
    MaraHmac_Update(&hmac, ctrLe, PROT_V2_CTR_BYTES);
    if (cipherLen > 0U && p_cipher != NULL) {
        MaraHmac_Update(&hmac, p_cipher, cipherLen);
    }
    MaraHmac_Final(&hmac, outTag);
}

static void prot_v2_crypt(const uint8_t encKey[PROT_AUTH_KEY_BYTES], uint8_t dir,
                          uint32_t ctr, uint8_t *p_data, uint16_t len)
{
    uint8_t msg[1U + PROT_V2_CTR_BYTES + 2U];
    uint8_t stream[MARA_SHA256_BYTES];
    msg[0] = dir;
    msg[1] = (uint8_t)(ctr & 0xFFU);
    msg[2] = (uint8_t)((ctr >> 8U) & 0xFFU);
    msg[3] = (uint8_t)((ctr >> 16U) & 0xFFU);
    msg[4] = (uint8_t)((ctr >> 24U) & 0xFFU);

    uint16_t offset = 0U;
    uint16_t blk    = 0U;
    while (offset < len) {
        msg[5] = (uint8_t)(blk & 0xFFU);
        msg[6] = (uint8_t)((blk >> 8U) & 0xFFU);
        blk++;
        MaraHmac_Sha256(encKey, PROT_AUTH_KEY_BYTES, msg, sizeof(msg), stream);
        for (uint16_t i = 0U; i < MARA_SHA256_BYTES && offset < len; i++, offset++) {
            p_data[offset] ^= stream[i];
        }
    }
    memset(stream, 0, sizeof(stream));
}

static uint16_t prot_max_plaintext_bytes(const ProtInstance_t *p_prot)
{
    uint16_t mtu = p_prot->transport.maxMtuBytes;
    if (mtu > PROT_MAX_PAYLOAD_BYTES) {
        mtu = PROT_MAX_PAYLOAD_BYTES;
    }
    if (p_prot->replyV2) {
        return (mtu > PROT_V2_OVERHEAD_BYTES) ? (uint16_t)(mtu - PROT_V2_OVERHEAD_BYTES) : 0U;
    }
    return mtu;
}

#if defined(__BYTE_ORDER__) && (__BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__)
/* Little-endian target: single unaligned loads/stores (saves code across ~60 call sites). */
static inline void write_u16_le(uint8_t *p_buf, uint16_t val) { memcpy(p_buf, &val, sizeof(val)); }
static inline void write_u32_le(uint8_t *p_buf, uint32_t val) { memcpy(p_buf, &val, sizeof(val)); }
static inline uint16_t read_u16_le(const uint8_t *p_buf) { uint16_t v; memcpy(&v, p_buf, sizeof(v)); return v; }
static inline uint32_t read_u32_le(const uint8_t *p_buf) { uint32_t v; memcpy(&v, p_buf, sizeof(v)); return v; }
#else
static void write_u16_le(uint8_t *p_buf, uint16_t val)
{
    p_buf[0] = (uint8_t)(val & 0xFFU);
    p_buf[1] = (uint8_t)((val >> 8U) & 0xFFU);
}

static void write_u32_le(uint8_t *p_buf, uint32_t val)
{
    p_buf[0] = (uint8_t)(val & 0xFFU);
    p_buf[1] = (uint8_t)((val >> 8U) & 0xFFU);
    p_buf[2] = (uint8_t)((val >> 16U) & 0xFFU);
    p_buf[3] = (uint8_t)((val >> 24U) & 0xFFU);
}

static uint16_t read_u16_le(const uint8_t *p_buf)
{
    return (uint16_t)p_buf[0] | ((uint16_t)p_buf[1] << 8U);
}

static uint32_t read_u32_le(const uint8_t *p_buf)
{
    return (uint32_t)p_buf[0]
         | ((uint32_t)p_buf[1] << 8U)
         | ((uint32_t)p_buf[2] << 16U)
         | ((uint32_t)p_buf[3] << 24U);
}
#endif

static uint32_t prot_now_ms(const ProtInstance_t *p_prot)
{
    return (p_prot->transport.get_uptime_ms != NULL) ? p_prot->transport.get_uptime_ms() : 0U;
}

// Ends an upload (committed or abandoned). An abandoned one leaves the VM STOPPED with no valid image.
static void upload_end(ProtInstance_t *p_prot)
{
    p_prot->uploadActive = false;
    if (s_uploadOwner == p_prot) {
        s_uploadOwner = NULL;
    }
}

static void send_response(ProtInstance_t *p_prot, uint16_t seqId, uint8_t opcode,
                          ProtStatus_t status, uint16_t payloadLen)
{
    if (p_prot->transport.tx_send == NULL || p_prot->replySuppressed) {
        return;
    }

    uint8_t verFlags = PROT_VERSION_1 | PROT_FLAG_RESPONSE;
    if (status != PROT_STATUS_OK) {
        verFlags |= PROT_FLAG_ERROR;
    }

    uint16_t wireLen = payloadLen;
    if (p_prot->replyV2 && p_prot->authValid) {
        if (payloadLen > PROT_V2_MAX_PLAINTEXT_BYTES) {
            status     = PROT_STATUS_ERR_PARAM;
            verFlags  |= PROT_FLAG_ERROR;
            payloadLen = 0U;
        }
        wireLen = (uint16_t)(PROT_V2_OVERHEAD_BYTES + payloadLen);
        if (payloadLen > 0U) {
            memmove(&p_prot->txBuf[PROT_HEADER_BYTES + PROT_V2_CTR_BYTES],
                    &p_prot->txBuf[PROT_HEADER_BYTES], payloadLen);
        }
        write_u32_le(&p_prot->txBuf[PROT_HEADER_BYTES], p_prot->replyV2Ctr);
        if (payloadLen > 0U) {
            prot_v2_crypt(p_prot->v2EncKey, PROT_CRYPT_DIR_RESP, p_prot->replyV2Ctr,
                          &p_prot->txBuf[PROT_HEADER_BYTES + PROT_V2_CTR_BYTES], payloadLen);
        }
        verFlags |= PROT_FLAG_MAC;
    } else {
        if (payloadLen > PROT_MAX_PAYLOAD_BYTES) {
            status     = PROT_STATUS_ERR_PARAM;
            verFlags  |= PROT_FLAG_ERROR;
            payloadLen = 0U;
            wireLen    = 0U;
        }
        if (p_prot->replyEncrypted && p_prot->authValid && payloadLen > 0U) {
            prot_crypt_payload(p_prot->sessionKey, seqId, PROT_CRYPT_DIR_RESP,
                               &p_prot->txBuf[PROT_HEADER_BYTES], payloadLen);
            verFlags |= PROT_FLAG_ENCRYPTED;
        }
    }

    p_prot->txBuf[0] = PROT_MAGIC_0;
    p_prot->txBuf[1] = PROT_MAGIC_1;
    p_prot->txBuf[2] = verFlags;
    p_prot->txBuf[3] = p_prot->transport.stationId;
    write_u16_le(&p_prot->txBuf[4], seqId);
    p_prot->txBuf[6] = opcode;
    p_prot->txBuf[7] = (uint8_t)status;
    write_u16_le(&p_prot->txBuf[8], wireLen);

    if ((verFlags & PROT_FLAG_MAC) != 0U) {
        uint8_t tag[MARA_SHA256_BYTES];
        prot_v2_compute_tag(p_prot->v2MacKey, PROT_CRYPT_DIR_RESP, p_prot->txBuf,
                            &p_prot->txBuf[PROT_HEADER_BYTES],
                            &p_prot->txBuf[PROT_HEADER_BYTES + PROT_V2_CTR_BYTES],
                            payloadLen, tag);
        memcpy(&p_prot->txBuf[PROT_HEADER_BYTES + PROT_V2_CTR_BYTES + payloadLen],
               tag, PROT_V2_TAG_BYTES);
        memset(tag, 0, sizeof(tag));
    }

    uint16_t crcPos = (uint16_t)(PROT_HEADER_BYTES + wireLen);
    uint16_t crc    = PROT_CalcCrc16(p_prot->txBuf, crcPos);
    write_u16_le(&p_prot->txBuf[crcPos], crc);

    p_prot->transport.tx_send(p_prot->txBuf, (uint16_t)(crcPos + PROT_CRC_BYTES));
}

static void handle_ping(ProtInstance_t *p_prot, uint16_t seqId, const uint8_t *p_req, uint16_t reqLen)
{
    uint32_t echoVal   = (reqLen >= 4U) ? read_u32_le(p_req) : 0U;
    uint32_t uptime_ms = (p_prot->transport.get_uptime_ms != NULL) ? p_prot->transport.get_uptime_ms() : 0U;

    write_u32_le(&p_prot->txBuf[PROT_HEADER_BYTES + 0U], echoVal);
    write_u32_le(&p_prot->txBuf[PROT_HEADER_BYTES + 4U], uptime_ms);
    send_response(p_prot, seqId, PROT_OP_PING, PROT_STATUS_OK, 8U);
}

static void handle_get_info(ProtInstance_t *p_prot, uint16_t seqId)
{
    uint8_t *p_out = &p_prot->txBuf[PROT_HEADER_BYTES];
    memset(p_out, 0, 48U);

    write_u16_le(&p_out[0], 0x0001U);
    write_u16_le(&p_out[2], p_prot->transport.modelId);
    write_u32_le(&p_out[4], p_prot->transport.fwVersion);
    p_out[8] = (uint8_t)p_prot->transport.kind;
    write_u16_le(&p_out[9], p_prot->transport.maxMtuBytes);
    p_out[11] = (uint8_t)VM_GetState(p_prot->p_vm);
    write_u32_le(&p_out[12], p_prot->p_vm->hasValidImage ? p_prot->p_vm->header.payloadCrc32 : 0U);
    write_u32_le(&p_out[16], p_prot->p_vm->hasValidImage ? p_prot->p_vm->header.projectHash : 0U);
    strncpy((char *)&p_out[20], PROT_MODEL_NAME, PROT_MODEL_NAME_BYTES - 1U);
    write_u32_le(&p_out[44], PROT_CAP_MAC_FRAMING | PROT_CAP_UNIT_CFG_EXT | PROT_CAP_HTTP_ADMIN);

    send_response(p_prot, seqId, PROT_OP_GET_INFO, PROT_STATUS_OK, 48U);
}

static void handle_vm_status(ProtInstance_t *p_prot, uint16_t seqId)
{
    uint8_t *p_out = &p_prot->txBuf[PROT_HEADER_BYTES];
    p_out[0] = (uint8_t)p_prot->p_vm->runState;
    p_out[1] = p_prot->p_vm->estopActive;
    write_u16_le(&p_out[2], p_prot->p_vm->estopMask);
    write_u32_le(&p_out[4], p_prot->p_vm->scanCount);
    for (uint32_t i = 0U; i < 5U; i++) {
        write_u32_le(&p_out[8U + (i * 4U)], p_prot->p_vm->threadActual_us[i + 1U]);
    }
    write_u16_le(&p_out[28], (uint16_t)p_prot->p_vm->lastFaultCode);
    write_u16_le(&p_out[30], p_prot->p_vm->lastFaultPc);

    send_response(p_prot, seqId, PROT_OP_VM_STATUS, PROT_STATUS_OK, 32U);
}

static void handle_vm_control(ProtInstance_t *p_prot, uint16_t seqId, const uint8_t *p_req, uint16_t reqLen)
{
    if (reqLen < 1U) {
        send_response(p_prot, seqId, PROT_OP_VM_CONTROL, PROT_STATUS_ERR_PARAM, 0U);
        return;
    }

    uint8_t    action = p_req[0];
    VmStatus_t vmSt   = VM_OK;
    if (action == PROT_CTRL_STOP) {
        vmSt = VM_SetState(p_prot->p_vm, VM_STATE_STOPPED);
        if (vmSt == VM_OK) { vmSt = VM_Reset(p_prot->p_vm); }
    } else if (action == PROT_CTRL_START) {
        vmSt = VM_SetState(p_prot->p_vm, VM_STATE_RUNNING);
    } else if (action == PROT_CTRL_PAUSE) {
        vmSt = VM_SetState(p_prot->p_vm, VM_STATE_PAUSED);
    } else if (action == PROT_CTRL_ESTOP_TRIP) {
        p_prot->p_vm->estopActive = 1U;
        p_prot->p_vm->estopMask  |= 0x8000U;
        if (p_prot->p_vm->runState == VM_STATE_RUNNING) {
            p_prot->p_vm->runState = VM_STATE_ESTOP;
        }
    } else if (action == PROT_CTRL_ESTOP_RESET) {
        p_prot->p_vm->estopActive = 0U;
        p_prot->p_vm->estopMask   = 0U;
        if (p_prot->p_vm->runState == VM_STATE_ESTOP) {
            p_prot->p_vm->runState = VM_STATE_RUNNING;
        }
    } else if (action == PROT_CTRL_CLEAR_FAULT) {
        p_prot->p_vm->lastFaultCode = VM_OK;
        p_prot->p_vm->runState      = VM_STATE_STOPPED;
    } else {
        send_response(p_prot, seqId, PROT_OP_VM_CONTROL, PROT_STATUS_ERR_PARAM, 0U);
        return;
    }

    ProtStatus_t respSt = (vmSt == VM_OK) ? PROT_STATUS_OK : PROT_STATUS_ERR_STATE;
    p_prot->txBuf[PROT_HEADER_BYTES + 0U] = (uint8_t)p_prot->p_vm->runState;
    p_prot->txBuf[PROT_HEADER_BYTES + 1U] = p_prot->p_vm->estopActive;
    send_response(p_prot, seqId, PROT_OP_VM_CONTROL, respSt, 2U);
}

static void handle_upload_begin(ProtInstance_t *p_prot, uint16_t seqId, const uint8_t *p_req, uint16_t reqLen)
{
    if (reqLen < 8U) {
        send_response(p_prot, seqId, PROT_OP_VM_UPLOAD_BEGIN, PROT_STATUS_ERR_PARAM, 0U);
        return;
    }

    uint32_t totalBytes = read_u32_le(&p_req[0]);
    uint32_t crc32      = read_u32_le(&p_req[4]);
    if (totalBytes < VM_HEADER_SIZE_BYTES || totalBytes > VM_MAX_IMAGE_BYTES) {
        send_response(p_prot, seqId, PROT_OP_VM_UPLOAD_BEGIN, PROT_STATUS_ERR_PARAM, 0U);
        return;
    }
    if (s_uploadOwner != NULL && s_uploadOwner != p_prot && s_uploadOwner->uploadActive) {
        send_response(p_prot, seqId, PROT_OP_VM_UPLOAD_BEGIN, PROT_STATUS_ERR_BUSY, 0U);
        return;
    }

    VM_SetState(p_prot->p_vm, VM_STATE_STOPPED);
    p_prot->p_vm->hasValidImage = false;
    p_prot->uploadTotalBytes      = totalBytes;
    p_prot->uploadExpectedCrc32   = crc32;
    p_prot->uploadNextOffset      = 0U;
    p_prot->uploadActive          = true;
    p_prot->uploadLastMs          = prot_now_ms(p_prot);
    s_uploadOwner                 = p_prot;

    uint16_t maxPlain = prot_max_plaintext_bytes(p_prot);
    uint16_t maxChunk = (maxPlain > 4U) ? (uint16_t)(maxPlain - 4U) : 0U;
    write_u16_le(&p_prot->txBuf[PROT_HEADER_BYTES], maxChunk);
    send_response(p_prot, seqId, PROT_OP_VM_UPLOAD_BEGIN, PROT_STATUS_OK, 2U);
}

static void handle_upload_chunk(ProtInstance_t *p_prot, uint16_t seqId, const uint8_t *p_req, uint16_t reqLen)
{
    if (!p_prot->uploadActive || reqLen < 5U) {
        send_response(p_prot, seqId, PROT_OP_VM_UPLOAD_CHUNK, PROT_STATUS_ERR_STATE, 0U);
        return;
    }

    p_prot->uploadLastMs = prot_now_ms(p_prot);
    uint32_t offset   = read_u32_le(&p_req[0]);
    uint16_t dataLen  = (uint16_t)(reqLen - 4U);
    if ((offset + dataLen) > p_prot->uploadTotalBytes || offset > p_prot->uploadNextOffset) {
        send_response(p_prot, seqId, PROT_OP_VM_UPLOAD_CHUNK, PROT_STATUS_ERR_PARAM, 0U);
        return;
    }

    // Idempotent retry: if offset already received, ACK current nextOffset
    if (offset == p_prot->uploadNextOffset) {
        memcpy(&p_prot->p_vm->imageBuf[offset], &p_req[4], dataLen);
        if (p_prot->transport.storage_write != NULL) {
            if (!p_prot->transport.storage_write(offset, &p_req[4], dataLen)) {
                send_response(p_prot, seqId, PROT_OP_VM_UPLOAD_CHUNK, PROT_STATUS_ERR_STORAGE, 0U);
                return;
            }
        }
        p_prot->uploadNextOffset += dataLen;
    }

    write_u32_le(&p_prot->txBuf[PROT_HEADER_BYTES], p_prot->uploadNextOffset);
    send_response(p_prot, seqId, PROT_OP_VM_UPLOAD_CHUNK, PROT_STATUS_OK, 4U);
}

static void handle_upload_commit(ProtInstance_t *p_prot, uint16_t seqId, const uint8_t *p_req, uint16_t reqLen)
{
    if (!p_prot->uploadActive || p_prot->uploadNextOffset != p_prot->uploadTotalBytes) {
        send_response(p_prot, seqId, PROT_OP_VM_UPLOAD_COMMIT, PROT_STATUS_ERR_STATE, 0U);
        return;
    }

    upload_end(p_prot);
    uint32_t fullCrc = VM_CalcCrc32(p_prot->p_vm->imageBuf, p_prot->uploadTotalBytes);
    if (fullCrc != p_prot->uploadExpectedCrc32) {
        send_response(p_prot, seqId, PROT_OP_VM_UPLOAD_COMMIT, PROT_STATUS_ERR_CRC, 0U);
        return;
    }

    // Validate MFLW header and payload CRC in-place inside imageBuf
    VmStatus_t st = VM_LoadImage(p_prot->p_vm, p_prot->p_vm->imageBuf, p_prot->uploadTotalBytes);
    if (st != VM_OK) {
        send_response(p_prot, seqId, PROT_OP_VM_UPLOAD_COMMIT, PROT_STATUS_ERR_PARAM, 0U);
        return;
    }

    if (reqLen >= 1U && p_req[0] != 0U) {
        VM_SetState(p_prot->p_vm, VM_STATE_RUNNING);
    }

    write_u32_le(&p_prot->txBuf[PROT_HEADER_BYTES], p_prot->p_vm->header.payloadCrc32);
    p_prot->txBuf[PROT_HEADER_BYTES + 4U] = (uint8_t)p_prot->p_vm->runState;
    send_response(p_prot, seqId, PROT_OP_VM_UPLOAD_COMMIT, PROT_STATUS_OK, 5U);
}

static void handle_watch_subscribe(ProtInstance_t *p_prot, uint16_t seqId, const uint8_t *p_req, uint16_t reqLen)
{
    if (reqLen < 3U) {
        send_response(p_prot, seqId, PROT_OP_WATCH_SUBSCRIBE, PROT_STATUS_ERR_PARAM, 0U);
        return;
    }

    uint8_t  mode     = p_req[0];
    uint16_t count    = read_u16_le(&p_req[1]);
    uint16_t startIdx = (mode == 1U) ? p_prot->watchCount : 0U;
    if ((startIdx + count) > PROT_MAX_WATCH_SLOTS || (3U + (count * 2U)) > reqLen) {
        send_response(p_prot, seqId, PROT_OP_WATCH_SUBSCRIBE, PROT_STATUS_ERR_PARAM, 0U);
        return;
    }

    if (startIdx == 0U) {
        memset(p_prot->watchOwed, 0, sizeof(p_prot->watchOwed));
        p_prot->watchCursor = 0U;
    }
    p_prot->watchCount = (uint16_t)(startIdx + count);
    p_prot->watchEpoch = 1U;
    for (uint16_t i = 0U; i < count; i++) {
        uint16_t dstIdx = (uint16_t)(startIdx + i);
        p_prot->watchSlots[dstIdx] = read_u16_le(&p_req[3U + (i * 2U)]);
        memset(p_prot->watchLastRaw[dstIdx], 0, VM_MAX_SLOT_BYTES);
        p_prot->watchOwed[dstIdx >> 3U] |= (uint8_t)(1U << (dstIdx & 7U));  /* first poll sends it */
    }

    write_u16_le(&p_prot->txBuf[PROT_HEADER_BYTES + 0U], p_prot->watchCount);
    write_u16_le(&p_prot->txBuf[PROT_HEADER_BYTES + 2U], p_prot->watchEpoch);
    send_response(p_prot, seqId, PROT_OP_WATCH_SUBSCRIBE, PROT_STATUS_OK, 4U);
}

static void handle_watch_poll(ProtInstance_t *p_prot, uint16_t seqId, const uint8_t *p_req, uint16_t reqLen)
{
    uint16_t ackEpoch   = (reqLen >= 2U) ? read_u16_le(&p_req[0]) : 0U;
    bool     forceFull  = (ackEpoch == 0U || ackEpoch != p_prot->watchEpoch);
    uint8_t *p_out      = &p_prot->txBuf[PROT_HEADER_BYTES];
    uint16_t pos        = 6U;
    uint16_t emitted    = 0U;
    uint16_t maxPayload = prot_max_plaintext_bytes(p_prot);

    // A forced poll means the host missed a response: every slot is owed until it has been
    // sent, so slots cut off by the MTU go out in the next polls even if they do not change.
    uint16_t n = p_prot->watchCount;
    if (forceFull) {
        for (uint16_t i = 0U; i < n; i++) {
            p_prot->watchOwed[i >> 3U] |= (uint8_t)(1U << (i & 7U));
        }
    }
    // Start where the last cut-off poll stopped, so busy early slots cannot starve later ones.
    uint16_t start = (p_prot->watchCursor < n) ? p_prot->watchCursor : 0U;
    uint8_t curRaw[VM_MAX_SLOT_BYTES];
    for (uint16_t k = 0U; k < n; k++) {
        uint16_t i = (uint16_t)(start + k);
        if (i >= n) {
            i = (uint16_t)(i - n);
        }
        uint8_t  bit    = (uint8_t)(1U << (i & 7U));
        uint16_t slotId = p_prot->watchSlots[i];
        uint8_t  valLen = VM_ReadSlotRaw(p_prot->p_vm, slotId, curRaw);
        if (valLen == 0U) {
            p_prot->watchOwed[i >> 3U] &= (uint8_t)~bit;
            continue;
        }
        if ((p_prot->watchOwed[i >> 3U] & bit) == 0U &&
            memcmp(curRaw, p_prot->watchLastRaw[i], valLen) == 0) {
            continue;
        }
        if ((pos + 2U + valLen) > maxPayload) {
            p_prot->watchCursor = i;
            break;
        }
        write_u16_le(&p_out[pos], slotId);
        memcpy(&p_out[pos + 2U], curRaw, valLen);
        memcpy(p_prot->watchLastRaw[i], curRaw, valLen);
        p_prot->watchOwed[i >> 3U] &= (uint8_t)~bit;
        pos += (uint16_t)(2U + valLen);
        emitted++;
    }

    p_prot->watchEpoch++;
    if (p_prot->watchEpoch == 0U) {
        p_prot->watchEpoch = 1U;
    }

    write_u16_le(&p_out[0], p_prot->watchEpoch);
    p_out[2] = (uint8_t)p_prot->p_vm->runState;
    p_out[3] = p_prot->p_vm->estopActive;
    write_u16_le(&p_out[4], emitted);
    send_response(p_prot, seqId, PROT_OP_WATCH_POLL, PROT_STATUS_OK, pos);
}

static void handle_slot_read_batch(ProtInstance_t *p_prot, uint16_t seqId, const uint8_t *p_req, uint16_t reqLen)
{
    if (reqLen < 2U) {
        send_response(p_prot, seqId, PROT_OP_SLOT_READ_BATCH, PROT_STATUS_ERR_PARAM, 0U);
        return;
    }

    uint16_t count   = read_u16_le(&p_req[0]);
    if ((2U + (count * 2U)) > reqLen) {
        send_response(p_prot, seqId, PROT_OP_SLOT_READ_BATCH, PROT_STATUS_ERR_PARAM, 0U);
        return;
    }

    uint8_t *p_out      = &p_prot->txBuf[PROT_HEADER_BYTES];
    uint16_t pos        = 2U;
    uint16_t emitted    = 0U;
    uint16_t maxPayload = prot_max_plaintext_bytes(p_prot);
    uint8_t  curRaw[VM_MAX_SLOT_BYTES];

    for (uint16_t i = 0U; i < count; i++) {
        uint16_t slotId = read_u16_le(&p_req[2U + (i * 2U)]);
        uint8_t  valLen = VM_ReadSlotRaw(p_prot->p_vm, slotId, curRaw);
        if (valLen == 0U || (pos + 2U + valLen) > maxPayload) {
            break;
        }
        write_u16_le(&p_out[pos], slotId);
        memcpy(&p_out[pos + 2U], curRaw, valLen);
        pos += (uint16_t)(2U + valLen);
        emitted++;
    }

    write_u16_le(&p_out[0], emitted);
    send_response(p_prot, seqId, PROT_OP_SLOT_READ_BATCH, PROT_STATUS_OK, pos);
}

static void handle_slot_write_batch(ProtInstance_t *p_prot, uint16_t seqId, const uint8_t *p_req, uint16_t reqLen)
{
    if (reqLen < 2U) {
        send_response(p_prot, seqId, PROT_OP_SLOT_WRITE_BATCH, PROT_STATUS_ERR_PARAM, 0U);
        return;
    }

    uint16_t count   = read_u16_le(&p_req[0]);
    uint16_t pos     = 2U;
    uint16_t applied = 0U;

    for (uint16_t i = 0U; i < count; i++) {
        if ((pos + 2U) > reqLen) {
            break;
        }
        uint16_t slotId = read_u16_le(&p_req[pos]);
        uint8_t  valLen = VM_GetSlotSize(slotId);
        if (valLen == 0U || (pos + 2U + valLen) > reqLen) {
            break;
        }
        if (VM_WriteSlotRaw(p_prot->p_vm, slotId, &p_req[pos + 2U]) > 0U) {
            applied++;
        }
        pos += (uint16_t)(2U + valLen);
    }

    write_u16_le(&p_prot->txBuf[PROT_HEADER_BYTES], applied);
    send_response(p_prot, seqId, PROT_OP_SLOT_WRITE_BATCH, PROT_STATUS_OK, 2U);
}

static void handle_auth_challenge(ProtInstance_t *p_prot, uint16_t seqId)
{
    uint32_t seed = (p_prot->transport.get_uptime_ms != NULL) ? p_prot->transport.get_uptime_ms() : 0x12345678U;
    for (uint8_t i = 0U; i < 4U; i++) {
        uint32_t r = (p_prot->transport.rng_next != NULL) ? p_prot->transport.rng_next()
                                                          : (seed = (seed * 1664525U) + 1013904223U);
        write_u32_le(&p_prot->authChallenge[i * 4U], r);
    }
    // A new challenge does not end the current session: on a shared RS485 bus anyone may send one.
    p_prot->authChallengeValid = true;
    p_prot->txBuf[PROT_HEADER_BYTES] = p_prot->authRequired ? 1U : 0U;
    memcpy(&p_prot->txBuf[PROT_HEADER_BYTES + 1U], p_prot->authChallenge, PROT_AUTH_CHALLENGE_BYTES);
    p_prot->replyEncrypted = false;
    send_response(p_prot, seqId, PROT_OP_AUTH_CHALLENGE, PROT_STATUS_OK, 1U + PROT_AUTH_CHALLENGE_BYTES);
}

static void handle_auth_verify(ProtInstance_t *p_prot, uint16_t seqId, const uint8_t *p_req, uint16_t reqLen)
{
    if (!p_prot->authRequired) {
        p_prot->authValid          = true;
        p_prot->authChallengeValid = false;
        p_prot->framingV2          = false;
        p_prot->legacyEncSeen      = false;
        p_prot->legacyLastSeq      = 0U;
        p_prot->v2LastCtr          = 0U;
        memset(p_prot->sessionKey, 0, sizeof(p_prot->sessionKey));
        memset(p_prot->v2MacKey, 0, sizeof(p_prot->v2MacKey));
        memset(p_prot->v2EncKey, 0, sizeof(p_prot->v2EncKey));
        p_prot->txBuf[PROT_HEADER_BYTES] = 1U;
        send_response(p_prot, seqId, PROT_OP_AUTH_VERIFY, PROT_STATUS_OK, 1U);
        return;
    }
    if (reqLen < PROT_AUTH_KEY_BYTES) {
        send_response(p_prot, seqId, PROT_OP_AUTH_VERIFY, PROT_STATUS_ERR_PARAM, 0U);
        return;
    }
    // One proof per challenge, so a captured proof cannot be replayed and guesses cost a round trip.
    if (!p_prot->authChallengeValid) {
        send_response(p_prot, seqId, PROT_OP_AUTH_VERIFY, PROT_STATUS_ERR_AUTH, 0U);
        return;
    }
    p_prot->authChallengeValid = false;
    uint32_t nowMs = prot_now_ms(p_prot);
    if (p_prot->authFailCount >= PROT_AUTH_MAX_FAILS) {
        if ((int32_t)(nowMs - p_prot->authLockUntilMs) < 0) {
            send_response(p_prot, seqId, PROT_OP_AUTH_VERIFY, PROT_STATUS_ERR_BUSY, 0U);
            return;
        }
        p_prot->authFailCount = 0U;
    }
    uint8_t sessionKey[PROT_AUTH_KEY_BYTES];
    uint8_t expected[PROT_AUTH_KEY_BYTES];
    uint16_t pwLen = (uint16_t)strlen(p_prot->password);
    MaraSha256_Two((const uint8_t *)p_prot->password, pwLen,
                   p_prot->authChallenge, PROT_AUTH_CHALLENGE_BYTES, sessionKey);
    MaraSha256_Two(sessionKey, PROT_AUTH_KEY_BYTES,
                   p_prot->authChallenge, PROT_AUTH_CHALLENGE_BYTES, expected);

    if (!MaraCrypto_Equal(expected, p_req, PROT_AUTH_KEY_BYTES)) {
        // A wrong proof does not end an existing session either (same reason as above).
        p_prot->authFailCount++;
        if (p_prot->authFailCount >= PROT_AUTH_MAX_FAILS) {
            p_prot->authLockUntilMs = nowMs + PROT_AUTH_LOCKOUT_MS;
        }
        memset(sessionKey, 0, sizeof(sessionKey));
        memset(expected, 0, sizeof(expected));
        send_response(p_prot, seqId, PROT_OP_AUTH_VERIFY, PROT_STATUS_ERR_AUTH, 0U);
        return;
    }

    bool wantV2 = (reqLen >= (PROT_AUTH_KEY_BYTES + 1U) && p_req[PROT_AUTH_KEY_BYTES] == PROT_V2_FRAMING_V2);
    // Reply before rotating keys in case AUTH_VERIFY itself was sent over an active v2/encrypted session.
    if (wantV2) {
        p_prot->txBuf[PROT_HEADER_BYTES + 0U] = 1U;
        p_prot->txBuf[PROT_HEADER_BYTES + 1U] = PROT_V2_FRAMING_V2;
        send_response(p_prot, seqId, PROT_OP_AUTH_VERIFY, PROT_STATUS_OK, 2U);
    } else {
        p_prot->txBuf[PROT_HEADER_BYTES + 0U] = 1U;
        send_response(p_prot, seqId, PROT_OP_AUTH_VERIFY, PROT_STATUS_OK, 1U);
    }

    memcpy(p_prot->sessionKey, sessionKey, PROT_AUTH_KEY_BYTES);
    p_prot->authFailCount = 0U;
    p_prot->authValid     = true;
    p_prot->legacyEncSeen = false;
    p_prot->legacyLastSeq = 0U;
    p_prot->v2LastCtr     = 0U;
    if (wantV2) {
        MaraHmac_Sha256(p_prot->sessionKey, PROT_AUTH_KEY_BYTES,
                        (const uint8_t *)"MaraProt mac v2", 15U, p_prot->v2MacKey);
        MaraHmac_Sha256(p_prot->sessionKey, PROT_AUTH_KEY_BYTES,
                        (const uint8_t *)"MaraProt enc v2", 15U, p_prot->v2EncKey);
        p_prot->framingV2 = true;
    } else {
        memset(p_prot->v2MacKey, 0, sizeof(p_prot->v2MacKey));
        memset(p_prot->v2EncKey, 0, sizeof(p_prot->v2EncKey));
        p_prot->framingV2 = false;
    }
    memset(sessionKey, 0, sizeof(sessionKey));
    memset(expected, 0, sizeof(expected));
}

static void handle_unit_config_get(ProtInstance_t *p_prot, uint16_t seqId)
{
    uint8_t *p_out = &p_prot->txBuf[PROT_HEADER_BYTES];
    memset(p_out, 0, PROT_UNIT_CONFIG_BYTES);
    memcpy(&p_out[0], p_prot->unitConfig.unitName, 16U);
    p_out[16] = p_prot->unitConfig.stationId;
    p_out[17] = p_prot->unitConfig.ipMode;
    memcpy(&p_out[18], p_prot->unitConfig.staticIp, 4U);
    memcpy(&p_out[22], p_prot->unitConfig.subnetMask, 4U);
    memcpy(&p_out[26], p_prot->unitConfig.gateway, 4U);
    write_u16_le(&p_out[30], p_prot->unitConfig.tcpPort);
    p_out[32] = p_prot->unitConfig.runOutputPin;
    p_out[33] = p_prot->unitConfig.faultOutputPin;
    p_out[34] = p_prot->unitConfig.estopOutputPin;
    p_out[35] = p_prot->unitConfig.bootMode;
    p_out[36] = p_prot->unitConfig.safeOutputsOnStop;
    p_out[37] = p_prot->unitConfig.watchdogEnabled;
    p_out[48] = p_prot->unitConfig.rs485Mode;
    p_out[49] = p_prot->unitConfig.rs485BaudIndex;
    p_out[50] = p_prot->unitConfig.ntpEnabled ? 1U : 0U;
    memcpy(&p_out[51], p_prot->unitConfig.ntpServer, 32U);
    p_out[83] = p_prot->unitConfig.commMode ? 0x02U : 0x00U;
    send_response(p_prot, seqId, PROT_OP_UNIT_CONFIG_GET, PROT_STATUS_OK, PROT_UNIT_CONFIG_BYTES);
}

static void handle_unit_config_set(ProtInstance_t *p_prot, uint16_t seqId, const uint8_t *p_req, uint16_t reqLen)
{
    if (reqLen < 48U) {
        send_response(p_prot, seqId, PROT_OP_UNIT_CONFIG_SET, PROT_STATUS_ERR_PARAM, 0U);
        return;
    }
    bool clearPw = false;
    if (reqLen >= PROT_UNIT_CONFIG_BYTES) {
        clearPw = ((p_req[83] & 0x01U) != 0U);
    }
    if (clearPw && p_prot->transport.kind != PROT_TRANSPORT_USB_CDC) {
        send_response(p_prot, seqId, PROT_OP_UNIT_CONFIG_SET, PROT_STATUS_ERR_STATE, 0U);
        return;
    }
    memcpy(p_prot->unitConfig.unitName, &p_req[0], 16U);
    p_prot->unitConfig.unitName[15] = '\0';
    p_prot->unitConfig.stationId = (p_req[16] >= 1U && p_req[16] <= 247U) ? p_req[16] : 1U;
    p_prot->unitConfig.ipMode    = p_req[17] ? 1U : 0U;
    memcpy(p_prot->unitConfig.staticIp, &p_req[18], 4U);
    memcpy(p_prot->unitConfig.subnetMask, &p_req[22], 4U);
    memcpy(p_prot->unitConfig.gateway, &p_req[26], 4U);
    uint16_t port = read_u16_le(&p_req[30]);
    if (port >= 1U) {
        p_prot->unitConfig.tcpPort = port;
    }
    p_prot->unitConfig.runOutputPin      = p_req[32];
    p_prot->unitConfig.faultOutputPin    = p_req[33];
    p_prot->unitConfig.estopOutputPin    = p_req[34];
    p_prot->unitConfig.bootMode          = p_req[35] ? 1U : 0U;
    p_prot->unitConfig.safeOutputsOnStop = p_req[36] ? 1U : 0U;
    p_prot->unitConfig.watchdogEnabled   = p_req[37] ? 1U : 0U;
    if (reqLen >= 50U) {
        p_prot->unitConfig.rs485Mode      = (p_req[48] <= (uint8_t)PROT_RS485_MODE_MODBUS_SLAVE) ? p_req[48] : (uint8_t)PROT_RS485_MODE_MARAPROT;
        p_prot->unitConfig.rs485BaudIndex = (p_req[49] <= 7U) ? p_req[49] : 4U;
    }
    if (reqLen >= PROT_UNIT_CONFIG_BYTES) {
        p_prot->unitConfig.ntpEnabled = p_req[50] ? 1U : 0U;
        memcpy(p_prot->unitConfig.ntpServer, &p_req[51], 32U);
        p_prot->unitConfig.ntpServer[31] = '\0';
    }
    p_prot->transport.stationId          = p_prot->unitConfig.stationId;

    if (clearPw) {
        p_prot->password[0]  = '\0';
        p_prot->authRequired = false;
    } else if (p_req[38] != '\0') {
        char newPw[PROT_UNIT_PASSWORD_BYTES + 1U];
        memcpy(newPw, &p_req[38], PROT_UNIT_PASSWORD_BYTES);
        newPw[PROT_UNIT_PASSWORD_BYTES] = '\0';
        strncpy(p_prot->password, newPw, PROT_MAX_PASSWORD_BYTES);
        p_prot->password[PROT_MAX_PASSWORD_BYTES] = '\0';
        p_prot->authRequired = (p_prot->password[0] != '\0');
    }

    /* Save first so an EEPROM failure reaches MaraFlow as ERR_STORAGE. */
    bool saved = true;
    if (p_prot->transport.unit_config_saved != NULL) {
        // A password change logs out every transport; the session that made it stays logged
        // in (MaraFlow writes the Modbus and MQTT maps right after, on the same connection).
        bool wasValid = p_prot->authValid;
        saved = p_prot->transport.unit_config_saved(&p_prot->unitConfig, p_prot->password);
        p_prot->authValid = wasValid;
    }

    p_prot->txBuf[PROT_HEADER_BYTES] = 1U;
    send_response(p_prot, seqId, PROT_OP_UNIT_CONFIG_SET,
                  saved ? PROT_STATUS_OK : PROT_STATUS_ERR_STORAGE, saved ? 1U : 0U);
}

static void handle_unit_config_ext_get(ProtInstance_t *p_prot, uint16_t seqId)
{
    uint8_t *p_out = &p_prot->txBuf[PROT_HEADER_BYTES];
    memset(p_out, 0, PROT_UNIT_CONFIG_EXT_BYTES);
    p_out[0] = (p_prot->unitConfigExt.layoutVersion != 0U)
             ? p_prot->unitConfigExt.layoutVersion
             : PROT_UNIT_CONFIG_EXT_VER;
    p_out[1] = p_prot->unitConfigExt.dstRule;
    write_u16_le(&p_out[2], (uint16_t)p_prot->unitConfigExt.utcOffsetMin);
    memcpy(&p_out[4], p_prot->unitConfigExt.dnsServer, 4U);
    uint8_t flags = 0U;
    if (p_prot->password[0] != '\0')    { flags |= PROT_CFGX_GET_HAS_PW; }
    if (p_prot->operatorPin[0] != '\0') { flags |= PROT_CFGX_GET_HAS_PIN; }
    p_out[8] = flags;
    send_response(p_prot, seqId, PROT_OP_UNIT_CONFIG_EXT_GET, PROT_STATUS_OK, PROT_UNIT_CONFIG_EXT_BYTES);
}

static void handle_unit_config_ext_set(ProtInstance_t *p_prot, uint16_t seqId, const uint8_t *p_req, uint16_t reqLen)
{
    if (reqLen < PROT_UNIT_CONFIG_EXT_BYTES || p_req[0] != PROT_UNIT_CONFIG_EXT_VER) {
        send_response(p_prot, seqId, PROT_OP_UNIT_CONFIG_EXT_SET, PROT_STATUS_ERR_PARAM, 0U);
        return;
    }

    uint8_t flags     = p_req[8];
    bool    changePw  = ((flags & PROT_CFGX_SET_PW) != 0U);
    bool    changePin = ((flags & PROT_CFGX_SET_PIN) != 0U);
    bool    applyTz   = ((flags & PROT_CFGX_SET_TZ) != 0U);
    bool    applyDns  = ((flags & PROT_CFGX_SET_DNS) != 0U);

    uint8_t newDstRule   = p_prot->unitConfigExt.dstRule;
    int16_t newOffsetMin = p_prot->unitConfigExt.utcOffsetMin;
    if (applyTz) {
        newDstRule   = p_req[1];
        newOffsetMin = (int16_t)read_u16_le(&p_req[2]);
        if (newDstRule > PROT_DST_EU || newOffsetMin < -720 || newOffsetMin > 840) {
            send_response(p_prot, seqId, PROT_OP_UNIT_CONFIG_EXT_SET, PROT_STATUS_ERR_PARAM, 0U);
            return;
        }
    }

    char newPw[PROT_MAX_PASSWORD_BYTES + 1U] = {0};
    if (changePw) {
        memcpy(newPw, &p_req[10], PROT_MAX_PASSWORD_BYTES);
        newPw[PROT_MAX_PASSWORD_BYTES] = '\0';
        /* Clearing the admin password is only allowed over USB CDC to prevent remote lockout/takeover. */
        if (newPw[0] == '\0' && p_prot->transport.kind != PROT_TRANSPORT_USB_CDC) {
            send_response(p_prot, seqId, PROT_OP_UNIT_CONFIG_EXT_SET, PROT_STATUS_ERR_STATE, 0U);
            return;
        }
    }

    char newPin[PROT_MAX_PIN_BYTES + 1U] = {0};
    if (changePin) {
        memcpy(newPin, &p_req[42], PROT_MAX_PIN_BYTES);
        newPin[PROT_MAX_PIN_BYTES] = '\0';
    }

    p_prot->unitConfigExt.layoutVersion = PROT_UNIT_CONFIG_EXT_VER;
    if (applyTz) {
        p_prot->unitConfigExt.dstRule      = newDstRule;
        p_prot->unitConfigExt.utcOffsetMin = newOffsetMin;
    }
    if (applyDns) {
        memcpy(p_prot->unitConfigExt.dnsServer, &p_req[4], 4U);
    }
    if (changePw) {
        memcpy(p_prot->password, newPw, sizeof(p_prot->password));
        p_prot->authRequired = (p_prot->password[0] != '\0');
    }
    if (changePin) {
        memcpy(p_prot->operatorPin, newPin, sizeof(p_prot->operatorPin));
    }

    bool saved = true;
    if (p_prot->transport.unit_config_ext_saved != NULL) {
        bool wasValid = p_prot->authValid;
        saved = p_prot->transport.unit_config_ext_saved(&p_prot->unitConfigExt,
                                                        changePw ? p_prot->password : NULL, changePw,
                                                        changePin ? p_prot->operatorPin : NULL, changePin);
        p_prot->authValid = wasValid;
    }
    memset(newPw, 0, sizeof(newPw));
    memset(newPin, 0, sizeof(newPin));

    p_prot->txBuf[PROT_HEADER_BYTES] = 1U;
    send_response(p_prot, seqId, PROT_OP_UNIT_CONFIG_EXT_SET,
                  saved ? PROT_STATUS_OK : PROT_STATUS_ERR_STORAGE, saved ? 1U : 0U);
}

static void copy_cstr_field(char *p_dst, const uint8_t *p_src, size_t fieldBytes)
{
    memcpy(p_dst, p_src, fieldBytes);
    p_dst[fieldBytes - 1U] = '\0';
}

static void handle_mqtt_config_get(ProtInstance_t *p_prot, uint16_t seqId)
{
    if (p_prot->transport.mqtt_config_get == NULL) {
        send_response(p_prot, seqId, PROT_OP_MQTT_CONFIG_GET, PROT_STATUS_ERR_OPCODE, 0U);
        return;
    }
    ProtMqttConfig_t cfg;
    ProtMqttStatus_t st;
    memset(&cfg, 0, sizeof(cfg));
    memset(&st, 0, sizeof(st));
    if (!p_prot->transport.mqtt_config_get(&cfg, &st)) {
        send_response(p_prot, seqId, PROT_OP_MQTT_CONFIG_GET, PROT_STATUS_ERR_STORAGE, 0U);
        return;
    }
    uint8_t *p_out = &p_prot->txBuf[PROT_HEADER_BYTES];
    memset(p_out, 0, PROT_MQTT_CONFIG_GET_BYTES);
    p_out[0] = cfg.enabled;
    p_out[1] = cfg.trigger;
    write_u16_le(&p_out[2], cfg.brokerPort);
    write_u32_le(&p_out[4], cfg.intervalMs);
    write_u16_le(&p_out[8], cfg.keepAliveSec);
    write_u16_le(&p_out[10], cfg.minGapMs);
    p_out[12] = (cfg.password[0] != '\0') ? PROT_MQTT_FLAG_HAS_PASSWORD : 0U;  /* never sent back */
    p_out[13] = st.state;
    p_out[14] = (uint8_t)st.lastError;
    write_u32_le(&p_out[16], st.publishCount);
    memcpy(&p_out[20],  cfg.brokerHost, PROT_MQTT_HOST_BYTES);
    memcpy(&p_out[68],  cfg.clientId,   PROT_MQTT_CLIENT_ID_BYTES);
    memcpy(&p_out[92],  cfg.username,   PROT_MQTT_USER_BYTES);
    memcpy(&p_out[124], cfg.baseTopic,  PROT_MQTT_TOPIC_BYTES);
    memset(&cfg, 0, sizeof(cfg));
    send_response(p_prot, seqId, PROT_OP_MQTT_CONFIG_GET, PROT_STATUS_OK, PROT_MQTT_CONFIG_GET_BYTES);
}

static void handle_mqtt_config_set(ProtInstance_t *p_prot, uint16_t seqId, const uint8_t *p_req, uint16_t reqLen)
{
    if (p_prot->transport.mqtt_config_set == NULL) {
        send_response(p_prot, seqId, PROT_OP_MQTT_CONFIG_SET, PROT_STATUS_ERR_OPCODE, 0U);
        return;
    }
    if (reqLen < PROT_MQTT_CONFIG_SET_BYTES || p_req[1] > (uint8_t)PROT_MQTT_TRIGGER_BOTH) {
        send_response(p_prot, seqId, PROT_OP_MQTT_CONFIG_SET, PROT_STATUS_ERR_PARAM, 0U);
        return;
    }
    ProtMqttConfig_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.enabled      = p_req[0] ? 1U : 0U;
    cfg.trigger      = p_req[1];
    cfg.brokerPort   = read_u16_le(&p_req[2]);
    cfg.intervalMs   = read_u32_le(&p_req[4]);
    cfg.keepAliveSec = read_u16_le(&p_req[8]);
    cfg.minGapMs     = read_u16_le(&p_req[10]);
    bool keepPw      = ((p_req[12] & PROT_MQTT_FLAG_KEEP_PASSWORD) != 0U);
    copy_cstr_field(cfg.brokerHost, &p_req[20],  PROT_MQTT_HOST_BYTES);
    copy_cstr_field(cfg.clientId,   &p_req[68],  PROT_MQTT_CLIENT_ID_BYTES);
    copy_cstr_field(cfg.username,   &p_req[92],  PROT_MQTT_USER_BYTES);
    copy_cstr_field(cfg.baseTopic,  &p_req[124], PROT_MQTT_TOPIC_BYTES);
    copy_cstr_field(cfg.password,   &p_req[172], PROT_MQTT_PASS_BYTES);

    bool ok = p_prot->transport.mqtt_config_set(&cfg, keepPw);
    memset(&cfg, 0, sizeof(cfg));
    if (ok) {
        p_prot->txBuf[PROT_HEADER_BYTES] = 1U;
        send_response(p_prot, seqId, PROT_OP_MQTT_CONFIG_SET, PROT_STATUS_OK, 1U);
    } else {
        send_response(p_prot, seqId, PROT_OP_MQTT_CONFIG_SET, PROT_STATUS_ERR_STORAGE, 0U);
    }
}

static void handle_mqtt_map_get(ProtInstance_t *p_prot, uint16_t seqId, const uint8_t *p_req, uint16_t reqLen)
{
    if (p_prot->transport.mqtt_map_get == NULL) {
        send_response(p_prot, seqId, PROT_OP_MQTT_MAP_GET, PROT_STATUS_ERR_OPCODE, 0U);
        return;
    }
    uint8_t total = 0U;
    const ProtMqttMapEntry_t *p_map = p_prot->transport.mqtt_map_get(&total);
    if (p_map == NULL || total > PROT_MAX_MQTT_MAP_ENTRIES) {
        total = 0U;
    }
    uint8_t offset = (reqLen >= 1U) ? p_req[0] : 0U;
    if (offset > total) {
        send_response(p_prot, seqId, PROT_OP_MQTT_MAP_GET, PROT_STATUS_ERR_PARAM, 0U);
        return;
    }
    uint8_t n = (uint8_t)(total - offset);
    if (n > PROT_MQTT_MAP_PAGE_ENTRIES) {
        n = PROT_MQTT_MAP_PAGE_ENTRIES;
    }
    uint8_t *p_out = &p_prot->txBuf[PROT_HEADER_BYTES];
    p_out[0] = total;
    p_out[1] = offset;
    p_out[2] = n;
    for (uint8_t i = 0U; i < n; i++) {
        const ProtMqttMapEntry_t *e = &p_map[offset + i];
        uint8_t *p_e = &p_out[3U + ((uint16_t)i * PROT_MQTT_MAP_ENTRY_BYTES)];
        uint32_t dbBits;
        memcpy(&dbBits, &e->deadband, sizeof(dbBits));
        p_e[0] = e->targetKind;
        p_e[1] = e->flags;
        write_u16_le(&p_e[2], e->targetIdx);
        write_u32_le(&p_e[4], dbBits);
        p_e[8] = e->decimals;
        memcpy(&p_e[9], e->name, PROT_MQTT_NAME_BYTES);
    }
    send_response(p_prot, seqId, PROT_OP_MQTT_MAP_GET, PROT_STATUS_OK,
                  (uint16_t)(3U + ((uint16_t)n * PROT_MQTT_MAP_ENTRY_BYTES)));
}

static void handle_mqtt_map_set(ProtInstance_t *p_prot, uint16_t seqId, const uint8_t *p_req, uint16_t reqLen)
{
    if (p_prot->transport.mqtt_map_set_page == NULL) {
        send_response(p_prot, seqId, PROT_OP_MQTT_MAP_SET, PROT_STATUS_ERR_OPCODE, 0U);
        return;
    }
    if (reqLen < 3U) {
        send_response(p_prot, seqId, PROT_OP_MQTT_MAP_SET, PROT_STATUS_ERR_PARAM, 0U);
        return;
    }
    uint8_t total  = p_req[0];
    uint8_t offset = p_req[1];
    uint8_t n      = p_req[2];
    if (total > PROT_MAX_MQTT_MAP_ENTRIES || n > PROT_MQTT_MAP_PAGE_ENTRIES ||
        (uint16_t)offset + n > total ||
        reqLen < (uint16_t)(3U + ((uint16_t)n * PROT_MQTT_MAP_ENTRY_BYTES))) {
        send_response(p_prot, seqId, PROT_OP_MQTT_MAP_SET, PROT_STATUS_ERR_PARAM, 0U);
        return;
    }
    ProtMqttMapEntry_t entries[PROT_MQTT_MAP_PAGE_ENTRIES];
    for (uint8_t i = 0U; i < n; i++) {
        const uint8_t *p_e = &p_req[3U + ((uint16_t)i * PROT_MQTT_MAP_ENTRY_BYTES)];
        uint32_t dbBits = read_u32_le(&p_e[4]);
        entries[i].targetKind = p_e[0];
        entries[i].flags      = p_e[1];
        entries[i].targetIdx  = read_u16_le(&p_e[2]);
        memcpy(&entries[i].deadband, &dbBits, sizeof(dbBits));
        entries[i].decimals   = p_e[8];
        copy_cstr_field(entries[i].name, &p_e[9], PROT_MQTT_NAME_BYTES);
    }
    bool committed = false;
    if (!p_prot->transport.mqtt_map_set_page(total, offset, entries, n, &committed)) {
        /* committed: map applied in RAM but the EEPROM write failed */
        send_response(p_prot, seqId, PROT_OP_MQTT_MAP_SET,
                      committed ? PROT_STATUS_ERR_STORAGE : PROT_STATUS_ERR_PARAM, 0U);
        return;
    }
    p_prot->txBuf[PROT_HEADER_BYTES] = committed ? 1U : 0U;
    send_response(p_prot, seqId, PROT_OP_MQTT_MAP_SET, PROT_STATUS_OK, 1U);
}

static void dispatch_frame(ProtInstance_t *p_prot)
{
    uint8_t        verFlags   = p_prot->rxBuf[2];
    uint8_t        stationId  = p_prot->rxBuf[3];
    uint16_t       seqId      = read_u16_le(&p_prot->rxBuf[4]);
    uint8_t        opcode     = p_prot->rxBuf[6];
    uint16_t       payloadLen = p_prot->rxExpectedPayload;
    uint8_t       *p_payload  = &p_prot->rxBuf[PROT_HEADER_BYTES];

    bool           rs485      = (p_prot->transport.kind == PROT_TRANSPORT_RS485);

    p_prot->replySuppressed = false;
    if (rs485 &&
        stationId != PROT_STATION_P2P &&
        stationId != PROT_STATION_BROADCAST &&
        stationId != p_prot->transport.stationId) {
        return;
    }

    p_prot->replyEncrypted = false;
    p_prot->replyV2        = false;
    p_prot->replyV2Ctr     = 0U;
    uint16_t crcCalc = PROT_CalcCrc16(p_prot->rxBuf, (uint16_t)(PROT_HEADER_BYTES + payloadLen));
    uint16_t crcRx   = read_u16_le(&p_prot->rxBuf[PROT_HEADER_BYTES + payloadLen]);
    if (crcCalc != crcRx) {
        // On a bus a corrupt frame may have been for another station: stay silent.
        if (!rs485) {
            send_response(p_prot, seqId, opcode, PROT_STATUS_ERR_CRC, 0U);
        }
        return;
    }

    // A response (another station's reply, or our own echo) is never executed as a request.
    if ((verFlags & PROT_FLAG_RESPONSE) != 0U) {
        return;
    }
    if ((verFlags & PROT_VERSION_MASK) != PROT_VERSION_1) {
        if (!rs485) {
            send_response(p_prot, seqId, opcode, PROT_STATUS_ERR_PARAM, 0U);
        }
        return;
    }
    // Broadcast on a bus: every station executes it, none answers (the replies would collide).
    if (rs485 && stationId == PROT_STATION_BROADCAST) {
        p_prot->replySuppressed = true;
    }

    bool isV2        = ((verFlags & PROT_FLAG_MAC) != 0U);
    bool isLegacyEnc = ((verFlags & PROT_FLAG_ENCRYPTED) != 0U);
    if (isV2 && isLegacyEnc) {
        send_response(p_prot, seqId, opcode, PROT_STATUS_ERR_AUTH, 0U);
        return;
    }

    if (p_prot->framingV2) {
        if (!p_prot->authValid) {
            send_response(p_prot, seqId, opcode, PROT_STATUS_ERR_AUTH, 0U);
            return;
        }
        if (!isV2) {
            /* AUTH_VERIFY stays plaintext: a client that restarted has lost the keys, and over
             * USB or RS485 the session outlives it. A proof needs a fresh challenge and the
             * password; a wrong one changes nothing here. */
            if (isLegacyEnc ||
                (opcode != PROT_OP_PING && opcode != PROT_OP_GET_INFO &&
                 opcode != PROT_OP_AUTH_CHALLENGE && opcode != PROT_OP_AUTH_VERIFY)) {
                send_response(p_prot, seqId, opcode, PROT_STATUS_ERR_AUTH, 0U);
                return;
            }
        } else {
            if (payloadLen < PROT_V2_OVERHEAD_BYTES) {
                send_response(p_prot, seqId, opcode, PROT_STATUS_ERR_AUTH, 0U);
                return;
            }
            uint32_t       ctr      = read_u32_le(&p_payload[0]);
            uint16_t       plainLen = (uint16_t)(payloadLen - PROT_V2_OVERHEAD_BYTES);
            uint8_t       *p_cipher = &p_payload[PROT_V2_CTR_BYTES];
            const uint8_t *p_rxTag  = &p_payload[PROT_V2_CTR_BYTES + plainLen];
            uint8_t        calcTag[MARA_SHA256_BYTES];

            prot_v2_compute_tag(p_prot->v2MacKey, PROT_CRYPT_DIR_REQ, p_prot->rxBuf,
                                &p_payload[0], p_cipher, plainLen, calcTag);
            if (!MaraCrypto_Equal(calcTag, p_rxTag, PROT_V2_TAG_BYTES) ||
                ctr <= p_prot->v2LastCtr) {
                memset(calcTag, 0, sizeof(calcTag));
                send_response(p_prot, seqId, opcode, PROT_STATUS_ERR_AUTH, 0U);
                return;
            }
            memset(calcTag, 0, sizeof(calcTag));

            p_prot->v2LastCtr = ctr;
            if (plainLen > 0U) {
                prot_v2_crypt(p_prot->v2EncKey, PROT_CRYPT_DIR_REQ, ctr, p_cipher, plainLen);
            }
            p_payload          = p_cipher;
            payloadLen         = plainLen;
            p_prot->replyV2    = true;
            p_prot->replyV2Ctr = ctr;
        }
    } else {
        if (isV2) {
            send_response(p_prot, seqId, opcode, PROT_STATUS_ERR_AUTH, 0U);
            return;
        }
        if (isLegacyEnc) {
            if (!p_prot->authValid) {
                send_response(p_prot, seqId, opcode, PROT_STATUS_ERR_AUTH, 0U);
                return;
            }
            if (p_prot->legacyEncSeen && seqId <= p_prot->legacyLastSeq) {
                /* Prevent 16-bit seq wrap or replay from reusing a legacy XOR keystream. */
                PROT_Logout(p_prot);
                send_response(p_prot, seqId, opcode, PROT_STATUS_ERR_AUTH, 0U);
                return;
            }
            p_prot->legacyEncSeen = true;
            p_prot->legacyLastSeq = seqId;
            if (payloadLen > 0U) {
                prot_crypt_payload(p_prot->sessionKey, seqId, PROT_CRYPT_DIR_REQ, p_payload, payloadLen);
            }
            p_prot->replyEncrypted = true;
        }
    }

    if (p_prot->authRequired && !p_prot->authValid &&
        opcode != PROT_OP_PING && opcode != PROT_OP_GET_INFO &&
        opcode != PROT_OP_AUTH_CHALLENGE && opcode != PROT_OP_AUTH_VERIFY) {
        send_response(p_prot, seqId, opcode, PROT_STATUS_ERR_AUTH, 0U);
        return;
    }

    ProtInstance_t *prevOwner = s_dispatchOwner;
    s_dispatchOwner = p_prot;
    switch (opcode) {
        case PROT_OP_PING:             handle_ping(p_prot, seqId, p_payload, payloadLen); break;
        case PROT_OP_GET_INFO:         handle_get_info(p_prot, seqId); break;
        case PROT_OP_AUTH_CHALLENGE:   handle_auth_challenge(p_prot, seqId); break;
        case PROT_OP_AUTH_VERIFY:      handle_auth_verify(p_prot, seqId, p_payload, payloadLen); break;
        case PROT_OP_VM_STATUS:        handle_vm_status(p_prot, seqId); break;
        case PROT_OP_VM_CONTROL:       handle_vm_control(p_prot, seqId, p_payload, payloadLen); break;
        case PROT_OP_VM_UPLOAD_BEGIN:  handle_upload_begin(p_prot, seqId, p_payload, payloadLen); break;
        case PROT_OP_VM_UPLOAD_CHUNK:  handle_upload_chunk(p_prot, seqId, p_payload, payloadLen); break;
        case PROT_OP_VM_UPLOAD_COMMIT: handle_upload_commit(p_prot, seqId, p_payload, payloadLen); break;
        case PROT_OP_WATCH_SUBSCRIBE:  handle_watch_subscribe(p_prot, seqId, p_payload, payloadLen); break;
        case PROT_OP_WATCH_POLL:       handle_watch_poll(p_prot, seqId, p_payload, payloadLen); break;
        case PROT_OP_SLOT_READ_BATCH:  handle_slot_read_batch(p_prot, seqId, p_payload, payloadLen); break;
        case PROT_OP_SLOT_WRITE_BATCH: handle_slot_write_batch(p_prot, seqId, p_payload, payloadLen); break;
        case PROT_OP_RTC_GET: {
            if (p_prot->transport.rtc_get != NULL) {
                uint64_t raw = (uint64_t)p_prot->transport.rtc_get();
                for (uint8_t i = 0U; i < 8U; i++) {
                    p_prot->txBuf[PROT_HEADER_BYTES + i] = (uint8_t)((raw >> (i * 8U)) & 0xFFU);
                }
                send_response(p_prot, seqId, opcode, PROT_STATUS_OK, 8U);
            } else {
                send_response(p_prot, seqId, opcode, PROT_STATUS_ERR_OPCODE, 0U);
            }
            break;
        }
        case PROT_OP_RTC_SET: {
            if (payloadLen < 8U) {
                send_response(p_prot, seqId, opcode, PROT_STATUS_ERR_PARAM, 0U);
            } else if (p_prot->transport.rtc_set != NULL) {
                uint64_t raw = 0U;
                for (uint8_t i = 0U; i < 8U; i++) {
                    raw |= ((uint64_t)p_payload[i]) << (i * 8U);
                }
                bool ok = p_prot->transport.rtc_set((int64_t)raw);
                send_response(p_prot, seqId, opcode, ok ? PROT_STATUS_OK : PROT_STATUS_ERR_PARAM, 0U);
            } else {
                send_response(p_prot, seqId, opcode, PROT_STATUS_ERR_OPCODE, 0U);
            }
            break;
        }
        case PROT_OP_ONEWIRE_SCAN: {
            if (p_prot->transport.onewire_scan != NULL) {
                uint8_t dioPin = (payloadLen >= 1U) ? p_payload[0] : 13U;
                uint8_t roms[8U * 8U];
                uint8_t count = p_prot->transport.onewire_scan(dioPin, roms, 8U);
                if (count == PROT_ONEWIRE_PIN_BUSY) {
                    send_response(p_prot, seqId, opcode, PROT_STATUS_ERR_BUSY, 0U);
                    break;
                }
                if (count > 8U) { count = 8U; }
                p_prot->txBuf[PROT_HEADER_BYTES] = count;
                if (count > 0U) {
                    memcpy(&p_prot->txBuf[PROT_HEADER_BYTES + 1U], roms, (size_t)count * 8U);
                }
                send_response(p_prot, seqId, opcode, PROT_STATUS_OK, (uint16_t)(1U + (count * 8U)));
            } else {
                send_response(p_prot, seqId, opcode, PROT_STATUS_ERR_OPCODE, 0U);
            }
            break;
        }
        case PROT_OP_UNIT_CONFIG_GET:  handle_unit_config_get(p_prot, seqId); break;
        case PROT_OP_UNIT_CONFIG_SET:  handle_unit_config_set(p_prot, seqId, p_payload, payloadLen); break;
        case PROT_OP_MODBUS_MAP_GET: {
            if (p_prot->transport.modbus_map_get != NULL) {
                ProtModbusMapEntry_t entries[PROT_MAX_MODBUS_MAP_ENTRIES];
                uint8_t count = p_prot->transport.modbus_map_get(entries, PROT_MAX_MODBUS_MAP_ENTRIES);
                if (count > PROT_MAX_MODBUS_MAP_ENTRIES) {
                    count = PROT_MAX_MODBUS_MAP_ENTRIES;
                }
                uint8_t *p_out = &p_prot->txBuf[PROT_HEADER_BYTES];
                p_out[0] = count;
                for (uint8_t i = 0U; i < count; i++) {
                    uint16_t off = (uint16_t)(1U + ((uint16_t)i * 8U));
                    p_out[off + 0U] = entries[i].table;
                    p_out[off + 1U] = entries[i].targetKind;
                    write_u16_le(&p_out[off + 2U], entries[i].modbusAddr);
                    write_u16_le(&p_out[off + 4U], entries[i].targetIdx);
                    p_out[off + 6U] = entries[i].flags;
                    p_out[off + 7U] = entries[i].reserved;
                }
                send_response(p_prot, seqId, opcode, PROT_STATUS_OK, (uint16_t)(1U + ((uint16_t)count * 8U)));
            } else {
                send_response(p_prot, seqId, opcode, PROT_STATUS_ERR_OPCODE, 0U);
            }
            break;
        }
        case PROT_OP_MODBUS_MAP_SET: {
            if (p_prot->transport.modbus_map_set == NULL) {
                send_response(p_prot, seqId, opcode, PROT_STATUS_ERR_OPCODE, 0U);
                break;
            }
            if (payloadLen < 1U) {
                send_response(p_prot, seqId, opcode, PROT_STATUS_ERR_PARAM, 0U);
                break;
            }
            uint8_t count = p_payload[0];
            if (count > PROT_MAX_MODBUS_MAP_ENTRIES || payloadLen < (uint16_t)(1U + ((uint16_t)count * 8U))) {
                send_response(p_prot, seqId, opcode, PROT_STATUS_ERR_PARAM, 0U);
                break;
            }
            ProtModbusMapEntry_t entries[PROT_MAX_MODBUS_MAP_ENTRIES];
            for (uint8_t i = 0U; i < count; i++) {
                uint16_t off = (uint16_t)(1U + ((uint16_t)i * 8U));
                entries[i].table      = p_payload[off + 0U];
                entries[i].targetKind = p_payload[off + 1U];
                entries[i].modbusAddr = read_u16_le(&p_payload[off + 2U]);
                entries[i].targetIdx  = read_u16_le(&p_payload[off + 4U]);
                entries[i].flags      = p_payload[off + 6U];
                entries[i].reserved   = p_payload[off + 7U];
            }
            if (p_prot->transport.modbus_map_set(entries, count)) {
                p_prot->txBuf[PROT_HEADER_BYTES] = 1U;
                send_response(p_prot, seqId, opcode, PROT_STATUS_OK, 1U);
            } else {
                send_response(p_prot, seqId, opcode, PROT_STATUS_ERR_STORAGE, 0U);
            }
            break;
        }
        case PROT_OP_MQTT_CONFIG_GET:  handle_mqtt_config_get(p_prot, seqId); break;
        case PROT_OP_MQTT_CONFIG_SET:  handle_mqtt_config_set(p_prot, seqId, p_payload, payloadLen); break;
        case PROT_OP_MQTT_MAP_GET:        handle_mqtt_map_get(p_prot, seqId, p_payload, payloadLen); break;
        case PROT_OP_MQTT_MAP_SET:        handle_mqtt_map_set(p_prot, seqId, p_payload, payloadLen); break;
        case PROT_OP_UNIT_CONFIG_EXT_GET: handle_unit_config_ext_get(p_prot, seqId); break;
        case PROT_OP_UNIT_CONFIG_EXT_SET: handle_unit_config_ext_set(p_prot, seqId, p_payload, payloadLen); break;
        case PROT_OP_FW_ENTER_ROM_DFU: {
            if (p_prot->transport.enter_dfu == NULL) {
                // ROM DFU works only over USB; elsewhere it would leave the PLC offline.
                send_response(p_prot, seqId, opcode, PROT_STATUS_ERR_OPCODE, 0U);
            } else if (payloadLen >= 4U && read_u32_le(p_payload) == PROT_DFU_MAGIC) {
                p_prot->txBuf[PROT_HEADER_BYTES] = 1U;
                send_response(p_prot, seqId, opcode, PROT_STATUS_OK, 1U);
                p_prot->transport.enter_dfu();
            } else {
                send_response(p_prot, seqId, opcode, PROT_STATUS_ERR_PARAM, 0U);
            }
            break;
        }
        default:
            send_response(p_prot, seqId, opcode, PROT_STATUS_ERR_OPCODE, 0U);
            break;
    }
    s_dispatchOwner = prevOwner;

    if (p_prot->framingV2 && p_prot->v2LastCtr == UINT32_MAX) {
        /* 32-bit counter reached its maximum; require a fresh login before any more commands. */
        PROT_Logout(p_prot);
    }
}

uint16_t PROT_CalcCrc16(const uint8_t *p_data, uint16_t lenBytes)
{
    uint16_t crc = PROT_CRC16_INIT;
    for (uint16_t i = 0U; i < lenBytes; i++) {
        crc ^= (uint16_t)p_data[i] << 8U;
        for (uint8_t bit = 0U; bit < 8U; bit++) {
            if ((crc & 0x8000U) != 0U) {
                crc = (uint16_t)((crc << 1U) ^ PROT_CRC16_POLY);
            } else {
                crc <<= 1U;
            }
        }
    }
    return crc;
}

bool PROT_Init(ProtInstance_t *p_prot, VmInstance_t *p_vm, const ProtTransport_t *p_transport)
{
    if (p_prot == NULL || p_vm == NULL || p_transport == NULL) {
        return false;
    }
    memset(p_prot, 0, sizeof(*p_prot));
    p_prot->p_vm      = p_vm;
    p_prot->transport = *p_transport;
    if (p_prot->transport.maxMtuBytes == 0U || p_prot->transport.maxMtuBytes > PROT_MAX_PAYLOAD_BYTES) {
        p_prot->transport.maxMtuBytes = PROT_MAX_PAYLOAD_BYTES;
    }
    p_prot->rxState = PROT_RX_SOF0;
    const char *p_pw = (p_transport->p_password != NULL) ? p_transport->p_password : "admin";
    strncpy(p_prot->password, p_pw, PROT_MAX_PASSWORD_BYTES);
    p_prot->password[PROT_MAX_PASSWORD_BYTES] = '\0';
    p_prot->authRequired = (p_prot->password[0] != '\0');
    p_prot->authValid    = !p_prot->authRequired;
    strncpy(p_prot->unitConfig.unitName, "PLC-1", 15U);
    p_prot->unitConfig.stationId         = p_prot->transport.stationId ? p_prot->transport.stationId : 1U;
    p_prot->unitConfig.ipMode            = 0U;
    p_prot->unitConfig.staticIp[0]       = 192U; p_prot->unitConfig.staticIp[1] = 168U;
    p_prot->unitConfig.staticIp[2]       = 1U;   p_prot->unitConfig.staticIp[3] = 50U;
    p_prot->unitConfig.subnetMask[0]     = 255U; p_prot->unitConfig.subnetMask[1] = 255U;
    p_prot->unitConfig.subnetMask[2]     = 255U; p_prot->unitConfig.subnetMask[3] = 0U;
    p_prot->unitConfig.gateway[0]        = 192U; p_prot->unitConfig.gateway[1] = 168U;
    p_prot->unitConfig.gateway[2]        = 1U;   p_prot->unitConfig.gateway[3] = 1U;
    p_prot->unitConfig.tcpPort           = 5020U;
    p_prot->unitConfig.runOutputPin      = 0xFFU;
    p_prot->unitConfig.faultOutputPin    = 0xFFU;
    p_prot->unitConfig.estopOutputPin    = 0xFFU;
    p_prot->unitConfig.bootMode          = 0U;
    p_prot->unitConfig.safeOutputsOnStop = 1U;
    p_prot->unitConfig.watchdogEnabled   = 1U;
    p_prot->unitConfig.rs485Mode         = (uint8_t)PROT_RS485_MODE_MARAPROT;
    p_prot->unitConfig.rs485BaudIndex    = 4U;
    p_prot->unitConfigExt.layoutVersion  = PROT_UNIT_CONFIG_EXT_VER;
    p_prot->unitConfigExt.dstRule        = PROT_DST_NONE;
    p_prot->unitConfigExt.utcOffsetMin   = 0;
    return true;
}

void PROT_Logout(ProtInstance_t *p_prot)
{
    if (p_prot == NULL || p_prot == s_dispatchOwner) {
        return;
    }
    // authValid false also when no password is set: plaintext still passes the gate, but an
    // encrypted/v2 frame needs a fresh AUTH_VERIFY instead of reusing stale session keys.
    p_prot->authValid          = false;
    p_prot->authChallengeValid = false;
    p_prot->replyEncrypted     = false;
    p_prot->framingV2          = false;
    p_prot->replyV2            = false;
    p_prot->legacyEncSeen      = false;
    p_prot->legacyLastSeq      = 0U;
    p_prot->v2LastCtr          = 0U;
    p_prot->replyV2Ctr         = 0U;
    memset(p_prot->sessionKey, 0, sizeof(p_prot->sessionKey));
    memset(p_prot->v2MacKey, 0, sizeof(p_prot->v2MacKey));
    memset(p_prot->v2EncKey, 0, sizeof(p_prot->v2EncKey));
}

void PROT_ResetSession(ProtInstance_t *p_prot)
{
    if (p_prot == NULL) {
        return;
    }
    p_prot->rxState = PROT_RX_SOF0;
    p_prot->rxPos   = 0U;
    PROT_Logout(p_prot);
    p_prot->watchCount  = 0U;
    p_prot->watchEpoch  = 0U;
    p_prot->watchCursor = 0U;
    memset(p_prot->watchOwed, 0, sizeof(p_prot->watchOwed));
    upload_end(p_prot);
}

void PROT_Poll(ProtInstance_t *p_prot)
{
    if (p_prot == NULL || !p_prot->uploadActive) {
        return;
    }
    if ((prot_now_ms(p_prot) - p_prot->uploadLastMs) >= PROT_UPLOAD_IDLE_MS) {
        upload_end(p_prot);
    }
}

void PROT_FeedByte(ProtInstance_t *p_prot, uint8_t byte)
{
    if (p_prot == NULL) {
        return;
    }

    // Drop a partial frame after a gap, so a lost byte or a client that went away cannot
    // swallow the next frames.
    uint32_t nowMs = prot_now_ms(p_prot);
    if (p_prot->rxState != PROT_RX_SOF0 && (nowMs - p_prot->rxLastByteMs) >= PROT_RX_GAP_TIMEOUT_MS) {
        p_prot->rxState = PROT_RX_SOF0;
    }
    p_prot->rxLastByteMs = nowMs;

    switch (p_prot->rxState) {
        case PROT_RX_SOF0:
            if (byte == PROT_MAGIC_0) {
                p_prot->rxBuf[0] = byte;
                p_prot->rxState  = PROT_RX_SOF1;
            }
            break;

        case PROT_RX_SOF1:
            if (byte == PROT_MAGIC_1) {
                p_prot->rxBuf[1] = byte;
                p_prot->rxPos    = 2U;
                p_prot->rxState  = PROT_RX_HEADER;
            } else if (byte != PROT_MAGIC_0) {
                p_prot->rxState  = PROT_RX_SOF0;
            }
            break;

        case PROT_RX_HEADER:
            p_prot->rxBuf[p_prot->rxPos++] = byte;
            if (p_prot->rxPos >= PROT_HEADER_BYTES) {
                p_prot->rxExpectedPayload = read_u16_le(&p_prot->rxBuf[8]);
                if (p_prot->rxExpectedPayload > PROT_MAX_PAYLOAD_BYTES) {
                    p_prot->rxState = PROT_RX_SOF0;
                } else if (p_prot->rxExpectedPayload == 0U) {
                    p_prot->rxState = PROT_RX_CRC0;
                } else {
                    p_prot->rxState = PROT_RX_PAYLOAD;
                }
            }
            break;

        case PROT_RX_PAYLOAD:
            p_prot->rxBuf[p_prot->rxPos++] = byte;
            if (p_prot->rxPos >= (uint16_t)(PROT_HEADER_BYTES + p_prot->rxExpectedPayload)) {
                p_prot->rxState = PROT_RX_CRC0;
            }
            break;

        case PROT_RX_CRC0:
            p_prot->rxBuf[p_prot->rxPos++] = byte;
            p_prot->rxState = PROT_RX_CRC1;
            break;

        case PROT_RX_CRC1:
            p_prot->rxBuf[p_prot->rxPos++] = byte;
            p_prot->rxState = PROT_RX_SOF0;
            dispatch_frame(p_prot);
            break;

        default:
            p_prot->rxState = PROT_RX_SOF0;
            break;
    }
}

void PROT_FeedBuffer(ProtInstance_t *p_prot, const uint8_t *p_data, uint16_t lenBytes)
{
    if (p_prot == NULL || p_data == NULL) {
        return;
    }
    for (uint16_t i = 0U; i < lenBytes; i++) {
        PROT_FeedByte(p_prot, p_data[i]);
    }
}
