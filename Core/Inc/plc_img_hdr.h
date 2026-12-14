// Portable EEPROM program image header pack and verify helpers (HAL-free).

#ifndef PLC_IMG_HDR_H
#define PLC_IMG_HDR_H

#ifdef __cplusplus
extern "C" {
#endif

#include "mara_vm.h"
#include <stddef.h>
#include <stdint.h>

#define PLC_IMG_HDR_MAGIC 0x4D464C45U

typedef struct {
    uint32_t magic;
    uint32_t imageSizeBytes;
    uint32_t imageCrc32;
    uint32_t headerCrc32; /* 0 = legacy (payload CRC32 only); != 0 = CRC32 of bytes 0..11 (0 mapped to 1) */
} PlcEepromHeader_t;

typedef enum {
    PLC_IMG_HDR_EMPTY = 0,     /* magic != PLC_IMG_HDR_MAGIC (blank or unprogrammed EEPROM) */
    PLC_IMG_HDR_OK_NEW,        /* new layout: headerCrc32 + full-image (header + payload) CRC32 verified */
    PLC_IMG_HDR_OK_LEGACY,     /* legacy layout (headerCrc32 == 0): payload CRC32 verified */
    PLC_IMG_HDR_ERR_SIZE,      /* magic matches, imageSizeBytes out of valid bounds */
    PLC_IMG_HDR_ERR_HDR_CRC,   /* headerCrc32 != 0 and fails header CRC check */
    PLC_IMG_HDR_ERR_IMG_CRC    /* imageCrc32 does not match stored image bytes */
} PlcImgHdrStatus_t;

static inline uint32_t plc_img_hdr_calc_crc(const PlcEepromHeader_t *p_hdr)
{
    uint8_t buf[12];
    uint32_t fields[3] = { p_hdr->magic, p_hdr->imageSizeBytes, p_hdr->imageCrc32 };
    for (uint32_t f = 0U; f < 3U; f++) {
        uint32_t v = fields[f];
        buf[(f * 4U) + 0U] = (uint8_t)(v & 0xFFU);
        buf[(f * 4U) + 1U] = (uint8_t)((v >> 8U) & 0xFFU);
        buf[(f * 4U) + 2U] = (uint8_t)((v >> 16U) & 0xFFU);
        buf[(f * 4U) + 3U] = (uint8_t)((v >> 24U) & 0xFFU);
    }
    uint32_t crc = VM_CalcCrc32(buf, (uint32_t)sizeof(buf));
    /* Reserve 0 to distinguish legacy records where the reserved field was zero. */
    return (crc == 0U) ? 1U : crc;
}

static inline void plc_img_hdr_build(PlcEepromHeader_t *p_out, const uint8_t *p_image, uint32_t lenBytes)
{
    if (p_out == NULL) {
        return;
    }
    p_out->magic          = PLC_IMG_HDR_MAGIC;
    p_out->imageSizeBytes = lenBytes;
    p_out->imageCrc32     = (p_image != NULL) ? VM_CalcCrc32(p_image, lenBytes) : 0U;
    p_out->headerCrc32    = plc_img_hdr_calc_crc(p_out);
}

static inline PlcImgHdrStatus_t plc_img_hdr_check_meta(const PlcEepromHeader_t *p_hdr)
{
    if (p_hdr == NULL || p_hdr->magic != PLC_IMG_HDR_MAGIC) {
        return PLC_IMG_HDR_EMPTY;
    }
    if (p_hdr->headerCrc32 != 0U && p_hdr->headerCrc32 != plc_img_hdr_calc_crc(p_hdr)) {
        return PLC_IMG_HDR_ERR_HDR_CRC;
    }
    if (p_hdr->imageSizeBytes < VM_HEADER_SIZE_BYTES || p_hdr->imageSizeBytes > VM_MAX_IMAGE_BYTES) {
        return PLC_IMG_HDR_ERR_SIZE;
    }
    return (p_hdr->headerCrc32 == 0U) ? PLC_IMG_HDR_OK_LEGACY : PLC_IMG_HDR_OK_NEW;
}

static inline PlcImgHdrStatus_t plc_img_hdr_verify_image(const PlcEepromHeader_t *p_hdr,
                                                         const uint8_t *p_image,
                                                         uint32_t lenBytes)
{
    PlcImgHdrStatus_t meta = plc_img_hdr_check_meta(p_hdr);
    if (meta != PLC_IMG_HDR_OK_NEW && meta != PLC_IMG_HDR_OK_LEGACY) {
        return meta;
    }
    if (p_image == NULL || lenBytes != p_hdr->imageSizeBytes || lenBytes < VM_HEADER_SIZE_BYTES) {
        return PLC_IMG_HDR_ERR_SIZE;
    }
    if (meta == PLC_IMG_HDR_OK_NEW) {
        uint32_t fullCrc = VM_CalcCrc32(p_image, lenBytes);
        return (fullCrc == p_hdr->imageCrc32) ? PLC_IMG_HDR_OK_NEW : PLC_IMG_HDR_ERR_IMG_CRC;
    }
    uint32_t payloadCrc = VM_CalcCrc32(&p_image[VM_HEADER_SIZE_BYTES], lenBytes - VM_HEADER_SIZE_BYTES);
    return (payloadCrc == p_hdr->imageCrc32) ? PLC_IMG_HDR_OK_LEGACY : PLC_IMG_HDR_ERR_IMG_CRC;
}

#ifdef __cplusplus
}
#endif

#endif // PLC_IMG_HDR_H
