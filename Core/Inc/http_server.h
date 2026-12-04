// Lightweight raw-LwIP HTTP/1.1 server: Web HMI hosting, MaraProt-over-HTTP and HMI upload.

#ifndef HTTP_SERVER_H
#define HTTP_SERVER_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

#define HTTP_SERVER_PORT       80U
#define HTTP_MAX_CONNS         6U

// HMI storage: flash sector 7 (excluded from the firmware region in the linker script).
#define HMI_FLASH_BASE         0x08060000UL
#define HMI_FLASH_SIZE         0x00020000UL
#define HMI_FLASH_MAGIC        0x484D4931UL   /* "HMI1" */
#define HMI_FLASH_FLAG_GZIP    0x0001U

typedef struct {
    uint32_t magic;
    uint32_t sizeBytes;
    uint32_t crc32;       /* CRC-32 (IEEE) of the sizeBytes following this header */
    uint16_t flags;
    uint16_t reserved;
} HmiFlashHeader_t;

#define HMI_MAX_BYTES          (HMI_FLASH_SIZE - sizeof(HmiFlashHeader_t))

// Start listening on port 80 (call from any task, Ethernet mode only).
void HTTP_Server_Init(void);

// Execute deferred MaraProt and flash jobs (call from the protocol task).
void HTTP_Server_Poll(void);

#ifdef __cplusplus
}
#endif

#endif // HTTP_SERVER_H
