#ifndef DXL_PROTOCOL2_H
#define DXL_PROTOCOL2_H

#include <stdint.h>
#include <stddef.h>

#define DXL_BROADCAST_ID 0xfeu
#define DXL_MAX_ID       0xfcu
#define DXL_STATUS       0x55u
#define DXL_STATUS_OVERHEAD 11u
#define DXL_MAX_DATA 10u
#define DXL_MAX_STATUS 25u

typedef enum {
    DXL_OK = 0,
    DXL_MORE,                   /* incomplete packet */
    DXL_ERR_INVALID_PARAM,
    DXL_ERR_BUSY,
    DXL_ERR_TX_START,
    DXL_ERR_TX_TIMEOUT,
    DXL_ERR_RX_START,
    DXL_ERR_RX_TIMEOUT,
    DXL_ERR_UART,
    DXL_ERR_DMA,
    DXL_ERR_DMA_STOP,
    DXL_ERR_HEADER,
    DXL_ERR_LENGTH,
    DXL_ERR_CRC,
    DXL_ERR_ID,
    DXL_ERR_DUPLICATE_ID,
    DXL_ERR_BUFFER_FULL,
    DXL_ERR_INSTRUCTION,
    DXL_ERR_DEVICE,
    DXL_ERR_HW_ALERT,
    DXL_ERR_DEADLINE,
    DXL_ERR_RECOVERY,
    DXL_ERR_UNSUPPORTED,
    DXL_ERR_LIMIT
} DXL_Result;

typedef struct {
    uint8_t id, error, size;
    uint8_t data[DXL_MAX_DATA];
} DXL_Status;

static inline uint16_t dxl_u16(const uint8_t *p)
{
    return (uint16_t)(p[0] | ((uint16_t)p[1] << 8));
}

uint16_t updateCRC(uint16_t seed, const uint8_t *data, uint16_t size);

/* Payload starts after instruction. Output length includes header and CRC. */
DXL_Result dxl_encode(uint8_t *out, uint16_t capacity, uint16_t *written,
                      uint8_t id, uint8_t instruction, const uint8_t *payload, uint16_t size);

/* Validate one raw frame, leaving any following bytes for the caller. */
DXL_Result dxl_frame(const uint8_t *raw, uint16_t available, uint16_t max_size,
                     uint16_t *wire_size);
DXL_Result dxl_status(const uint8_t *raw, uint16_t available, DXL_Status *status,
                      uint16_t *wire_size);
/* Fast Sync Read uses one unstuffed frame, including inter-device CRC bytes. */
DXL_Result dxl_fast_frame(const uint8_t *raw, uint16_t available, uint8_t count, uint8_t width);
#endif
