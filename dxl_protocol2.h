#ifndef DXL_PROTOCOL2_H
#define DXL_PROTOCOL2_H

#include "dxl_types.h"

enum {
    INSTRUCTION_PING = 1, INSTRUCTION_READ = 2, INSTRUCTION_WRITE = 3,
    INSTRUCTION_FACTORY_RESET = 6, INSTRUCTION_SYNC_READ = 0x82,
    INSTRUCTION_SYNC_WRITE = 0x83, INSTRUCTION_FAST_SYNC_READ = 0x8a
};

#define DXL_BROADCAST_ID 0xfeu
#define DXL_MAX_ID       0xfcu
#define DXL_STATUS       0x55u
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
DXL_Result dxl_fast_frame(const uint8_t *raw, uint16_t available, uint8_t count, uint16_t width);
#endif
