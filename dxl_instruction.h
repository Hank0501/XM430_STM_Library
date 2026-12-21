#ifndef DXL_INSTRUCTION_H
#define DXL_INSTRUCTION_H

#include "dxl_bus.h"

enum {
    DXL_RESET_ALL = 0xff,
    DXL_RESET_KEEP_ID = 1,
    DXL_RESET_KEEP_ID_BAUD = 2
};

DXL_Result DXL_Ping(DXL_Device *device, DXL_DeviceInfo *out, DXL_Time time);
/* Broadcast discovery is only for a physically isolated device. */
DXL_Result DXL_FindSingle(DXL_Bus *bus, DXL_DeviceInfo *out, DXL_Time time);
DXL_Result DXL_FactoryReset(DXL_Device *device, uint8_t option, DXL_Time time);

/* Raw little-endian bytes. A sync row belongs to members[i] in group order.
 * Reads require capacity >= count * row width and publish only on success.
 * Writes require exactly count * row width. TX_ONLY and Sync Write have no ACK. */
DXL_Result DXL_ReadBlock(DXL_Device *device, uint16_t address,
                         uint8_t *out, size_t bytes, DXL_Time time);
DXL_Result DXL_WriteBlock(DXL_Device *device, uint16_t address,
                          const uint8_t *data, size_t bytes,
                          DXL_WriteReply reply, DXL_Time time);
DXL_Result DXL_SyncReadBlock(DXL_Group *group, DXL_ReadMode mode,
                             uint16_t address, uint16_t bytesPerDevice,
                             uint8_t *out, size_t capacityBytes, DXL_Time time);
DXL_Result DXL_SyncWriteBlock(DXL_Group *group, uint16_t address,
                              uint16_t bytesPerDevice, const uint8_t *data,
                              size_t totalBytes, DXL_Time time);

/* Little-endian helpers for unaligned register blocks. */
int16_t DXL_DecodeInt16(const uint8_t *data);
int32_t DXL_DecodeInt32(const uint8_t *data);

#endif
