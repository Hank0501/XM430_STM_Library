#ifndef DXL_PORT_STM32_H
#define DXL_PORT_STM32_H

#include "dxl_bus.h"
#include "dxl_protocol2.h"

/* Internal port API. Collector sees a growing, read-only prefix of rx. */
typedef DXL_Result (*DXL_Collector)(DXL_Bus *, uint16_t, void *);
bool dxl_port_valid(const DXL_Bus *bus);
bool dxl_expired(uint32_t now, uint32_t deadline);
DXL_Result dxl_transfer(DXL_Bus *bus, uint8_t id, uint8_t instruction,
                        const uint8_t *params, uint16_t size,
                        DXL_Collector collect, void *context, uint32_t deadline);
#endif
