#ifndef DXL_INTERNAL_H
#define DXL_INTERNAL_H

#include "dxl_bus.h"
#include "dxl_protocol2.h"

DXL_Result dxl_deadline(uint32_t start, DXL_Time time, uint32_t *end);
bool dxl_registered(const DXL_Bus *bus, const DXL_Device *device);
DXL_Result dxl_validate_group(const DXL_Group *group);

#endif
