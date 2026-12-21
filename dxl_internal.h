#ifndef DXL_INTERNAL_H
#define DXL_INTERNAL_H

#include "dxl_bus.h"
#include "dxl_protocol2.h"

/* Internal port API. Collector sees a growing, read-only prefix of rx. */
typedef DXL_Result (*DXL_Collector)(DXL_Bus *, uint16_t, void *);
bool dxl_port_valid(const DXL_Bus *bus);
DXL_Result dxl_transfer(DXL_Bus *bus, uint8_t id, uint8_t instruction,
                        const uint8_t *params, uint16_t size,
                        DXL_Collector collect, void *context, uint32_t deadline);

typedef struct {
    const DXL_Group *group;
    DXL_Bus *bus;
    uint32_t start, deadline;
    bool groupRead;
} DXL_Transaction;

static inline DXL_Group dxl_single(DXL_Device *d)
{
    return (DXL_Group){.bus = d ? d->bus : NULL, .count = 1, .members = {d}};
}

DXL_Result dxl_deadline(uint32_t start, DXL_Time time, uint32_t *end);
bool dxl_registered(const DXL_Bus *bus, const DXL_Device *device);
DXL_Result dxl_validate_group(const DXL_Group *group);
DXL_Result dxl_begin_bus(DXL_Transaction *t, DXL_Bus *bus, DXL_Time time);
DXL_Result dxl_begin(DXL_Transaction *t, const DXL_Group *g, DXL_Time time);
DXL_Result dxl_finish(DXL_Transaction *t, DXL_Result rc);
DXL_Result dxl_read_stage(DXL_Transaction *t, bool sync, DXL_ReadMode mode,
                          uint16_t address, size_t width);
DXL_Result dxl_write_rows(DXL_Transaction *t, bool sync, uint16_t address, size_t width,
                          const uint8_t *data, DXL_WriteReply reply);
#endif
