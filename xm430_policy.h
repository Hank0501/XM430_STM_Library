#ifndef XM430_POLICY_H
#define XM430_POLICY_H

/* Shared by raw and named operations. Unknown models keep their own wire semantics. */
#include "dxl_bus.h"
#include "control_table.h"
#include "dxl_protocol2.h"

static inline bool xm430_known(const DXL_Device *d)
{
    return d->identified && (d->info.modelNumber == XM430_W350_MODEL ||
                             d->info.modelNumber == XM430_W210_MODEL);
}

static inline bool xm430_fast(const DXL_Device *d)
{
    return xm430_known(d) && d->info.firmwareVersion >= XM430_FAST_MIN_FW;
}

static inline void dxl_forget_settings(DXL_Device *d)
{
    d->returnLevel = UINT8_MAX;
    d->currentLimitKnown = false;
}


/* straddling a protected field must never bypass validation */
static inline bool xm430_overlaps(uint16_t start, size_t n, uint16_t addr, unsigned size)
{
    return start < addr + size && addr < start + n;
}

static inline DXL_Result xm430_check_write(const DXL_Device *d, bool sync, uint16_t addr,
                                         size_t n, const uint8_t *bytes)
{
    if (xm430_overlaps(addr, n, XM430_ADDR_ID, 1)) {
        if (sync || n != 1 || bytes[0] > DXL_MAX_ID)
            return DXL_ERR_INVALID_PARAM;
        for (unsigned i = 0; i < d->bus->deviceCount; ++i)
            if (d->bus->devices[i] != d && d->bus->devices[i]->info.id == bytes[0])
                return DXL_ERR_DUPLICATE_ID;
    }
    if (xm430_overlaps(addr, n, XM430_ADDR_CURRENT_LIMIT, 2)) {
        if (addr != XM430_ADDR_CURRENT_LIMIT || n != 2)
            return DXL_ERR_INVALID_PARAM;
        if (dxl_u16(bytes) > XM430_CURRENT_MAX)
            return DXL_ERR_LIMIT;
    }
    if (xm430_overlaps(addr, n, XM430_ADDR_GOAL_CURRENT, 2)) {
        if (addr != XM430_ADDR_GOAL_CURRENT || n != 2)
            return DXL_ERR_INVALID_PARAM;
        int32_t raw = (int16_t)dxl_u16(bytes);
        if (!d->currentLimitKnown || raw > d->currentLimit || raw < -(int32_t)d->currentLimit)
            return DXL_ERR_LIMIT;
    }
    return DXL_OK;
}

static inline void xm430_invalidate(DXL_Device *d, uint16_t addr, size_t n)
{
    if (xm430_overlaps(addr, n, XM430_ADDR_CURRENT_LIMIT, 2) ||
        xm430_overlaps(addr, n, XM430_ADDR_DRIVE_MODE, 2))
        d->currentLimitKnown = false;
    if (xm430_overlaps(addr, n, XM430_ADDR_STATUS_RETURN_LEVEL, 1))
        d->returnLevel = UINT8_MAX;
    if (xm430_overlaps(addr, n, XM430_ADDR_BAUD_RATE, 1)) {
        dxl_forget_settings(d);
        d->identified = false;
    }
}

#endif
