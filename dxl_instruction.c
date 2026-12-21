#include "dxl_instruction.h"
#include "dxl_internal.h"
#include "dxl_port_stm32.h"
#include "xm430_policy.h"
#include <string.h>

typedef struct {
    const DXL_Group *group;
    uint8_t count, next, width;
    uint16_t cursor;
    bool discover, allowAlert;
} Replies;

int16_t DXL_DecodeInt16(const uint8_t *data)
{
    return (int16_t)dxl_u16(data);
}

int32_t DXL_DecodeInt32(const uint8_t *data)
{
    return (int32_t)(dxl_u16(data) | ((uint32_t)dxl_u16(data + 2) << 16));
}

static DXL_Result stage_status(DXL_Bus *b, Replies *r, const DXL_Status *status)
{
    unsigned i = r->next;
    if (!r->discover && status->id != r->group->members[i]->info.id) {
        for (unsigned j = 0; j < i; ++j)
            if (status->id == r->group->members[j]->info.id)
                return DXL_ERR_DUPLICATE_ID;
        return DXL_ERR_ID;
    }
    b->diag.deviceError[i] = status->error;
    if (status->error & 0x7f)
        return DXL_ERR_DEVICE;
    if ((status->error & 0x80) && !r->allowAlert)
        return DXL_ERR_HW_ALERT;
    if (status->size != r->width)
        return DXL_ERR_LENGTH;
    b->staged[i] = *status;
    b->diag.receivedMask |= (uint16_t)(1u << i);
    ++r->next;
    return DXL_OK;
}

static DXL_Result collect_standard(DXL_Bus *b, uint16_t filled, void *context)
{
    Replies *r = context;
    while (r->next < r->count) {
        uint16_t wire;
        DXL_Status s;
        DXL_Result rc = dxl_status(b->rx + r->cursor, filled - r->cursor, &s, &wire);
        if (rc != DXL_OK)
            return rc;
        rc = stage_status(b, r, &s);
        if (rc != DXL_OK)
            return rc;
        r->cursor += wire;
    }
    return filled == r->cursor ? DXL_OK : DXL_ERR_LENGTH;
}

static DXL_Result collect_fast(DXL_Bus *b, uint16_t filled, void *context)
{
    Replies *r = context;
    DXL_Result rc = dxl_fast_frame(b->rx, filled, r->count, r->width);
    if (rc != DXL_OK)
        return rc;
    /* The final CRC covers all the preceding segments, including their CRCs.
     * No byte stuffing or per-axis packet headers in this response. */
    const uint8_t *p = b->rx + 8;
    while (r->next < r->count) {
        DXL_Status status = {.error = p[0], .id = p[1], .size = r->width};
        memcpy(status.data, p + 2, r->width);
        rc = stage_status(b, r, &status);
        if (rc != DXL_OK)
            return rc;
        p += r->width + 4;
    }
    return DXL_OK;
}

/* A negative width means TX only. Width zero expects an empty status ACK. */
static DXL_Result request(DXL_Transaction *t, uint8_t id, uint8_t op,
                          const uint8_t *params, uint16_t size, int width, bool alert)
{
    DXL_Bus *b = t->bus;
    uint8_t n = t->group ? (uint8_t)t->group->count : 1;
    bool fast = op == INSTRUCTION_FAST_SYNC_READ;
    Replies r = {.group = t->group, .count = n, .width = (uint8_t)width,
                 .discover = t->group == NULL, .allowAlert = alert};
    if (width >= 0) {
        b->diag.expectedMask = (uint16_t)((1u << n) - 1u);
        b->diag.minRxBytes = fast ? 8u + n * (4u + width) : n * (DXL_STATUS_OVERHEAD + width);
    }
    DXL_Collector collect = fast ? collect_fast : collect_standard;
    return dxl_transfer(b, id, op, params, size, width < 0 ? NULL : collect, &r, t->deadline);
}

static DXL_Result ping(DXL_Transaction *t, DXL_Device *d, DXL_DeviceInfo *out)
{
    if (!out)
        return dxl_finish(t, DXL_ERR_INVALID_PARAM);
    DXL_Result rc = request(t, d ? d->info.id : DXL_BROADCAST_ID,
                            INSTRUCTION_PING, NULL, 0, 3, false);
    rc = dxl_finish(t, rc);
    if (rc == DXL_OK) {
        const DXL_Status *s = &t->bus->staged[0];
        DXL_DeviceInfo info = {s->id, dxl_u16(s->data), s->data[2]};
        if (d) {
            if (!d->identified || d->info.modelNumber != info.modelNumber ||
                d->info.firmwareVersion != info.firmwareVersion)
                dxl_forget_settings(d);
            d->info = info;
            d->identified = true;
        }
        *out = info;
    } else if (d) {
        /* Recovery restores UART state only. Require a fresh identification
         * and configuration reads before trusting this ID again. */
        d->identified = false;
        dxl_forget_settings(d);
    }
    return rc;
}

DXL_Result DXL_Ping(DXL_Device *d, DXL_DeviceInfo *out, DXL_Time time)
{
    DXL_Group g = dxl_single(d);
    DXL_Transaction t;
    DXL_Result rc = dxl_begin(&t, &g, time);
    return rc == DXL_OK ? ping(&t, d, out) : rc;
}

DXL_Result DXL_FindSingle(DXL_Bus *b, DXL_DeviceInfo *out, DXL_Time time)
{
    DXL_Transaction t;
    DXL_Result rc = dxl_begin_bus(&t, b, time);
    if (rc != DXL_OK)
        return rc;
    if (b->deviceCount > 1)
        return dxl_finish(&t, DXL_ERR_INVALID_PARAM);
    return ping(&t, NULL, out);
}

DXL_Result DXL_FactoryReset(DXL_Device *d, uint8_t option, DXL_Time time)
{
    DXL_Group g = dxl_single(d);
    DXL_Transaction t;
    DXL_Result rc = dxl_begin(&t, &g, time);
    if (rc != DXL_OK)
        return rc;
    if (option != DXL_RESET_ALL && option != DXL_RESET_KEEP_ID && option != DXL_RESET_KEEP_ID_BAUD)
        return dxl_finish(&t, DXL_ERR_INVALID_PARAM);
    if (option == DXL_RESET_ALL && d->bus->deviceCount > 1)
        return dxl_finish(&t, DXL_ERR_INVALID_PARAM);
    int width = d->returnLevel < 2 ? -1 : 0;
    dxl_forget_settings(d);
    d->identified = false;
    rc = request(&t, d->info.id, INSTRUCTION_FACTORY_RESET, &option, 1, width, false);
    if (rc == DXL_OK && option == DXL_RESET_ALL)
        d->info.id = 1;
    return dxl_finish(&t, rc);
}

static bool valid_range(uint16_t address, size_t width)
{
    return width && width <= DXL_MAX_DATA && width <= 65536u - address;
}

static void put_range(uint8_t *p, uint16_t address, uint16_t width)
{
    p[0] = (uint8_t)address;
    p[1] = (uint8_t)(address >> 8);
    p[2] = (uint8_t)width;
    p[3] = (uint8_t)(width >> 8);
}

DXL_Result dxl_read_stage(DXL_Transaction *t, bool sync, DXL_ReadMode mode,
                          uint16_t address, size_t width)
{
    const DXL_Group *g = t->group;
    if (!valid_range(address, width) || (mode != DXL_STANDARD && mode != DXL_FAST))
        return DXL_ERR_INVALID_PARAM;
    uint8_t *p = t->bus->params;
    put_range(p, address, (uint16_t)width);
    t->bus->diag.mode = mode;
    for (size_t i = 0; i < g->count; ++i) {
        const DXL_Device *d = g->members[i];
        if (!d->returnLevel || (mode == DXL_FAST && !xm430_fast(d)))
            return DXL_ERR_UNSUPPORTED;
        p[4 + i] = d->info.id;
    }
    if (!sync) {
        bool allowAlert = xm430_known(g->members[0]) &&
                          address == XM430_ADDR_HARDWARE_ERROR_STATUS && width == 1;
        return request(t, p[4], INSTRUCTION_READ, p, 4, (int)width, allowAlert);
    }
    t->groupRead = true;
    uint8_t op = mode == DXL_FAST ? INSTRUCTION_FAST_SYNC_READ : INSTRUCTION_SYNC_READ;
    return request(t, DXL_BROADCAST_ID, op, p, 4 + g->count, (int)width, false);
}

static DXL_Result read_block(const DXL_Group *g, bool sync, DXL_ReadMode mode, uint16_t address,
                             size_t width, uint8_t *out, size_t capacity, DXL_Time time)
{
    DXL_Transaction t;
    DXL_Result rc = dxl_begin(&t, g, time);
    if (rc != DXL_OK)
        return rc;
    if (!out || !valid_range(address, width))
        return dxl_finish(&t, DXL_ERR_INVALID_PARAM);
    if (capacity / width < g->count)
        return dxl_finish(&t, DXL_ERR_BUFFER_FULL);
    rc = dxl_read_stage(&t, sync, mode, address, width);
    rc = dxl_finish(&t, rc);
    if (rc == DXL_OK)
        for (size_t i = 0; i < g->count; ++i)
            memcpy(out + i * width, t.bus->staged[i].data, width);
    return rc;
}

DXL_Result DXL_ReadBlock(DXL_Device *d, uint16_t address, uint8_t *out, size_t bytes, DXL_Time time)
{
    DXL_Group g = dxl_single(d);
    return read_block(&g, false, DXL_STANDARD, address, bytes, out, bytes, time);
}

DXL_Result DXL_SyncReadBlock(DXL_Group *g, DXL_ReadMode mode, uint16_t address, uint16_t width,
                             uint8_t *out, size_t capacity, DXL_Time time)
{
    return read_block(g, true, mode, address, width, out, capacity, time);
}

/* Validate all rows before touching any cache or sending anything. */
DXL_Result dxl_write_rows(DXL_Transaction *t, bool sync, uint16_t address, size_t width,
                          const uint8_t *data, DXL_WriteReply reply)
{
    const DXL_Group *g = t->group;
    if (!data || !valid_range(address, width) || (reply != DXL_WAIT_STATUS && reply != DXL_TX_ONLY))
        return DXL_ERR_INVALID_PARAM;
    for (size_t i = 0; i < g->count; ++i) {
        DXL_Device *d = g->members[i];
        if (!d->identified)
            return DXL_ERR_UNSUPPORTED;
        if (xm430_known(d)) {
            DXL_Result rc = xm430_check_write(d, sync, address, width, data + i * width);
            if (rc != DXL_OK)
                return rc;
            if (!sync && d->returnLevel <= 2 && (reply == DXL_WAIT_STATUS) != (d->returnLevel == 2))
                return DXL_ERR_INVALID_PARAM;
        }
    }
    uint8_t *p = t->bus->params;
    put_range(p, address, (uint16_t)width);
    size_t n = sync ? 4 : 2;
    for (size_t i = 0; i < g->count; ++i) {
        DXL_Device *d = g->members[i];
        if (xm430_known(d))
            xm430_invalidate(d, address, width);
        if (sync)
            p[n++] = d->info.id;
        memcpy(p + n, data + i * width, width);
        n += width;
    }
    if (sync)
        return request(t, DXL_BROADCAST_ID, INSTRUCTION_SYNC_WRITE, p, n, -1, false);
    DXL_Device *d = g->members[0];
    DXL_Result rc = request(t, d->info.id, INSTRUCTION_WRITE, p, n,
                            reply == DXL_WAIT_STATUS ? 0 : -1, false);
    if (address == XM430_ADDR_ID && xm430_known(d)) {
        /* A missing ACK leaves the active ID uncertain. */
        if (rc == DXL_OK)
            d->info.id = data[0];
        d->identified = false;
        dxl_forget_settings(d);
    }
    return rc;
}

DXL_Result DXL_WriteBlock(DXL_Device *d, uint16_t address, const uint8_t *data, size_t bytes,
                          DXL_WriteReply reply, DXL_Time time)
{
    DXL_Group g = dxl_single(d);
    DXL_Transaction t;
    DXL_Result rc = dxl_begin(&t, &g, time);
    if (rc != DXL_OK)
        return rc;
    rc = dxl_write_rows(&t, false, address, bytes, data, reply);
    return dxl_finish(&t, rc);
}

DXL_Result DXL_SyncWriteBlock(DXL_Group *g, uint16_t address, uint16_t width,
                              const uint8_t *data, size_t bytes, DXL_Time time)
{
    DXL_Transaction t;
    DXL_Result rc = dxl_begin(&t, g, time);
    if (rc != DXL_OK)
        return rc;
    if (bytes != width * g->count)
        return dxl_finish(&t, DXL_ERR_INVALID_PARAM);
    rc = dxl_write_rows(&t, true, address, width, data, DXL_TX_ONLY);
    return dxl_finish(&t, rc);
}
